use super::*;
use std::collections::HashMap;

/// Steps 4-6 of `reconstruct_with_stats` as they were before `BlockMesher` (whole grid at once),
/// kept word for word as the reference.
fn mesh_all_at_once(fields: &[FieldBlock], origin: Vec3, h: f32, min_tris: usize, min_fraction: f32) -> (Mesh, usize) {
    let field_lookup: HashMap<u64, usize> =
        fields.iter().enumerate().map(|(i, (k, _))| (*k, i)).collect();

    // ---- 4. Marching cubes per block ------------------------------------------------------
    let per_block: Vec<(Vec<(u64, Vec3)>, Vec<[u64; 3]>)> = fields
        .par_iter()
        .map(|(bk, _)| {
            let b = unpack(*bk, BLOCK_BITS);
            // Gather (B+1)^3 corner values from this block and its +x/+y/+z neighbours.
            const S: usize = (B + 1) as usize;
            let mut vals = [f32::NAN; S * S * S];
            for o in 0..8 {
                let off = IVec3::new(o & 1, (o >> 1) & 1, (o >> 2) & 1);
                let Some(&fi) = field_lookup.get(&pack(b + off, BLOCK_BITS)) else { continue };
                let f = &fields[fi].1;
                let lo = off * B;
                let hi = (lo + IVec3::splat(B - 1)).min(IVec3::splat(B));
                for z in lo.z..=hi.z {
                    for y in lo.y..=hi.y {
                        for x in lo.x..=hi.x {
                            let l = IVec3::new(x, y, z) - lo;
                            vals[(z as usize * S + y as usize) * S + x as usize] = f[local_index(l)];
                        }
                    }
                }
            }
            let at = |x: i32, y: i32, z: i32| vals[(z as usize * S + y as usize) * S + x as usize];

            let mut verts: Vec<(u64, Vec3)> = Vec::new();
            let mut local: HashMap<u64, ()> = HashMap::new();
            let mut tris: Vec<[u64; 3]> = Vec::new();
            let gbase = b * B;
            for z in 0..B {
                for y in 0..B {
                    for x in 0..B {
                        let mut v = [0f32; 8];
                        let mut idx = 0usize;
                        let mut known = true;
                        for (i, c) in CORNERS.iter().enumerate() {
                            let val = at(x + c[0], y + c[1], z + c[2]);
                            if val.is_nan() {
                                known = false;
                                break;
                            }
                            v[i] = val;
                            if val < 0.0 {
                                idx |= 1 << i;
                            }
                        }
                        if !known || EDGE_TABLE[idx] == 0 {
                            continue;
                        }
                        let cell = gbase + IVec3::new(x, y, z);
                        let mut ek = [0u64; 12];
                        for (e, &(a, bb, axis)) in EDGES.iter().enumerate() {
                            if EDGE_TABLE[idx] & (1 << e) == 0 {
                                continue;
                            }
                            let ca = cell + IVec3::from_array(CORNERS[a]);
                            let key = (pack(ca, COORD_BITS) << 2) | axis;
                            ek[e] = key;
                            if local.insert(key, ()).is_none() {
                                let (va, vb) = (v[a], v[bb]);
                                let t = (va / (va - vb)).clamp(1e-3, 1.0 - 1e-3);
                                let mut p = ca.as_vec3();
                                p[axis as usize] += t;
                                verts.push((key, origin + p * h));
                            }
                        }
                        let row = &TRI_TABLE[idx];
                        let mut t = 0;
                        while t < 16 && row[t] >= 0 {
                            // The Bourke table winds triangles clockwise seen from the
                            // positive (outside) side; swap to make them counter-clockwise.
                            tris.push([ek[row[t] as usize], ek[row[t + 2] as usize], ek[row[t + 1] as usize]]);
                            t += 3;
                        }
                    }
                }
            }
            (verts, tris)
        })
        .collect();

    // ---- 5. Weld across blocks ------------------------------------------------------------
    let mut verts: Vec<(u64, Vec3)> = Vec::with_capacity(per_block.iter().map(|b| b.0.len()).sum());
    let mut tri_keys: Vec<[u64; 3]> = Vec::with_capacity(per_block.iter().map(|b| b.1.len()).sum());
    for (v, t) in per_block {
        verts.extend(v);
        tri_keys.extend(t);
    }
    verts.par_sort_unstable_by_key(|e| e.0);
    verts.dedup_by_key(|e| e.0);
    let find = |k: u64| verts.binary_search_by_key(&k, |e| e.0).expect("edge vertex") as u32;
    let tris: Vec<[u32; 3]> = tri_keys.par_iter().map(|t| [find(t[0]), find(t[1]), find(t[2])]).collect();
    drop(tri_keys);

    // ---- 6. Drop small fragments, compact ---------------------------------------------------
    let positions: Vec<Vec3> = verts.into_iter().map(|e| e.1).collect();
    let (positions, tris, dropped) =
        filter_components(positions, tris, min_tris, min_fraction);

    let color = ColorRgba::new(210, 215, 225, 255);
    let vertices: Vec<Point3D> = positions
        .into_iter()
        .map(|p| Point3D { position: p.to_array(), normal: [0.0, 0.0, 1.0], color, confidence: 1.0 })
        .collect();
    let triangles = tris.into_iter().map(|t| Triangle::new(t[0], t[1], t[2])).collect();
    let mut mesh = Mesh::from_geometry(vertices, triangles);
    mesh.recompute_normals();
    (mesh, dropped)
}

fn cloud(points: impl IntoIterator<Item = (Vec3, Vec3)>) -> PointCloud {
    let mut c = PointCloud::new();
    for (p, n) in points {
        c.push(Point3D { position: p.to_array(), normal: n.to_array(), color: ColorRgba::WHITE, confidence: 1.0 });
    }
    c
}

/// Fibonacci directions.
fn directions(n: usize) -> impl Iterator<Item = Vec3> {
    let golden = std::f32::consts::PI * (3.0 - 5f32.sqrt());
    (0..n).map(move |i| {
        let y = 1.0 - 2.0 * (i as f32 + 0.5) / n as f32;
        let r = (1.0 - y * y).sqrt();
        let th = golden * i as f32;
        Vec3::new(r * th.cos(), y, r * th.sin())
    })
}

/// Repeatable noise in -1..1.
fn noise(i: usize) -> f32 {
    let x = (i as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    ((x ^ (x >> 29)).wrapping_mul(0xBF58_476D_1CE4_E5B9) >> 40) as f32 / (1u64 << 23) as f32 - 1.0
}

fn bits(m: &Mesh) -> (Vec<[u32; 7]>, Vec<[u32; 3]>) {
    let v = m
        .vertices
        .iter()
        .map(|p| {
            let (a, n) = (p.position, p.normal);
            [a[0], a[1], a[2], n[0], n[1], n[2], p.confidence].map(f32::to_bits)
        })
        .collect();
    (v, m.triangles.iter().map(|t| t.indices).collect())
}

#[test]
fn block_mesher_matches_the_old_mesher() {
    // A closed ball off the grid's symmetry; an open noisy wave with fragments beside it; two
    // pieces with empty block layers between them.
    let ball = cloud(directions(12_000).map(|d| (d * 14.3 + Vec3::new(3.1, -7.7, 0.4), d)));
    let wave = cloud(
        (0..160 * 120)
            .map(|i| {
                let (x, y) = ((i % 160) as f32 * 0.4, (i / 160) as f32 * 0.4);
                let z = 3.0 * (x * 0.2).sin() + 0.15 * noise(i);
                (Vec3::new(x, y, z), Vec3::new(-0.6 * (x * 0.2).cos(), 0.0, 1.0).normalize())
            })
            .chain((0..90).map(|i| (Vec3::new(20.0 + (i % 10) as f32 * 0.2, 8.0 + (i / 10) as f32 * 0.2, 25.0), Vec3::Z))),
    );
    let two = cloud(directions(4_000).flat_map(|d| [(d * 6.0 - Vec3::X * 40.0, d), (d * 5.0 + Vec3::X * 35.0, d)]));

    for (name, cloud, h) in [("ball", ball, 0.7f32), ("wave", wave, 0.5), ("two", two, 0.6)] {
        let mc = MarchingCubes::new(h);
        let (origin, fields) = mc.distance_field(&cloud, &mut ReconstructionStats::default()).unwrap();
        let (old, old_dropped) = mesh_all_at_once(&fields, origin, h, mc.min_component_triangles, mc.min_component_fraction);
        let (new, stats) = mc.reconstruct_with_stats(&cloud);
        println!("{name}: {} vertices, {} triangles, {} dropped", new.vertices.len(), new.triangles.len(), old_dropped);
        assert!(new.triangles.len() > 5_000, "{name}");
        assert!(bits(&old) == bits(&new), "{name}: the meshes differ");
        assert_eq!(old_dropped, stats.dropped_components, "{name}");
        assert_eq!(old.bbox.min.to_array().map(f32::to_bits), new.bbox.min.to_array().map(f32::to_bits), "{name}");
        if name == "wave" {
            assert!(old_dropped > 0, "the wave must exercise the fragment filter");
        }
    }
}

/// One block whose corner values come from `f`.
fn one_block(f: impl Fn(IVec3) -> f32) -> Vec<(IVec3, Box<[f32; BV]>)> {
    let mut v = Box::new([f32::NAN; BV]);
    for z in 0..B {
        for y in 0..B {
            for x in 0..B {
                let l = IVec3::new(x, y, z);
                v[local_index(l)] = f(l);
            }
        }
    }
    vec![(IVec3::ZERO, v)]
}

fn mesh_of(blocks: Vec<(IVec3, Box<[f32; BV]>)>) -> Extracted {
    let mut m = BlockMesher::new(Vec3::ZERO, 1.0);
    m.push_layer(blocks);
    m.finish(0, 0.0)
}

#[test]
fn unknown_corner_makes_no_triangle() {
    let plane = |l: IVec3| l.z as f32 - 3.4;
    let hole = IVec3::new(3, 4, 3);
    let full = mesh_of(one_block(plane));
    assert_eq!(full.mesh.triangles.len(), 7 * 7 * 2);
    let holed = mesh_of(one_block(|l| if l == hole { f32::NAN } else { plane(l) }));
    // The four cells round the unknown corner are left out, nothing else.
    assert_eq!(holed.mesh.triangles.len(), (7 * 7 - 4) * 2);
    let inside = holed.mesh.triangles.iter().filter(|t| {
        let c = t.indices.iter().map(|&i| Vec3::from_array(holed.mesh.vertices[i as usize].position)).sum::<Vec3>() / 3.0;
        (c.x - hole.x as f32).abs() < 1.0 && (c.y - hole.y as f32).abs() < 1.0
    });
    assert_eq!(inside.count(), 0);
}

#[test]
fn free_corner_closes_only_beside_a_measured_positive() {
    // Free space above, a measured inside below: without any measured outside corner no surface.
    let bare = mesh_of(one_block(|l| if l.z >= 4 { f32::INFINITY } else { -0.4 }));
    assert_eq!(bare.mesh.triangles.len(), 0);
    // One column of measured outside corners: only the cells that touch it close, and free
    // corners count as +h there.
    let beside = mesh_of(one_block(|l| match l {
        IVec3 { x: 3, y: 3, z: 4 } => 0.6,
        l if l.z >= 4 => f32::INFINITY,
        _ => -0.4,
    }));
    assert_eq!(beside.mesh.triangles.len(), 4 * 2);
    for v in &beside.mesh.vertices {
        let p = Vec3::from_array(v.position);
        let want = if p.x == 3.0 && p.y == 3.0 { 0.4 / 1.0 } else { 0.4 / 1.4 };
        assert!((p.z - 3.0 - want).abs() < 1e-5, "{p}");
    }
}

#[test]
fn dropped_fragments_report_their_area() {
    // Two flat 7x7 sheets, one of them cut down to a single cell.
    let one = |x: i32, cells: i32| {
        let mut b = one_block(|l| if l.x <= cells && l.y <= cells { l.z as f32 - 3.4 } else { f32::NAN });
        b[0].0.x = x;
        b
    };
    let mut m = BlockMesher::new(Vec3::ZERO, 1.0);
    m.push_layer(one(0, 7));
    m.push_layer(one(2, 1));
    let e = m.finish(5, 0.0);
    assert_eq!((e.mesh.triangles.len(), e.dropped_components), (98, 1));
    assert!((e.dropped_area_mm2 - 1.0).abs() < 1e-6, "{}", e.dropped_area_mm2);
}
