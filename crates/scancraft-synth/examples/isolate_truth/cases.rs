//! Hand-made scenes for the review of 2026-12-23: parts scanned without their table, low boards,
//! and tables the clear-table route cannot confirm. The scanner model is the catalogue's.

use glam::DVec3;
use scancraft_synth::scene::{ring_views, view, PassSpec, Region, Scene};
use scancraft_synth::sdf::Shape;

use crate::scenes::Role;

pub struct Case {
    pub scene: Scene,
    pub roles: Vec<Role>,
}

fn slab(half: [f64; 2], z: [f64; 2]) -> Shape {
    Shape::Box { center: [0.0, 0.0, 0.5 * (z[0] + z[1])], half: [half[0], half[1], 0.5 * (z[1] - z[0])], round: 0.0 }
}

fn rod(at: [f64; 2], radius: f64, z: [f64; 2]) -> Shape {
    Shape::Cylinder { a: [at[0], at[1], z[0]], b: [at[0], at[1], z[1]], radius }
}

/// Everything within 1 mm of the vertical sides of `half` below its top `z`, on the sides `on` says.
fn sides(half: [f64; 2], z: f64, but_front: bool) -> Region {
    let shell = Shape::subtract(slab([half[0] + 1.0, half[1] + 1.0], [-60.0, z - 0.3]), vec![slab([half[0] - 0.3, half[1] - 0.3], [-61.0, z + 1.0])]);
    let shell = if but_front { Shape::Intersect { parts: vec![shell, Shape::HalfSpace { normal: [0.0, -1.0, 0.0], offset: half[1] - 1.5 }] } } else { shell };
    Region::Outside { region: Box::new(Region::Within { shape: Box::new(shell) }) }
}

fn case(name: &str, part: Shape, reach: [f64; 2], z: [f64; 2], table: Vec<(Shape, Role)>, clip: Vec<Region>) -> Case {
    let target = DVec3::new(0.0, 0.0, z[1] * 0.4);
    let mut views = ring_views(target, 150.0, 168.0, 8, 20.0);
    views.extend(ring_views(target, 205.0, 95.0, 4, 50.0));
    views.push(view(target + DVec3::new(8.0, 5.0, 228.0), target));
    let mut pass = PassSpec::new("case", views);
    pass.noise_mm = 0.03;
    pass.clip = clip;
    let roles = table.iter().map(|t| t.1).collect();
    pass.table = (!table.is_empty()).then(|| Shape::Union { parts: table.into_iter().map(|t| t.0).collect() });
    let scene = Scene {
        name: format!("case_{name}"),
        description: String::new(),
        seed: 4711,
        part,
        bounds: [[-reach[0], -reach[1], z[0]], [reach[0], reach[1], z[1]]],
        stickers: Vec::new(),
        passes: vec![pass],
        features: Vec::new(),
        truth_cell_mm: 0.4,
        tags: vec!["case".into()],
    };
    Case { scene, roles }
}

pub const NAMES: [&str; 18] = [
    "bare_boss_unseen",
    "bare_boss_one_side",
    "bare_hub_unseen",
    "bare_hub_one_side",
    "bare_two_bosses_unseen",
    "board_3.5",
    "board_5",
    "board_8",
    "board_8_low_part",
    "turntable_no_desk",
    "turntable_no_desk_side_unseen",
    "table_one_side",
    "table_two_sides",
    "table_curved_r1000",
    "plate_at_scan_edge",
    "small_part_bare_table",
    "small_part_wide_table",
    "small_part_and_block",
];

pub fn build(name: &str) -> Case {
    let plate = [50.0, 30.0];
    let boss = || Shape::union(vec![slab(plate, [0.0, 3.0]), rod([10.0, 5.0], 6.0, [1.0, 15.0])]);
    let hub = || Shape::union(vec![slab([50.0, 40.0], [0.0, 4.0]), slab([15.0, 10.0], [1.0, 16.0])]);
    let desk = |z: f64| (Shape::Box { center: [0.0, 0.0, z - 2.5], half: [400.0, 400.0, 2.5], round: 0.0 }, Role::Desk);
    let seen = |x: [f64; 2], y: [f64; 2]| Region::Aabb { min: [x[0], y[0], -500.0], max: [x[1], y[1], 500.0] };
    let block = || slab([20.0, 15.0], [0.0, 25.0]);
    let around = |m: f64| seen([-20.0 - m, 20.0 + m], [-15.0 - m, 15.0 + m]);
    match name {
        "bare_boss_unseen" => case(name, boss(), plate, [-1.0, 15.0], vec![], vec![sides(plate, 3.0, false)]),
        "bare_boss_one_side" => case(name, boss(), plate, [-1.0, 15.0], vec![], vec![sides(plate, 3.0, true)]),
        "bare_hub_unseen" => case(name, hub(), [50.0, 40.0], [-1.0, 16.0], vec![], vec![sides([50.0, 40.0], 4.0, false)]),
        "bare_hub_one_side" => case(name, hub(), [50.0, 40.0], [-1.0, 16.0], vec![], vec![sides([50.0, 40.0], 4.0, true)]),
        "bare_two_bosses_unseen" => case(
            name,
            Shape::union(vec![slab(plate, [0.0, 3.0]), rod([12.0, 5.0], 6.0, [1.0, 15.0]), rod([-8.0, -5.0], 5.0, [1.0, 12.0])]),
            plate,
            [-1.0, 15.0],
            vec![],
            vec![sides(plate, 3.0, false)],
        ),
        "board_3.5" | "board_5" | "board_8" | "board_8_low_part" => {
            let h = if name == "board_3.5" { 3.5 } else if name == "board_5" { 5.0 } else { 8.0 };
            // The board's top is z = 0.
            let up = if name == "board_8_low_part" { 5.0 } else { 20.0 };
            let table = vec![desk(-h), (slab([70.0, 55.0], [-h - 1.0, 0.0]), Role::Disc)];
            case(name, slab([25.0, 15.0], [0.0, up]), [95.0, 80.0], [-h - 1.0, up], table, vec![seen([-95.0, 95.0], [-80.0, 80.0])])
        }
        "turntable_no_desk" | "turntable_no_desk_side_unseen" => {
            let r = 70.0;
            let table = vec![(rod([0.0, 0.0], r, [-25.0, 0.0]), Role::Disc)];
            let mut clip = vec![seen([-r - 2.0, r + 2.0], [-r - 2.0, r + 2.0])];
            // The scanner sees its side down to where the crop ends.
            clip.push(Region::HalfSpace { normal: [0.0, 0.0, -1.0], offset: if name == "turntable_no_desk" { 23.0 } else { 0.4 } });
            case(name, block(), [r, r], [-26.0, 25.0], table, clip)
        }
        "table_one_side" => case(name, block(), [20.0, 15.0], [-1.0, 25.0], vec![desk(0.0)], vec![seen([-21.0, 90.0], [-16.0, 16.0])]),
        "table_two_sides" => case(name, block(), [20.0, 15.0], [-1.0, 25.0], vec![desk(0.0)], vec![seen([-21.0, 80.0], [-16.0, 70.0])]),
        "table_curved_r1000" => {
            let table = vec![(Shape::Sphere { center: [0.0, 0.0, -1000.0], radius: 1000.0 }, Role::Desk)];
            case(name, block(), [90.0, 90.0], [-5.0, 25.0], table, vec![seen([-90.0, 90.0], [-90.0, 90.0])])
        }
        "plate_at_scan_edge" => case(name, slab(plate, [0.0, 3.0]), plate, [-1.0, 3.0], vec![desk(0.0)], vec![seen([-120.0, 40.0], [-29.0, 25.0])]),
        "small_part_bare_table" => case(name, block(), [20.0, 15.0], [-1.0, 25.0], vec![desk(0.0)], vec![around(25.0)]),
        "small_part_wide_table" => case(name, block(), [80.0, 75.0], [-1.0, 25.0], vec![desk(0.0)], vec![around(60.0)]),
        "small_part_and_block" => {
            let marker = Shape::Box { center: [34.0, 0.0, 5.0], half: [6.0, 8.0, 5.0], round: 0.0 };
            case(name, block(), [45.0, 45.0], [-1.0, 25.0], vec![desk(0.0), (marker, Role::Clutter)], vec![around(30.0)])
        }
        _ => panic!("no case {name}"),
    }
}
