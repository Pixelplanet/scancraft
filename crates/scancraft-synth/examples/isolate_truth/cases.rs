//! Hand-made scenes for the review of 2026-12-23: parts scanned without their table, low boards,
//! and tables the clear-table route cannot confirm. The scanner model is the catalogue's.

use glam::DVec3;
use scancraft_synth::scene::{ring_views, view, PassSpec, Region, Scene, View};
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
    seen_from(name, part, reach, z, table, clip, views)
}

fn seen_from(name: &str, part: Shape, reach: [f64; 2], z: [f64; 2], table: Vec<(Shape, Role)>, clip: Vec<Region>, views: Vec<View>) -> Case {
    let mut pass = PassSpec::new("case", views);
    pass.noise_mm = 0.03;
    pass.clip = clip;
    let roles = table.iter().map(|t| t.1).collect();
    pass.table = (!table.is_empty()).then(|| Shape::Union { parts: table.into_iter().map(|t| t.0).collect() });
    if name.starts_with("pair") || name.starts_with("steep") {
        crate::scenes::move_back(&mut pass, DVec3::new(-reach[0], -reach[1], z[0]), DVec3::new(reach[0], reach[1], z[1]), 6e6);
    }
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

/// The second review: pairs of flat pieces for a click on the other one, a block or plate beside a plate
/// with the gap between them hidden from the scanner, plates with bosses on a table, flanges without one.
pub const NAMES: [&str; 47] = [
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
    "pair_lids_3_6",
    "pair_lids_5_20",
    "pair_lids_12_60",
    "pair_bossed_3_6",
    "pair_bossed_5_20",
    "pair_bossed_12_60",
    "pair_lid_block_4_8",
    "pair_lid_block_12_30",
    "steep_block_3_5",
    "steep_block_3_7",
    "steep_block_3_8.5",
    "steep_block_10_5",
    "steep_block_10_7",
    "steep_block_10_8.5",
    "steep_twin_3_5",
    "steep_twin_10_7",
    "bossed_table_3.2",
    "bossed_table_5",
    "bossed_table_8",
    "bossed_table_12",
    "ribbed_table_5",
    "hub_table_3.2",
    "hub_table_5",
    "hub_table_8",
    "flange_hub_100x60",
    "flange_hub_90x60",
    "flange_pipe_80x80",
    "flange_hub_and_bosses",
    "flange_four_bosses",
];

/// The numbers after the words of a name (`steep_block_3_8.5`).
fn numbers(name: &str) -> Vec<f64> {
    name.split('_').filter_map(|w| w.parse().ok()).collect()
}

/// Two flat pieces of height `t` on one table, `gap` mm apart (the second one 0.5 mm higher).
fn pair(name: &str, t: f64, gap: f64) -> Case {
    let desk = (Shape::Box { center: [0.0, 0.0, -2.5], half: [400.0, 400.0, 2.5], round: 0.0 }, Role::Desk);
    let bossed = name.starts_with("pair_bossed");
    let half = if bossed { [40.0, 25.0] } else { [30.0, 24.0] };
    // The two are centred on the origin.
    let first = -half[0] - 0.5 * gap;
    let piece = |x: f64, t: f64| {
        let plate = Shape::Box { center: [x, 0.0, 0.5 * t], half: [half[0], half[1], 0.5 * t], round: 0.0 };
        let on = if bossed { vec![[-25.0, -10.0, 6.0], [0.0, 12.0, 5.0], [26.0, -4.0, 6.0]] } else { vec![[4.0, 2.0, 9.0]] };
        Shape::union(std::iter::once(plate).chain(on.into_iter().map(|b: [f64; 3]| rod([x + b[0], b[1]], b[2], [0.5 * t, t + 9.0]))).collect())
    };
    let other = if name.starts_with("pair_lid_block") {
        Shape::Box { center: [0.5 * gap + 22.0, 0.0, 0.5 * (t + 0.5)], half: [22.0, 24.0, 0.5 * (t + 0.5)], round: 0.0 }
    } else {
        piece(-first, t + 0.5)
    };
    let reach = [2.0 * half[0] + 0.5 * gap + 30.0, half[1] + 30.0];
    let seen = Region::Aabb { min: [-reach[0], -reach[1], -500.0], max: [reach[0], reach[1], 500.0] };
    case(name, piece(first, t), reach, [-1.0, t + 9.0], vec![desk, (other, Role::Clutter)], vec![seen])
}

/// A block or a second plate `gap` mm beside a plate, tops at the same height, seen across the
/// plate at a low angle: neither the table nor a wall shows in the gap.
fn steep(name: &str, t: f64, gap: f64) -> Case {
    let desk = (Shape::Box { center: [0.0, 0.0, -2.5], half: [400.0, 400.0, 2.5], round: 0.0 }, Role::Desk);
    let half = if name.starts_with("steep_twin") { [35.0, 25.0] } else { [50.0, 30.0] };
    let other = if name.starts_with("steep_twin") { half } else { [12.0, 8.0] };
    let block = Shape::Box { center: [half[0] + gap + other[0], 0.0, 0.5 * t], half: [other[0], other[1], 0.5 * t], round: 0.0 };
    let target = DVec3::new(10.0, 0.0, t);
    // 18 degrees over the horizontal, from beyond the plate's far edge.
    let views = [-60.0, 0.0, 60.0].map(|y| view(target + DVec3::new(-230.0, y, if t < 5.0 { 75.0 } else { 130.0 }), target)).to_vec();
    let seen = Region::Aabb { min: [-half[0] - 60.0, -half[1] - 60.0, -500.0], max: [half[0] + 2.0 * other[0] + 40.0, half[1] + 60.0, 500.0] };
    seen_from(name, slab(half, [0.0, t]), [half[0] + 2.0 * other[0] + 40.0, half[1] + 60.0], [-1.0, t], vec![desk, (block, Role::Clutter)], vec![seen], views)
}

/// A plate with small things standing on it: on a table, or alone with its side unseen.
fn flange(name: &str, half: [f64; 2], t: f64, on: Vec<Shape>, top: f64, table: bool) -> Case {
    let part = Shape::union(std::iter::once(slab(half, [0.0, t])).chain(on).collect());
    if table {
        let seen = Region::Aabb { min: [-half[0] - 45.0, -half[1] - 45.0, -500.0], max: [half[0] + 45.0, half[1] + 45.0, 500.0] };
        let desk = (Shape::Box { center: [0.0, 0.0, -2.5], half: [400.0, 400.0, 2.5], round: 0.0 }, Role::Desk);
        case(name, part, [half[0] + 45.0, half[1] + 45.0], [-1.0, top], vec![desk], vec![seen])
    } else {
        case(name, part, half, [-1.0, top], vec![], vec![sides(half, t, false)])
    }
}

pub fn build(name: &str) -> Case {
    let n = numbers(name);
    let block_at = |x: f64, y: f64, half: [f64; 2], z: [f64; 2]| Shape::Box { center: [x, y, 0.5 * (z[0] + z[1])], half: [half[0], half[1], 0.5 * (z[1] - z[0])], round: 0.0 };
    let four = |t: f64, up: f64| [[-36.0, -22.0], [36.0, -22.0], [-36.0, 22.0], [36.0, 22.0]].map(|c| rod(c, 6.0, [0.5 * t, t + up])).to_vec();
    match name {
        _ if name.starts_with("pair_") => return pair(name, n[0], n[1]),
        _ if name.starts_with("steep_") => return steep(name, n[0], n[1]),
        _ if name.starts_with("bossed_table") => return flange(name, [50.0, 35.0], n[0], four(n[0], 10.0), n[0] + 10.0, true),
        _ if name.starts_with("ribbed_table") => {
            let ribs = [-24.0, 0.0, 24.0].map(|x| block_at(x, 0.0, [1.5, 28.0], [2.0, n[0] + 8.0])).to_vec();
            return flange(name, [50.0, 35.0], n[0], ribs, n[0] + 8.0, true);
        }
        _ if name.starts_with("hub_table") => return flange(name, [50.0, 35.0], n[0], vec![block_at(0.0, 0.0, [15.0, 10.0], [1.0, n[0] + 12.0])], n[0] + 12.0, true),
        "flange_hub_100x60" => return flange(name, [50.0, 30.0], 4.0, vec![block_at(0.0, 0.0, [20.0, 20.0], [1.0, 34.0])], 34.0, false),
        "flange_hub_90x60" => return flange(name, [45.0, 30.0], 4.0, vec![block_at(0.0, 0.0, [25.0, 18.0], [1.0, 34.0])], 34.0, false),
        "flange_pipe_80x80" => return flange(name, [40.0, 40.0], 4.0, vec![rod([0.0, 0.0], 22.0, [1.0, 54.0])], 54.0, false),
        "flange_hub_and_bosses" => {
            let mut on = four(4.0, 12.0);
            on.push(rod([0.0, 0.0], 14.0, [1.0, 34.0]));
            return flange(name, [50.0, 35.0], 4.0, on, 34.0, false);
        }
        "flange_four_bosses" => return flange(name, [50.0, 35.0], 4.0, four(4.0, 20.0), 24.0, false),
        _ => {}
    }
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
