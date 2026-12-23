//! Checks the simulator itself: a clean flat plate (no noise, no speckle, no clipping) must come
//! back from the real laser code where it was put.
//!
//! `cargo run --release -p scancraft-laser-sim --example self_check -- [<pass dir>]`
//!   without a pass: the nominal scanner

use scancraft_laser_sim::check::check_plate;
use scancraft_laser_sim::run::Scanner;
use scancraft_laser_sim::sheets::Shot;

fn main() {
    let scanner = match std::env::args().nth(1) {
        Some(p) => Scanner::of(&scancraft_laser_sim::pass::Pass::open(std::path::Path::new(&p)).expect("the pass opens")),
        None => Scanner::nominal(),
    };
    println!("plate            light    | centre error across the line, px             | depth error along the ray, mm | samples 10 rows off an end that become points");
    println!("                          | L median |L| median  R median |R| median    | median   95 %                 | of all | where the model fits (left out) | wrong pairs, ghosts");
    let (mut ok, mut code, mut all) = (true, 0, 0);
    for z in [200.0, 280.0, 360.0] {
        for tilt in [0.0, 30.0] {
            for shot in [Shot::Cross(0), Shot::Cross(1), Shot::Single] {
                let c = check_plate(&scanner, z, tilt, shot, 0.0);
                ok &= c.drawn_right();
                code += usize::from(!c.code_keeps());
                all += usize::from(!c.code_keeps_all());
                println!(
                    "{z:.0} mm {tilt:2.0} deg  {:<9}| {:+.4}   {:.4}      {:+.4}   {:.4}         | {:.4}   {:.4}               | {:5.1} % | {:5.1} % of {:5} ({:4.1} %) | {}, {} | {}, drawn {:.1} %, peak {:.0}",
                    format!("{shot:?}"),
                    c.shift[0],
                    c.centre[0],
                    c.shift[1],
                    c.centre[1],
                    c.depth[0],
                    c.depth[1],
                    100.0 * c.points_all,
                    100.0 * c.points,
                    c.samples,
                    100.0 * c.left_out,
                    c.wrong_pairs,
                    c.ghosts,
                    match (c.drawn_right(), c.code_keeps(), c.code_keeps_all()) {
                        (false, ..) => "WRONG PLACE",
                        (true, false, _) => "CODE LOSES POINTS",
                        (true, true, false) => "LOST WHERE THE MODEL IS OFF",
                        _ => "ok",
                    },
                    100.0 * c.drawn,
                    c.peak
                );
            }
        }
    }
    println!("simulator: {}", if ok { "every line is drawn where it belongs" } else { "FAILED" });
    println!("laser code: loses more than 5 % of all samples in {all} of 18 cases, and more than 5 % of those where the factory model is within 1.2 px in {code}");
    std::process::exit(i32::from(!ok));
}
