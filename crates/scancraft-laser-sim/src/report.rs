//! Plain-text tables.

use crate::measure::Measure;
use crate::trace::Fate;

pub fn family_name(family: i8) -> &'static str {
    match family {
        -1 => "Cross, section 0",
        1 => "Cross, section 1",
        _ => "Single",
    }
}

pub fn fate_name(f: Fate) -> &'static str {
    match f {
        Fate::Point => "becomes a point",
        Fate::NoCandidate => "no candidate",
        Fate::NoPartner => "no accepted partner",
        Fate::TwoLinesFit => "partner fits two lines",
        Fate::TwoPartnersSameLine => "two partners, same line",
        Fate::TwoPartnersOtherLines => "two partners, two lines",
        Fate::GapInPartner => "gap in the partner",
        Fate::Dropped => "sample dropped",
    }
}

pub fn print_measure(m: &Measure, classes: &[&str; 4]) {
    println!("  class      samples  peak |  R1 px | R3 L/R px     | R4 contr along across | R5 mm  | R6 L/R px     | R7 %  | R8 L/R %      | residual px");
    let total = m.total();
    for (name, c) in classes.iter().zip(&m.class).chain([(&"all", &total)]) {
        let s = c.summary();
        if s.samples == 0 {
            continue;
        }
        println!(
            "  {name:<10} {:7} {:5.0} | {:6.2} | {:.3} / {:.3} | {:8.3} {:5.2} {:6.2} | {:.4} | {:.3} / {:.3} | {:5.1} | {:5.1} / {:5.1} | {:.2} {:.2} {:.2}",
            s.samples,
            s.peak,
            s.r1_width,
            s.r3_centre[0],
            s.r3_centre[1],
            s.r4_contrast,
            s.r4_along,
            s.r4_across,
            s.r5_depth,
            s.r6_repeat[0],
            s.r6_repeat[1],
            100.0 * s.r7_points,
            100.0 * s.r8_yield[0],
            100.0 * s.r8_yield[1],
            s.residual[0],
            s.residual[1],
            s.residual[2]
        );
    }
}
