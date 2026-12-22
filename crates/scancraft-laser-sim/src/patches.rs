//! The flat, still, unprinted patches of the published recording `usb-pop4-v1`, outlined in the
//! raw left image. The scanner stood at the same place in both laser passes. Flatness is checked
//! by `recording_stats` (plane fit): the paper is slightly bent as a whole, so it is cut into
//! pieces whose 5 mm cell means stay within 0.05 mm of a plane.

use crate::measure::{Patch, Plane};


/// White paper.
pub fn paper() -> Vec<Patch> {
    vec![
        Patch::new("paper 0", &[(530.0, 868.0), (700.0, 868.0), (700.0, 912.0), (530.0, 914.0)]),
        Patch::new("paper 1", &[(700.0, 860.0), (800.0, 856.0), (800.0, 910.0), (700.0, 910.0)]),
        Patch::new("paper 2", &[(800.0, 856.0), (845.0, 853.0), (845.0, 910.0), (800.0, 910.0)]),
        Patch::new("paper 3", &[(845.0, 853.0), (900.0, 850.0), (900.0, 910.0), (845.0, 910.0)]),
        Patch::new("paper 4", &[(900.0, 850.0), (1000.0, 835.0), (1000.0, 912.0), (900.0, 910.0)]),
        Patch::new("paper 5", &[(1062.0, 740.0), (1165.0, 850.0), (1165.0, 890.0), (1090.0, 890.0), (1090.0, 800.0), (1040.0, 790.0)]),
    ]
}

/// The dark cover: only the single line is bright enough on it.
pub fn cover() -> Vec<Patch> {
    vec![Patch::new("cover", &[(845.0, 930.0), (925.0, 930.0), (925.0, 1014.0), (845.0, 1014.0)])]
}

/// The planes of the patches as fitted on the Cross Lines pass: normal and offset (mm) in the
/// rectified left optical frame. A single line cannot fix a plane by itself.
pub fn known_plane(name: &str) -> Option<Plane> {
    let (normal, offset) = match name {
        "paper 1" => ([0.10446, 0.92879, 0.35559], 131.5159),
        "paper 2" => ([0.08996, 0.92303, 0.37406], 134.1019),
        "paper 3" => ([0.04639, 0.91582, 0.39889], 135.9281),
        "paper 4" => ([0.01105, 0.90943, 0.41571], 136.4741),
        "paper 5" => ([0.01972, 0.91594, 0.40084], 134.8116),
        _ => return None,
    };
    Some(Plane { normal: glam::DVec3::from_array(normal), offset })
}
