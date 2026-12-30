//! Independent texture evidence for a shape proposal. This never fits a pose.
//! Reserve all pairs that closure could fit on the original pass, even rejected
//! ones. The same measured points are scored under the two placements.
use super::{
    pairs::{direct_deg, picture_errors, select_pairs},
    view::build_views,
    ClosureSettings, Picture,
};
use crate::{Cancelled, StoredFrame};
use rayon::prelude::*;
use scancraft_core::Transform;
use std::{
    collections::HashSet,
    sync::atomic::{AtomicBool, Ordering},
};

/// One independent picture pair. Indices refer to the stored frame slice.
/// All four distances are in mm and use exactly the same correspondences.
#[derive(Debug, Clone, Copy)]
pub struct Comparison {
    pub a: usize,
    pub b: usize,
    pub distant: bool,
    pub before: f64,
    pub after: f64,
    /// Only the first frame takes the proposal.
    pub move_a: f64,
    /// Only the second frame takes the proposal.
    pub move_b: f64,
}

fn held_out(a: usize, b: usize, gap: usize, reserved: &HashSet<(usize, usize)>) -> bool {
    !reserved.contains(&(a, b)) && !(17..30).contains(&gap)
}

/// Compare a shape-only proposal with the stored placements. The picture
/// indices in the two view lists differ. Test exclusion by source picture.
pub fn compare_shape(
    frames: &[StoredFrame],
    pictures: &[Picture],
    proposed: &[Transform],
    cancel: &AtomicBool,
) -> Result<Vec<Comparison>, Cancelled> {
    if frames.len() != proposed.len() || pictures.len() < 3 {
        return Ok(Vec::new());
    }
    let s = ClosureSettings::default();
    let reserved: HashSet<_> = {
        let (fit, _) = build_views(frames, pictures, &s, cancel)?;
        let (turn, loops) = select_pairs(&fit, &s);
        turn.iter()
            .chain(&loops)
            .map(|&(i, j, _)| (fit[i].pic_idx, fit[j].pic_idx))
            .collect()
    };
    // Include views dropped by the motion spacing rule. Keep a hard cap on
    // memory for long passes. The original picture index survives thinning.
    let mut all = ClosureSettings::default();
    if pictures.len() <= all.max_views {
        all.view_min_deg = 0.0;
        all.view_min_mm = 0.0;
    }
    let (views, _) = build_views(frames, pictures, &all, cancel)?;
    let mut list = Vec::new();
    for (i, a) in views.iter().enumerate() {
        if cancel.load(Ordering::Relaxed) {
            return Err(Cancelled);
        }
        for (j, b) in views.iter().enumerate().skip(i + 1) {
            if a.session != b.session || a.stored_idx >= b.stored_idx || direct_deg(a, b) > 32. {
                continue;
            }
            if !held_out(a.pic_idx, b.pic_idx, j - i, &reserved) {
                continue;
            }
            list.push((i, j));
        }
    }
    let scores: Vec<_> = list
        .par_iter()
        .map(|&(i, j)| {
            if cancel.load(Ordering::Relaxed) {
                return None;
            }
            let (a, b) = (&views[i], &views[j]);
            let [before, after, move_a, move_b] = picture_errors(a, b, proposed, &s)?;
            Some(Comparison {
                a: a.stored_idx,
                b: b.stored_idx,
                distant: j - i >= 30,
                before,
                after,
                move_a,
                move_b,
            })
        })
        .collect();
    if cancel.load(Ordering::Relaxed) {
        return Err(Cancelled);
    }
    Ok(scores.into_iter().flatten().collect())
}

#[test]
fn neither_return_nor_nearby_fit_pairs_can_vote() {
    let reserved = HashSet::from([(5, 9), (5, 75)]);
    assert!(!held_out(5, 9, 3, &reserved));
    assert!(!held_out(5, 75, 38, &reserved));
    assert!(held_out(5, 10, 4, &reserved));
    assert!(held_out(5, 76, 39, &reserved));
    assert!(!held_out(5, 41, 22, &reserved));
}
