//! The laser light planes, in the rectified left optical frame. They tell the correct left/right
//! line pairing apart from the ~10 geometrically possible ones: only the correct pairing
//! triangulates onto one of the projector's planes.
//!
//! The planes are rigid with respect to the scanner, so they can be calibrated from ordinary scan
//! frames (moving or static): every pairing of a curved line stretch defines a plane hypothesis,
//! and a true laser plane is the one many different line stretches agree on (a laser line hits
//! several surfaces). Planes through the camera centre are rejected: every pairing of one left
//! line lies on the plane through the camera centre and that image line.

use crate::stereo::Candidate;
use glam::Vec3;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LaserPlane {
    /// Unit normal, optical frame.
    pub normal: [f32; 3],
    /// Plane: `normal . p = offset` (mm).
    pub offset: f32,
    /// Cross-line family: sign of the rectified image slope `du/dv` (+1 or -1).
    pub family: i8,
    /// Calibration points that supported the plane.
    pub support: u32,
}

impl LaserPlane {
    pub fn distance(&self, p: Vec3) -> f32 {
        Vec3::from(self.normal).dot(p) - self.offset
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct LaserPlaneSet {
    pub planes: Vec<LaserPlane>,
}

/// Least-squares plane through points: (unit normal, offset, rms distance, in-plane spread
/// perpendicular to the main direction).
pub fn fit_plane(points: &[Vec3]) -> Option<(Vec3, f32, f32, f32)> {
    if points.len() < 3 {
        return None;
    }
    let n = points.len() as f32;
    let c = points.iter().copied().sum::<Vec3>() / n;
    let mut m = [[0f32; 3]; 3];
    for p in points {
        let d = *p - c;
        let a = d.to_array();
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += a[i] * a[j];
            }
        }
    }
    let (vals, vecs) = eigen_sym3(m);
    // Ascending eigenvalues: smallest -> normal.
    let normal = vecs[0].normalize_or_zero();
    if normal == Vec3::ZERO {
        return None;
    }
    Some((normal, normal.dot(c), (vals[0].max(0.0) / n).sqrt(), (vals[1].max(0.0) / n).sqrt()))
}

/// Eigen-decomposition of a symmetric 3x3 matrix (cyclic Jacobi), ascending eigenvalues.
pub fn eigen_sym3(mut a: [[f32; 3]; 3]) -> ([f32; 3], [Vec3; 3]) {
    let mut v = [[1f32, 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    for _ in 0..24 {
        let off = a[0][1].abs() + a[0][2].abs() + a[1][2].abs();
        if off < 1e-12 * (a[0][0].abs() + a[1][1].abs() + a[2][2].abs() + 1e-30) {
            break;
        }
        for (p, q) in [(0usize, 1usize), (0, 2), (1, 2)] {
            if a[p][q].abs() < 1e-30 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let t = if theta == 0.0 { 1.0 } else { t };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for row in a.iter_mut() {
                let (akp, akq) = (row[p], row[q]);
                row[p] = c * akp - s * akq;
                row[q] = s * akp + c * akq;
            }
            let (rp, rq) = (a[p], a[q]);
            for k in 0..3 {
                a[p][k] = c * rp[k] - s * rq[k];
                a[q][k] = s * rp[k] + c * rq[k];
            }
            for row in v.iter_mut() {
                let (vkp, vkq) = (row[p], row[q]);
                row[p] = c * vkp - s * vkq;
                row[q] = s * vkp + c * vkq;
            }
        }
    }
    let mut idx = [0usize, 1, 2];
    idx.sort_by(|&i, &j| a[i][i].total_cmp(&a[j][j]));
    let vals = idx.map(|i| a[i][i]);
    let vecs = idx.map(|i| Vec3::new(v[0][i], v[1][i], v[2][i]));
    (vals, vecs)
}

/// Pairing candidates of one frame, with the family of each candidate's left chain.
#[derive(Clone)]
pub struct FrameCandidates {
    pub candidates: Vec<Candidate>,
    pub families: Vec<i8>,
}

#[derive(Debug, Clone, Copy)]
pub struct CalibrationParams {
    /// A candidate's points must lie within this distance of a plane to support it (mm, 90th pct).
    pub tolerance_mm: f32,
    /// Hypotheses only from candidates whose points spread at least this much off a straight line (mm).
    pub min_spread_mm: f32,
    /// Planes closer than this to the camera centre are the degenerate back-projection planes.
    pub min_offset_mm: f32,
    /// Distinct supporting line stretches a plane needs.
    pub min_support: usize,
    /// Stereo baseline (mm; the right camera centre is `(baseline, 0, 0)` in the rectified left
    /// optical frame). Every pairing lies on the back-projection plane of its right image line,
    /// which passes through the right camera centre: planes closer than `min_offset_mm` to it are
    /// as degenerate as those through the left centre. 0 = unknown, not checked.
    pub baseline_mm: f32,
    /// Stretches whose centroids are closer than this (mm) are one stretch: frames of a static
    /// scene repeat them. 0 counts every candidate.
    pub same_place_mm: f32,
    /// Look for a reference plane (a surface both families lie on) and drop the ghost pairings
    /// it exposes.
    pub use_reference: bool,
    /// Places a plane needs when a line on the reference plane lies in it.
    pub min_support_with_reference: usize,
    /// With a reference plane, accept only planes a reference line lies in.
    pub require_reference_line: bool,
}

/// The calibration the app has always run: every frame's stretch counts as evidence and there is
/// no reference plane. Kept as the default so that the live result does not change; see
/// [`CalibrationParams::reference_aware`] for the stricter one.
impl Default for CalibrationParams {
    fn default() -> Self {
        Self { tolerance_mm: 0.5, min_spread_mm: 0.15, min_offset_mm: 15.0, min_support: 4, baseline_mm: 0.0, same_place_mm: 0.0, use_reference: false, min_support_with_reference: 2, require_reference_line: true }
    }
}

/// Farthest a light plane may pass from the middle of the stereo baseline, mm (POP 4: the
/// projector sits ~0.3 mm from the middle; the planes found pass 2-8 mm from it).
pub const MAX_PROJECTOR_DISTANCE_MM: f32 = 30.0;

impl CalibrationParams {
    /// A plane through (or near) one of the two camera centres: a back-projection plane of an
    /// image line, which every pairing of that line lies on, not a laser plane. With the baseline
    /// known, also a plane that misses the projector.
    pub fn degenerate(&self, normal: Vec3, offset: f32) -> bool {
        if offset.abs() < self.min_offset_mm || (self.baseline_mm > 0.0 && (normal.x * self.baseline_mm - offset).abs() < self.min_offset_mm) {
            return true;
        }
        // A light plane leaves the projector, which sits between the cameras: a plane far from
        // the baseline's middle is a surface of the scene that several stretches happen to lie
        // on (e.g. stretches at one depth: a plane facing the camera).
        self.baseline_mm > 0.0 && (normal.x * self.baseline_mm * 0.5 - offset).abs() > MAX_PROJECTOR_DISTANCE_MM
    }

    /// Counts distinct places instead of frames and uses a reference plane (a surface both
    /// families lie on) to drop ghost pairings, accepting only planes a reference line lies in
    /// and that the reference plane does not contradict. Meant for a calibration over a whole
    /// recording of a static scene (`laser_cross_classify` with `CAL_REF=1`), where the default
    /// accepts ghost planes.
    ///
    /// Measured on `usb-pop4-v1` `cross-marker/pass-2`: it accepts 1 plane (the default 16 to 28,
    /// mostly ghosts), far below the 4 the online path needs, so it is **not** the default and
    /// changes nothing in the app. A static scene cannot give a full plane set; see
    /// `docs/reports/2026-12-07-cross-lines-coverage.md`.
    pub fn reference_aware() -> Self {
        Self { same_place_mm: 4.0, use_reference: true, ..Self::default() }
    }
}

fn percentile_distance(points: &[Vec3], normal: Vec3, offset: f32, pct: f32) -> f32 {
    let mut d: Vec<f32> = points.iter().map(|p| (normal.dot(*p) - offset).abs()).collect();
    let k = ((d.len() as f32 - 1.0) * pct) as usize;
    *d.select_nth_unstable_by(k, f32::total_cmp).1
}

impl LaserPlaneSet {
    /// Greedy RANSAC over all candidates of all frames (see module docs).
    pub fn calibrate(frames: &[FrameCandidates], params: &CalibrationParams) -> Self {
        // Flatten: (frame, left chain) identifies a line stretch.
        struct Item<'a> {
            /// (frame, left chain): all pairings of one chain are one stretch when claimed.
            chain: (usize, usize),
            family: i8,
            points: &'a [Vec3],
            /// Where the stretch is (camera frame): stretches within `same_place_mm` of each
            /// other are one piece of evidence.
            centroid: Vec3,
            /// A pairing on the reference plane (a surface both families see).
            on_reference: bool,
        }
        /// Number of distinct places among the centroids, greedily (a stretch is new when it
        /// is farther than `radius` from every one counted).
        fn distinct_places(centroids: &[Vec3], radius: f32) -> usize {
            let mut kept: Vec<Vec3> = Vec::new();
            for c in centroids {
                if radius <= 0.0 || kept.iter().all(|k| k.distance(*c) > radius) {
                    kept.push(*c);
                }
            }
            kept.len()
        }
        // Support counts distinct places, not frames: a stretch still in the same place in the
        // next frame (a static scene) is the same evidence however many frames show it. Counted
        // per frame, four frames of one stretch were enough for `min_support` and a plane that
        // one wrong pairing of it defined became a "calibrated" plane.
        //
        // A reference plane (`reference.rs`) removes the ghosts: every pairing of a chain that
        // has one on the reference plane is wrong and neither defines nor supports a plane.
        let reference = params.use_reference.then(|| crate::reference::find_reference_plane(frames, params.tolerance_mm)).flatten();
        let classes = reference.as_ref().map(|r| crate::reference::classify(frames, r, params.tolerance_mm));
        if let Some(r) = &reference {
            log::info!("laser plane calibration: reference plane found ({} + {} chains in {} + {} frames)", r.chains[0], r.chains[1], r.frames[0], r.frames[1]);
        }
        let mut items = Vec::new();
        for (fi, f) in frames.iter().enumerate() {
            for (ci, (c, &fam)) in f.candidates.iter().zip(&f.families).enumerate() {
                let class = classes.as_ref().map(|cl| cl[fi][ci]);
                if class == Some(crate::reference::Pairing::Ghost) {
                    continue;
                }
                let centroid = c.points.iter().copied().sum::<Vec3>() / c.points.len().max(1) as f32;
                items.push(Item { chain: (fi, c.left), family: fam, points: &c.points, centroid, on_reference: class == Some(crate::reference::Pairing::OnReference) });
            }
        }
        let mut hypotheses = Vec::new();
        for it in &items {
            if let Some((n, d, rms, spread)) = fit_plane(it.points) {
                if spread >= params.min_spread_mm && rms < params.tolerance_mm * 0.5 && !params.degenerate(n, d) {
                    hypotheses.push((n, d, it.family));
                }
            }
        }
        let mut used = std::collections::HashSet::new();
        let mut planes = Vec::new();
        loop {
            // (count, plane, family, a stretch on the reference plane lies in it)
            let mut best: Option<(usize, Vec3, f32, i8, bool)> = None;
            for &(n, d, fam) in &hypotheses {
                // One place per chain: a chain's several pairings that fit are not more evidence.
                let mut seen = std::collections::HashSet::new();
                let mut has_reference = false;
                let places: Vec<Vec3> = items
                    .iter()
                    .filter(|it| it.family == fam && !used.contains(&it.chain) && percentile_distance(it.points, n, d, 0.9) < params.tolerance_mm && seen.insert(it.chain))
                    .map(|it| {
                        has_reference |= it.on_reference;
                        it.centroid
                    })
                    .collect();
                let count = distinct_places(&places, params.same_place_mm);
                // A line on the reference plane that lies in the plane is a second, independent
                // constraint (the plane must contain that line): two places are then enough.
                // With a reference plane in the frames, a plane no line of it lies in is
                // unchecked and not accepted: ghosts of the other surfaces define such planes.
                let needed = if has_reference {
                    params.min_support_with_reference
                } else if reference.is_some() && params.require_reference_line {
                    usize::MAX
                } else {
                    params.min_support
                };
                let score = if count >= needed { count } else { 0 };
                if best.as_ref().is_none_or(|b| score > b.0) {
                    best = Some((score, n, d, fam, has_reference));
                }
            }
            let Some((count, n, d, fam, _)) = best else { break };
            if count == 0 {
                break;
            }
            // Refit on the supporting points, then claim those stretches.
            let mut pts = Vec::new();
            let mut claimed = Vec::new();
            for it in &items {
                if it.family == fam && !used.contains(&it.chain) && percentile_distance(it.points, n, d, 0.9) < params.tolerance_mm {
                    pts.extend_from_slice(it.points);
                    claimed.push(it.chain);
                }
            }
            let (n2, d2, _, _) = fit_plane(&pts).unwrap_or((n, d, 0.0, 0.0));
            let (n2, d2) = if n2.dot(n) < 0.0 { (-n2, -d2) } else { (n2, d2) };
            used.extend(claimed);
            planes.push(LaserPlane { normal: n2.to_array(), offset: d2, family: fam, support: count as u32 });
            hypotheses.retain(|&(hn, hd, hf)| hf != fam || !(hn.dot(n2).abs() > 0.9995 && (hd * hn.dot(n2).signum() - d2).abs() < 1.0));
        }
        if let Some(r) = &reference {
            // A plane that picks ghost pairings of chains the reference plane explains is not a
            // light plane, whatever supported it: drop it.
            let before = planes.len();
            planes.retain(|pl| {
                let single = Self { planes: vec![*pl] };
                let a = crate::reference::agreement(&single, frames, r, params.tolerance_mm, 0.85);
                log::debug!("laser plane calibration: family {:+} support {} on reference chains: {} right, {} wrong", pl.family, pl.support, a.agree, a.contradict);
                a.contradict * 10 <= a.agree + a.contradict
            });
            if planes.len() < before {
                log::info!("laser plane calibration: {} of {} planes contradict the reference plane and were dropped", before - planes.len(), before);
            }
        }
        Self { planes }
    }

    /// Single-line mode: exactly one light plane. RANSAC over pairs of candidates (any shape,
    /// from any frame): the plane through both that most candidates agree with. Straight stretches
    /// at different depths constrain it jointly, so no curved surface is needed.
    pub fn calibrate_single(frames: &[FrameCandidates], params: &CalibrationParams) -> Self {
        let items: Vec<&[Vec3]> = frames.iter().flat_map(|f| f.candidates.iter().map(|c| c.points.as_slice())).filter(|p| p.len() >= 6).collect();
        if items.len() < params.min_support {
            return Self::default();
        }
        let mut seed = 0x9e3779b97f4a7c15u64;
        let mut rnd = |n: usize| {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed % n as u64) as usize
        };
        let mut best: Option<(usize, Vec3, f32)> = None;
        for _ in 0..3000 {
            let (a, b) = (items[rnd(items.len())], items[rnd(items.len())]);
            let (p0, p1, p2) = (a[0], a[a.len() - 1], b[b.len() / 2]);
            let n = (p1 - p0).cross(p2 - p0).normalize_or_zero();
            if n == Vec3::ZERO {
                continue;
            }
            let d = n.dot(p0);
            if params.degenerate(n, d) {
                continue;
            }
            let count = items.iter().filter(|it| percentile_distance(it, n, d, 0.9) < params.tolerance_mm * 2.0).count();
            if best.is_none_or(|b| count > b.0) {
                best = Some((count, n, d));
            }
        }
        let Some((count, n, d)) = best.filter(|b| b.0 >= params.min_support) else { return Self::default() };
        // Refine twice on the inlier points with a tightening band.
        let (mut n, mut d) = (n, d);
        for tol in [params.tolerance_mm * 2.0, params.tolerance_mm] {
            let pts: Vec<Vec3> = items.iter().filter(|it| percentile_distance(it, n, d, 0.9) < tol).flat_map(|it| it.iter().copied()).collect();
            if let Some((n2, d2, _, _)) = fit_plane(&pts) {
                (n, d) = if n2.dot(n) < 0.0 { (-n2, -d2) } else { (n2, d2) };
            }
        }
        Self { planes: vec![LaserPlane { normal: n.to_array(), offset: d, family: 0, support: count as u32 }] }
    }

    /// Cross lines from pairs of line stretches. A single stretch on a flat or gently curved
    /// surface is nearly straight, so the plane fitted to it alone is poorly determined (seen on a
    /// flat part over USB, 2026-12-08: single-stretch hypotheses gave planes scattered by tens of
    /// mm and 5 near-duplicate planes for a 30-line projector). Two stretches of the same light
    /// plane seen in different frames, at different depths, fix it. Greedy: per round, `samples`
    /// random same-family pairs from different frames are fitted; the plane most distinct
    /// stretches (counted once per frame and left chain) lie on wins, is refitted on them, and
    /// they are claimed. Stops when the best plane has fewer than `min_support` stretches or at
    /// `max_planes`.
    pub fn calibrate_pairs(frames: &[FrameCandidates], params: &CalibrationParams, samples: usize, max_planes: usize) -> Self {
        struct Item {
            stretch: (usize, usize),
            frame: usize,
            family: i8,
            points: Vec<Vec3>,
            probe: Vec<Vec3>,
        }
        let mut items = Vec::new();
        for (fi, f) in frames.iter().enumerate() {
            for (c, &fam) in f.candidates.iter().zip(&f.families) {
                if c.points.len() < 6 {
                    continue;
                }
                // Eight evenly spread points are enough to count support.
                let step = (c.points.len() as f32 / 8.0).max(1.0);
                let probe: Vec<Vec3> = (0..8.min(c.points.len())).map(|k| c.points[((k as f32 * step) as usize).min(c.points.len() - 1)]).collect();
                items.push(Item { stretch: (fi, c.left), frame: fi, family: fam, points: c.points.clone(), probe });
            }
        }
        let on_plane = |pts: &[Vec3], n: Vec3, d: f32| percentile_distance(pts, n, d, 0.9) < params.tolerance_mm;
        let mut seed = 0x2545f4914f6cdd1du64;
        let mut rnd = |n: usize| {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed % n.max(1) as u64) as usize
        };
        let mut used: std::collections::HashSet<(usize, usize)> = std::collections::HashSet::new();
        let mut planes = Vec::new();
        while planes.len() < max_planes {
            let free: Vec<usize> = (0..items.len()).filter(|&i| !used.contains(&items[i].stretch)).collect();
            if free.len() < 2 {
                break;
            }
            let mut best: Option<(usize, Vec3, f32, i8)> = None;
            for _ in 0..samples {
                let a = &items[free[rnd(free.len())]];
                let b = &items[free[rnd(free.len())]];
                if a.family != b.family || a.frame == b.frame {
                    continue;
                }
                let mut pts = a.probe.clone();
                pts.extend_from_slice(&b.probe);
                let Some((n, d, rms, _)) = fit_plane(&pts) else { continue };
                if rms > params.tolerance_mm * 0.5 || params.degenerate(n, d) || !on_plane(&a.points, n, d) || !on_plane(&b.points, n, d) {
                    continue;
                }
                let mut stretches = std::collections::HashSet::new();
                for &i in &free {
                    let it = &items[i];
                    if it.family == a.family && !stretches.contains(&it.stretch) && on_plane(&it.probe, n, d) {
                        stretches.insert(it.stretch);
                    }
                }
                if best.as_ref().is_none_or(|bst| stretches.len() > bst.0) {
                    best = Some((stretches.len(), n, d, a.family));
                }
            }
            let Some((count, n, d, fam)) = best else { break };
            if count < params.min_support {
                break;
            }
            let mut pts = Vec::new();
            let mut claimed = Vec::new();
            for &i in &free {
                let it = &items[i];
                if it.family == fam && on_plane(&it.points, n, d) {
                    pts.extend_from_slice(&it.points);
                    claimed.push(it.stretch);
                }
            }
            let (n2, d2, _, _) = fit_plane(&pts).unwrap_or((n, d, 0.0, 0.0));
            // One sign per plane: the offset (distance of the left camera centre) positive.
            let (n2, d2) = if d2 < 0.0 { (-n2, -d2) } else { (n2, d2) };
            used.extend(claimed);
            planes.push(LaserPlane { normal: n2.to_array(), offset: d2, family: fam, support: count as u32 });
        }
        Self { planes }
    }

    /// Keeps, per cross-line family, only the planes of one fan: the light planes of one family
    /// come from one projector and share an axis (POP 4 over USB, 2026-12-08: offsets 43-45 mm,
    /// tilts in equal steps). Planes off that axis (by more than `max_offset_mm`, or tilted
    /// against it by more than `max_tilt_deg`) are calibration strays and dropped; two planes
    /// closer than 0.4 of the median spacing around the axis are one line, the better supported
    /// is kept. Planes of family 0 (single line) are kept as they are.
    pub fn prune_to_fans(&self, max_offset_mm: f32, max_tilt_deg: f32) -> Self {
        let mut out: Vec<LaserPlane> = self.planes.iter().filter(|p| p.family == 0).copied().collect();
        for fam in [-1i8, 1] {
            // One sign per plane (offset >= 0), so normals of one fan point the same way.
            let mut planes: Vec<LaserPlane> = self
                .planes
                .iter()
                .filter(|p| p.family == fam)
                .map(|p| if p.offset < 0.0 { LaserPlane { normal: (-Vec3::from(p.normal)).to_array(), offset: -p.offset, ..*p } } else { *p })
                .collect();
            loop {
                let Some(fan) = Fan::fit(&planes) else { break };
                let worst = planes
                    .iter()
                    .enumerate()
                    .map(|(i, p)| (i, fan.violation(p, max_offset_mm, max_tilt_deg)))
                    .max_by(|a, b| a.1.total_cmp(&b.1));
                match worst {
                    Some((i, v)) if v > 1.0 => {
                        planes.remove(i);
                    }
                    _ => break,
                }
            }
            if let Some(fan) = Fan::fit(&planes) {
                planes.sort_by(|a, b| fan.angle(a).total_cmp(&fan.angle(b)));
                let gaps: Vec<f32> = planes.windows(2).map(|w| fan.angle(&w[1]) - fan.angle(&w[0])).collect();
                let merge_below = 0.4 * line_pitch(&gaps).max(DUPLICATE_ANGLE_RAD / 0.4);
                let mut kept: Vec<LaserPlane> = Vec::new();
                for p in planes {
                    match kept.last_mut() {
                        Some(last) if fan.angle(&p) - fan.angle(last) < merge_below => {
                            if p.support > last.support {
                                *last = p;
                            }
                        }
                        _ => kept.push(p),
                    }
                }
                planes = kept;
            }
            out.extend(planes);
        }
        Self { planes: out }
    }

    /// Planes of one cross-line family.
    pub fn family_count(&self, family: i8) -> usize {
        self.planes.iter().filter(|p| p.family == family).count()
    }

    /// A stored cross-line plane set that can be trusted: per family at least `min_per_family`
    /// planes, and [`prune_to_fans`](Self::prune_to_fans) keeps at least 90 % of them (a set this
    /// program calibrated was pruned before it was stored, and pruning again changes nothing).
    /// A fresh calibration is judged by the counts of its pruned set instead. The set the app
    /// cached over USB on 2026-12-04 (two planes per family in near-duplicates, 5 in all, for a
    /// projector with ~15 lines per family in the working range) fails this.
    pub fn plausible_cross(&self, min_per_family: usize) -> bool {
        let pruned = self.prune_to_fans(FAN_MAX_OFFSET_MM, FAN_MAX_TILT_DEG);
        [-1i8, 1].iter().all(|&f| self.family_count(f) >= min_per_family && pruned.family_count(f) * 10 >= self.family_count(f) * 9)
    }

    /// Best plane for a candidate: (plane index, fraction of points within `tol_mm`, rms).
    /// Planes of family 0 (single line) match candidates of either slope.
    pub fn best_fit(&self, family: i8, points: &[Vec3], tol_mm: f32) -> Option<(usize, f32, f32)> {
        self.best_fit_where(family, points, tol_mm, |_, _| true)
    }

    /// [`best_fit`](Self::best_fit) among planes the predicate accepts; the returned index is
    /// into this set (also for planes the predicate rejects).
    pub fn best_fit_where(&self, family: i8, points: &[Vec3], tol_mm: f32, keep: impl Fn(usize, &LaserPlane) -> bool) -> Option<(usize, f32, f32)> {
        let mut best: Option<(usize, f32, f32)> = None;
        for (k, pl) in self.planes.iter().enumerate() {
            if (pl.family != family && pl.family != 0) || !keep(k, pl) {
                continue;
            }
            let mut inl = 0usize;
            let mut sq = 0f32;
            for p in points {
                let d = pl.distance(*p);
                if d.abs() < tol_mm {
                    inl += 1;
                }
                sq += d * d;
            }
            let frac = inl as f32 / points.len().max(1) as f32;
            let rms = (sq / points.len().max(1) as f32).sqrt();
            if best.is_none_or(|b| frac > b.1 || (frac == b.1 && rms < b.2)) {
                best = Some((k, frac, rms));
            }
        }
        best
    }
}


/// Two planes of one fan closer than this around the axis (radians; 3.2 mm apart at 400 mm, a
/// quarter of the POP 4's line pitch of ~0.03 rad) are always one line.
pub const DUPLICATE_ANGLE_RAD: f32 = 0.008;

/// The angular pitch of a fan's lines from the gaps between neighbouring planes. Near-duplicate
/// gaps (below [`DUPLICATE_ANGLE_RAD`]) are ignored, and a set with missing lines has gaps of
/// whole multiples of the pitch, so the pitch is the smallest gap of at least a quarter of the
/// median of the rest (the median alone grows with missing lines and shrinks with duplicates).
/// 0 without usable gaps.
fn line_pitch(gaps: &[f32]) -> f32 {
    let mut real: Vec<f32> = gaps.iter().copied().filter(|&g| g >= DUPLICATE_ANGLE_RAD).collect();
    real.sort_by(f32::total_cmp);
    let Some(&median) = real.get(real.len() / 2) else { return 0.0 };
    real.iter().copied().find(|&g| g >= 0.25 * median).unwrap_or(median)
}

/// Defaults for [`LaserPlaneSet::prune_to_fans`].
pub const FAN_MAX_OFFSET_MM: f32 = 1.5;
pub const FAN_MAX_TILT_DEG: f32 = 1.5;

/// The common axis of one family's planes: direction `axis` (in every plane), a point `centre`
/// on it, and two directions spanning the plane normals.
struct Fan {
    axis: Vec3,
    centre: Vec3,
    e1: Vec3,
    e2: Vec3,
}

impl Fan {
    /// Support-weighted fit; `None` with fewer than three planes (no axis to judge against).
    fn fit(planes: &[LaserPlane]) -> Option<Self> {
        if planes.len() < 3 {
            return None;
        }
        let mut m = [[0f32; 3]; 3];
        let mut rhs = Vec3::ZERO;
        for p in planes {
            let n = Vec3::from(p.normal);
            let w = (p.support.max(1) as f32).sqrt();
            let a = n.to_array();
            for i in 0..3 {
                for j in 0..3 {
                    m[i][j] += w * a[i] * a[j];
                }
            }
            rhs += w * p.offset * n;
        }
        let (vals, vecs) = eigen_sym3(m);
        let axis = vecs[0].normalize_or_zero();
        if axis == Vec3::ZERO || vals[1] <= 0.0 {
            return None;
        }
        // Point on the axis: least squares in the two well-determined directions (each term is
        // independent of the eigenvector's sign).
        let (v2, v1) = (vecs[2].normalize(), vecs[1].normalize());
        let centre = v2 * (v2.dot(rhs) / vals[2]) + v1 * (v1.dot(rhs) / vals[1]);
        // Angles around the axis measured from the mean normal: a fan spans far less than pi, so
        // no plane sits at the atan2 seam, and the order does not depend on eigenvector signs.
        let mean: Vec3 = planes.iter().map(|p| (p.support.max(1) as f32).sqrt() * Vec3::from(p.normal)).sum();
        let e1 = (mean - axis * mean.dot(axis)).normalize_or_zero();
        if e1 == Vec3::ZERO {
            return None;
        }
        let e2 = axis.cross(e1);
        Some(Self { axis, centre, e1, e2 })
    }

    /// > 1 when the plane is off the fan by more than the limits.
    fn violation(&self, p: &LaserPlane, max_offset_mm: f32, max_tilt_deg: f32) -> f32 {
        let n = Vec3::from(p.normal);
        let off = (n.dot(self.centre) - p.offset).abs() / max_offset_mm;
        let tilt = n.dot(self.axis).abs().asin().to_degrees() / max_tilt_deg;
        off.max(tilt)
    }

    /// Angle of the plane normal around the axis, radians.
    fn angle(&self, p: &LaserPlane) -> f32 {
        let n = Vec3::from(p.normal);
        n.dot(self.e2).atan2(n.dot(self.e1))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A fan of `count` planes per family around an axis through `centre`, tilt step `step`.
    fn fan(family: i8, count: usize, step: f32) -> Vec<LaserPlane> {
        let centre = Vec3::new(55.0, -4.0, 0.0);
        let e1 = Vec3::new(0.86, -0.51 * family as f32, 0.0).normalize();
        let e2 = Vec3::Z;
        (0..count)
            .map(|k| {
                let a = (k as f32 - (count as f32 - 1.0) / 2.0) * step;
                let n = (e1 * a.cos() + e2 * a.sin()).normalize();
                LaserPlane { normal: n.to_array(), offset: n.dot(centre), family, support: 20 }
            })
            .collect()
    }

    /// A straight stretch of `n` points on a plane, around depth `z` (optical frame).
    fn stretch(p: &LaserPlane, z: f32, y0: f32, n: usize) -> Vec<Vec3> {
        let nn = Vec3::from(p.normal);
        (0..n)
            .map(|i| {
                let y = y0 + i as f32 * 0.8;
                let zz = z + i as f32 * 0.05;
                Vec3::new((p.offset - nn.y * y - nn.z * zz) / nn.x, y, zz)
            })
            .collect()
    }

    fn candidate(left: usize, points: Vec<Vec3>) -> Candidate {
        let pixels = vec![(0.0, 0.0); points.len()];
        Candidate { left, right: 0, points, pixels }
    }

    #[test]
    fn pairs_of_straight_stretches_recover_every_plane_of_both_fans() {
        let truth: Vec<LaserPlane> = fan(-1, 12, 0.03).into_iter().chain(fan(1, 12, 0.03)).collect();
        let mut frames = Vec::new();
        let mut seed = 7u32;
        let mut rnd = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed >> 8) as f32 / (1u32 << 24) as f32
        };
        for f in 0..60 {
            let fam = if f % 2 == 0 { -1 } else { 1 };
            let mut cands = Vec::new();
            let mut fams = Vec::new();
            for (k, p) in truth.iter().filter(|p| p.family == fam).enumerate() {
                if rnd() < 0.5 {
                    continue;
                }
                cands.push(candidate(k, stretch(p, 200.0 + 150.0 * rnd(), -30.0 + 40.0 * rnd(), 40)));
                fams.push(fam);
            }
            // Wrong pairings: straight stretches on no light plane.
            for j in 0..6 {
                let n = Vec3::new(0.8 + 0.1 * rnd(), 0.5 * fam as f32 * -1.0 + 0.2 * rnd(), 0.4 * rnd() - 0.2).normalize();
                let wrong = LaserPlane { normal: n.to_array(), offset: 20.0 + 70.0 * rnd(), family: fam, support: 0 };
                cands.push(candidate(100 + j, stretch(&wrong, 200.0 + 150.0 * rnd(), -30.0 + 40.0 * rnd(), 40)));
                fams.push(fam);
            }
            frames.push(FrameCandidates { candidates: cands, families: fams });
        }
        let params = CalibrationParams { baseline_mm: 118.63, ..CalibrationParams::default() };
        let set = LaserPlaneSet::calibrate_pairs(&frames, &params, 20_000, 60).prune_to_fans(FAN_MAX_OFFSET_MM, FAN_MAX_TILT_DEG);
        for t in &truth {
            let found = set.planes.iter().filter(|p| p.family == t.family).any(|p| Vec3::from(p.normal).dot(Vec3::from(t.normal)) > 0.99995 && (p.offset - t.offset).abs() < 0.3);
            assert!(found, "plane {t:?} not found in {set:?}");
        }
        assert_eq!(set.planes.len(), truth.len(), "extra planes: {set:?}");
        assert!(set.plausible_cross(6));
    }

    #[test]
    fn planes_through_the_right_camera_are_degenerate() {
        let params = CalibrationParams { baseline_mm: 118.63, ..CalibrationParams::default() };
        // Through (baseline, 0, 0): every pairing of a right image line lies on such a plane.
        let n = Vec3::new(0.86, 0.5, 0.1).normalize();
        assert!(params.degenerate(n, n.x * 118.63));
        assert!(params.degenerate(n, 3.0), "through the left camera");
        assert!(!params.degenerate(n, n.dot(Vec3::new(55.0, -4.0, 0.0))), "a light plane through the projector");
        assert!(!CalibrationParams::default().degenerate(n, n.x * 118.63), "baseline unknown: not checked");
        assert!(params.degenerate(Vec3::Z, 220.0), "a surface facing the camera");
    }

    #[test]
    fn fan_pruning_drops_strays_and_duplicates() {
        let mut planes = fan(1, 10, 0.03);
        let good = planes.len();
        // A stray far off the fan's axis, and a weaker near-copy of a real line.
        let n = Vec3::new(0.85, -0.5, 0.1).normalize();
        planes.push(LaserPlane { normal: n.to_array(), offset: 70.0, family: 1, support: 30 });
        let mut dup = planes[4];
        let dn = (Vec3::from(dup.normal) + Vec3::new(0.0, 0.0, 0.003)).normalize();
        dup.normal = dn.to_array();
        dup.support = 3;
        planes.push(dup);
        // Same plane with the opposite sign convention counts once too.
        let flipped = LaserPlane { normal: (-Vec3::from(planes[2].normal)).to_array(), offset: -planes[2].offset, support: 1, ..planes[2] };
        planes.push(flipped);
        let pruned = LaserPlaneSet { planes }.prune_to_fans(FAN_MAX_OFFSET_MM, FAN_MAX_TILT_DEG);
        assert_eq!(pruned.family_count(1), good, "{pruned:?}");
        assert!(pruned.planes.iter().all(|p| p.offset > 0.0 && p.support == 20));
    }

    #[test]
    fn a_fan_with_every_line_doubled_prunes_back_to_one_plane_per_line() {
        // Over-bright calibrations split lines into near-copies: here every line has one.
        let mut planes = fan(-1, 10, 0.03);
        let copies: Vec<LaserPlane> = planes
            .iter()
            .map(|p| {
                let n = (Vec3::from(p.normal) + Vec3::new(0.0, 0.0, 0.002)).normalize();
                LaserPlane { normal: n.to_array(), offset: n.dot(Vec3::new(55.0, -4.0, 0.0)), support: 2, ..*p }
            })
            .collect();
        planes.extend(copies);
        let pruned = LaserPlaneSet { planes }.prune_to_fans(FAN_MAX_OFFSET_MM, FAN_MAX_TILT_DEG);
        assert_eq!(pruned.family_count(-1), 10, "{pruned:?}");
        assert!(pruned.planes.iter().all(|p| p.support == 20), "the better supported copy is kept");
    }

    #[test]
    fn a_fan_with_missing_lines_keeps_its_close_neighbours_and_pruning_twice_changes_nothing() {
        // The first marker calibration may know only the lines that crossed markers.
        let all = fan(1, 21, 0.03);
        let subset: Vec<LaserPlane> = [0usize, 1, 4, 7, 10, 13, 14, 17, 20].iter().map(|&i| all[i]).collect();
        let pruned = LaserPlaneSet { planes: subset.clone() }.prune_to_fans(FAN_MAX_OFFSET_MM, FAN_MAX_TILT_DEG);
        assert_eq!(pruned.family_count(1), subset.len(), "real neighbours merged: {pruned:?}");
        let again = pruned.prune_to_fans(FAN_MAX_OFFSET_MM, FAN_MAX_TILT_DEG);
        assert_eq!(again.family_count(1), pruned.family_count(1));
    }

    #[test]
    fn the_collapsed_set_cached_over_usb_is_not_plausible() {
        // `laser_planes_cross_<rig>.json` written on 2026-12-04: 3 + 2 planes, near-duplicates.
        let p = |n: [f32; 3], offset: f32, family: i8| LaserPlane { normal: n, offset, family, support: 10 };
        let cached = LaserPlaneSet {
            planes: vec![
                p([0.88359994, 0.46126032, 0.080561355], 44.786674, -1),
                p([0.87106806, -0.4860934, -0.07038175], 50.111145, 1),
                p([0.8509471, 0.5231236, 0.047229808], 42.679787, -1),
                p([0.8689968, -0.49191692, -0.053500246], 50.294746, 1),
                p([0.8790953, 0.46287268, 0.11375561], 45.671673, -1),
            ],
        };
        assert!(!cached.plausible_cross(6));
        let full = LaserPlaneSet { planes: fan(-1, 15, 0.03).into_iter().chain(fan(1, 15, 0.03)).collect() };
        assert!(full.plausible_cross(6));
    }

    #[test]
    fn fits_plane_and_eigenvectors() {
        let n = Vec3::new(0.86, 0.48, 0.17).normalize();
        let (a, b) = (n.any_orthonormal_pair().0, n.any_orthonormal_pair().1);
        let pts: Vec<Vec3> = (0..50).map(|i| n * 40.0 + a * (i as f32) + b * ((i * i) as f32 * 0.05)).collect();
        let (fit_n, d, rms, spread) = fit_plane(&pts).unwrap();
        assert!(fit_n.dot(n).abs() > 0.9999);
        assert!((d.abs() - 40.0).abs() < 1e-2);
        assert!(rms < 1e-2 && spread > 1.0, "rms {rms} spread {spread}");
    }
}
