//! Scores one simulated pass against the simulator's exact truth.
//!
//! `T` is the true sensor pose in the object's frame, `P` the tracker's pose in its own frame, and
//! the anchor `A` takes the tracker's frame to the object's. All angles are `2 atan2(|v|, |w|)` in
//! `f64`: an `acos` in `f32` cannot tell angles below about 0.04 degrees from zero. Every list is
//! sorted before a quantile or sum is taken, so no number depends on the order of points.

use glam::{DQuat, DVec3, Vec3};
use scancraft_core::Transform;
use scancraft_driver::mock::MOCK_MARKERS;
use serde_json::{json, Value};
use std::collections::{HashMap, HashSet};

/// A frame is misplaced when it is farther off than this.
pub const BAD_DEG: f64 = 1.0;
pub const BAD_MM: f64 = 5.0;
/// The point whose shift counts as drift: the middle of the object.
const CENTRE: DVec3 = DVec3::new(0.0, 0.0, 44.0);
const MIN_DRIFT_PAIRS: usize = 5;
const COVERAGE_CELL_MM: f64 = 2.0;
const COVERAGE_REACH_MM: f64 = 1.5;
const COVERAGE_MIN_VIEWS: u32 = 3;
const MARKER_MATCH_MM: f64 = 2.0;

// ------------------------------------------------------------------------------------- poses

/// A rigid pose in `f64`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub q: DQuat,
    pub t: DVec3,
}

impl Pose {
    pub const IDENTITY: Self = Self {
        q: DQuat::IDENTITY,
        t: DVec3::ZERO,
    };

    pub fn of(t: &Transform) -> Self {
        Self {
            q: t.rotation.as_dquat().normalize(),
            t: t.translation.as_dvec3(),
        }
    }

    pub fn inverse(&self) -> Self {
        let q = self.q.conjugate();
        Self {
            q,
            t: -(q * self.t),
        }
    }

    /// `self` after `b`.
    pub fn then(&self, b: &Pose) -> Self {
        Self {
            q: (self.q * b.q).normalize(),
            t: self.q * b.t + self.t,
        }
    }

    pub fn apply(&self, p: DVec3) -> DVec3 {
        self.q * p + self.t
    }

    pub fn angle_deg(&self) -> f64 {
        2.0 * self.q.xyz().length().atan2(self.q.w.abs()).to_degrees()
    }
}

/// Angle (degrees) and distance of the sensor positions (mm) between two poses.
pub fn pose_error(got: &Pose, want: &Pose) -> (f64, f64) {
    let turn = Pose {
        q: got.q * want.q.conjugate(),
        t: DVec3::ZERO,
    };
    (turn.angle_deg(), got.t.distance(want.t))
}

fn is_bad((deg, mm): (f64, f64)) -> bool {
    deg > BAD_DEG || mm > BAD_MM
}

/// How far the sensor has gone round the object since the first frame, degrees, positive in the
/// direction the pass takes as a whole: the azimuth of the true sensor position, unwrapped. (On a
/// turntable the azimuth itself runs backwards. A swaying scanner may start the other way: those
/// frames are below 0. Folding them up would pair them with the wrong frames one turn later.)
pub fn true_turns(truth: &[Pose]) -> Vec<f64> {
    let mut total = 0.0f64;
    let mut last: Option<f64> = None;
    let turns: Vec<f64> = truth
        .iter()
        .map(|t| {
            let azimuth = t.t.y.atan2(t.t.x).to_degrees();
            if let Some(last) = last {
                let step = azimuth - last;
                total += step - 360.0 * (step / 360.0).round();
            }
            last = Some(azimuth);
            total
        })
        .collect();
    let farthest = turns
        .iter()
        .copied()
        .fold(0.0, |a: f64, b| if b.abs() > a.abs() { b } else { a });
    turns.iter().map(|t| t * farthest.signum()).collect()
}

// ------------------------------------------------------------------------------------- input

/// What became of one frame of the pass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Outcome {
    /// Never arrived.
    Dropped,
    /// The scanner was covered: no depth, nothing to track.
    Blanked,
    /// The pipeline gave no status for a frame that was not blanked.
    Skipped,
    /// Thrown away by the Auto motion setting.
    RolledBack,
    /// A status, but no pose yet.
    Idle,
    Lost,
    /// Not fed because the pass had been lost for long (`cases::LOST_PATIENCE`): lost too.
    LeftOut,
    Tracked(Pose),
}

/// A frame the tracker stored: which one, where, and how many points it holds.
#[derive(Clone, Copy, Debug)]
pub struct Stored {
    /// Place in the pass, from 0.
    pub frame: usize,
    pub pose: Pose,
    pub points: usize,
}

/// How the tracker's frame is tied to the object's.
#[derive(Clone, Copy, Debug)]
pub enum Anchor {
    /// By the first tracked frame: `A = T_0 P_0^-1`.
    FirstPose,
    /// Known beforehand (a stored marker map).
    Known(Pose),
}

/// One finished pass.
pub struct PassRun<'a> {
    /// One per frame, in order.
    pub outcomes: Vec<Outcome>,
    /// The true pose of every frame.
    pub truth: &'a [Pose],
    /// Largest regular step of the turn between two frames, degrees.
    pub step_deg: f64,
    pub anchor: Anchor,
    pub stored: Vec<Stored>,
    /// Fused points, tracker frame.
    pub points: Vec<Vec3>,
    /// Marker map, tracker frame; `None` without markers.
    pub map: Option<Vec<Vec3>>,
    pub turntable: bool,
    pub shape: Shape,
    /// See [`coverage_cells`].
    pub cells: &'a [DVec3],
    /// CSV fields for the fit and loss reason at each input.
    pub diagnostics: Vec<String>,
    /// Time around each `process` call with the place of its frame, ms.
    pub times_ms: Vec<(usize, f64)>,
    pub fusion_wait_ms: f64,
}

// ------------------------------------------------------------------------------------- scoring

/// Every metric of a pass, by its name in the result file.
pub fn score(run: &PassRun) -> Value {
    let turns = true_turns(run.truth);
    let tracked: Vec<(usize, Pose)> = run
        .outcomes
        .iter()
        .enumerate()
        .filter_map(|(k, o)| {
            if let Outcome::Tracked(p) = o {
                Some((k, *p))
            } else {
                None
            }
        })
        .collect();
    let anchor = match run.anchor {
        Anchor::Known(a) => Some(a),
        Anchor::FirstPose => tracked
            .first()
            .map(|(k, p)| run.truth[*k].then(&p.inverse())),
    };
    let a = anchor.unwrap_or(Pose::IDENTITY);

    let errors: Vec<(f64, f64)> = tracked
        .iter()
        .map(|(k, p)| pose_error(&a.then(p), &run.truth[*k]))
        .collect();
    let rot = sorted(errors.iter().map(|e| e.0));
    let trans = sorted(errors.iter().map(|e| e.1));
    let at_270: Vec<(f64, f64)> = tracked
        .iter()
        .zip(&errors)
        .filter(|((k, _), _)| (255.0..=285.0).contains(&turns[*k]))
        .map(|(_, e)| *e)
        .collect();
    let drift = drift_per_turn(&tracked, &a, run.truth, &turns, run.step_deg);

    let count = |want: fn(&Outcome) -> bool| run.outcomes.iter().filter(|o| want(o)).count();
    let dropped = count(|o| *o == Outcome::Dropped);
    let blanked = count(|o| *o == Outcome::Blanked);
    let rolled_back = count(|o| *o == Outcome::RolledBack);
    let fed = run.outcomes.len() - dropped;
    let first = tracked.first().map(|t| t.0);
    let (lost, lost_longest) = lost_frames(&run.outcomes[first.unwrap_or(run.outcomes.len())..]);

    let stored_points: usize = run.stored.iter().map(|s| s.points).sum();
    let wrong_points: usize = run
        .stored
        .iter()
        .filter(|s| is_bad(pose_error(&a.then(&s.pose), &run.truth[s.frame])))
        .map(|s| s.points)
        .sum();

    let placed: Vec<DVec3> = if anchor.is_some() {
        run.points.iter().map(|p| a.apply(p.as_dvec3())).collect()
    } else {
        Vec::new()
    };
    let (scenery, object): (Vec<DVec3>, Vec<DVec3>) = placed
        .iter()
        .partition(|p| run.turntable && is_scenery(**p));
    let surface = sorted(object.iter().map(|p| run.shape.distance(*p)));
    let over_1mm = surface.iter().filter(|d| **d > 1.0).count();

    let (map_true, map_false) = match (&run.map, anchor) {
        (Some(map), Some(a)) => {
            let on = map
                .iter()
                .filter(|p| nearest_sticker(a.apply(p.as_dvec3())).1 <= MARKER_MATCH_MM)
                .count();
            (json!(on), json!(map.len() - on))
        }
        _ => (Value::Null, Value::Null),
    };
    let times = sorted(run.times_ms.iter().map(|t| t.1));

    json!({
        "rot_worst_deg": number(rot.last().copied()),
        "rot_median_deg": number(quantile(&rot, 0.5)),
        "trans_worst_mm": number(trans.last().copied()),
        "trans_median_mm": number(quantile(&trans, 0.5)),
        "bad_frames": errors.iter().filter(|e| is_bad(**e)).count(),
        "err_270_deg": number(quantile(&sorted(at_270.iter().map(|e| e.0)), 0.5)),
        "err_270_mm": number(quantile(&sorted(at_270.iter().map(|e| e.1)), 0.5)),
        "drift_deg_per_turn": number(drift.map(|d| d.0)),
        "drift_mm_per_turn": number(drift.map(|d| d.1)),
        "frames_fed": fed,
        "frames_dropped": dropped,
        "frames_blanked": blanked,
        "frames_skipped": count(|o| *o == Outcome::Skipped),
        "frames_rolled_back": rolled_back,
        "frames_left_out": count(|o| *o == Outcome::LeftOut),
        "tracked_share": share(tracked.len(), fed - blanked - rolled_back),
        "first_pose_frame": first.map(|k| k + 1),
        "lost": lost,
        "lost_longest": lost_longest,
        "wrong_pose_share": share(wrong_points, stored_points),
        "surface_median_mm": number(quantile(&surface, 0.5)),
        "surface_p95_mm": number(quantile(&surface, 0.95)),
        "surface_over_1mm_share": share(over_1mm, surface.len()),
        "scenery_share": if run.turntable { share(scenery.len(), placed.len()) } else { Value::Null },
        "coverage": if run.cells.is_empty() { Value::Null } else { json!(coverage(run.cells, &object)) },
        "map_true": map_true,
        "map_false": map_false,
        "time_ms_median": number(quantile(&times, 0.5)),
        "time_ms_p95": number(quantile(&times, 0.95)),
        "fusion_wait_ms": run.fusion_wait_ms,
        "stored_frames": run.stored.len(),
        "points_fused": run.points.len(),
        "turn_total_deg": turns.iter().copied().fold(0.0, f64::max),
    })
}

fn number(v: Option<f64>) -> Value {
    v.map_or(Value::Null, |v| json!(v))
}

fn share(part: usize, all: usize) -> Value {
    if all == 0 {
        Value::Null
    } else {
        json!(part as f64 / all as f64)
    }
}

fn sorted(values: impl Iterator<Item = f64>) -> Vec<f64> {
    let mut v: Vec<f64> = values.collect();
    v.sort_by(f64::total_cmp);
    v
}

/// Quantile `q` of sorted values.
fn quantile(sorted: &[f64], q: f64) -> Option<f64> {
    (!sorted.is_empty()).then(|| sorted[((sorted.len() - 1) as f64 * q).round() as usize])
}

/// Lost frames, and the longest run of them without a tracked frame in between.
fn lost_frames(outcomes: &[Outcome]) -> (usize, usize) {
    let (mut lost, mut run, mut longest) = (0, 0, 0);
    for o in outcomes {
        match o {
            Outcome::Lost | Outcome::LeftOut => {
                lost += 1;
                run += 1;
                longest = longest.max(run);
            }
            Outcome::Tracked(_) => run = 0,
            _ => {}
        }
    }
    (lost, longest)
}

/// How much the error grows over one full turn: medians over all pairs of tracked frames one turn
/// apart. `None` with too few pairs.
fn drift_per_turn(
    tracked: &[(usize, Pose)],
    a: &Pose,
    truth: &[Pose],
    turns: &[f64],
    step_deg: f64,
) -> Option<(f64, f64)> {
    let tolerance = step_deg.max(1.0) + 1e-6;
    let errors: Vec<(f64, Pose)> = tracked
        .iter()
        .map(|(k, p)| (turns[*k], a.then(p).then(&truth[*k].inverse())))
        .collect();
    let (mut deg, mut mm) = (Vec::new(), Vec::new());
    for (i, (turn_i, e_i)) in errors.iter().enumerate() {
        for (turn_j, e_j) in &errors[i + 1..] {
            if ((turn_j - turn_i).abs() - 360.0).abs() <= tolerance {
                let d = e_j.then(&e_i.inverse());
                deg.push(d.angle_deg());
                mm.push(d.apply(CENTRE).distance(CENTRE));
            }
        }
    }
    if deg.len() < MIN_DRIFT_PAIRS {
        return None;
    }
    Some((
        quantile(&sorted(deg.into_iter()), 0.5)?,
        quantile(&sorted(mm.into_iter()), 0.5)?,
    ))
}

// ------------------------------------------------------------------------------------- shape

pub const BRACKET: [([f32; 3], [f32; 3]); 4] = [
        ([-73., -39., 0.], [65., 42., 15.]),
        ([-70., -34., 15.], [-49., 36., 93.]),
        ([28., 12., 15.], [60., 35., 54.]),
        ([-49., -30., 15.], [4., -12., 34.]),
    ];

/// The simulated scene's exact surface, turntable frame, mm.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shape {
    /// Turntable disc, fluted vase, canister and block.
    Desk,
    Bracket,
    /// Turntable disc and a vase without flutes.
    SmoothVase,
    /// The same with the vase standing at [`CLOSE_VASE_AT`].
    #[allow(dead_code)]
    CloseVase,
}

/// Where the vase of [`Shape::CloseVase`] stands on the disc, mm.
pub const CLOSE_VASE_AT: [f64; 2] = [40.0, 0.0];

/// The turntable's rim outwards and everything below its top: the static table and wall.
pub fn is_scenery(p: DVec3) -> bool {
    p.z < -3.0 || p.x.hypot(p.y) > 107.0
}

pub const PARTS: [&str; 4] = ["disc", "canister", "block", "vase"];

impl Shape {
    /// Signed distance to each of [`PARTS`] (negative inside).
    fn parts(self, p: DVec3) -> [f64; 4] {
        let disc = cylinder(p.x.hypot(p.y) - 105.0, p.z, -8.0, 0.0);
        match self {
            Shape::SmoothVase => [disc, f64::INFINITY, f64::INFINITY, vase(p, 0.0)],
            Shape::CloseVase => {
                let [x, y] = CLOSE_VASE_AT;
                let at = p - DVec3::new(x, y, 0.0);
                [disc, f64::INFINITY, f64::INFINITY, vase(at, 0.0)]
            }
            Shape::Bracket => BRACKET.map(|(lo, hi)| {
                let lo = DVec3::from_array(lo.map(f64::from));
                let hi = DVec3::from_array(hi.map(f64::from));
                let q = (lo - p).max(p - hi);
                q.max(DVec3::ZERO).length() + q.max_element().min(0.)
            }),
            Shape::Desk => [
                disc,
                cylinder((p.x - 66.0).hypot(p.y - 14.0) - 21.0, p.z, 0.0, 76.0),
                block(p),
                vase(p, 2.5),
            ],
        }
    }

    /// Distance to the surface.
    pub fn distance(self, p: DVec3) -> f64 {
        self.parts(p)
            .into_iter()
            .fold(f64::INFINITY, f64::min)
            .abs()
    }

    /// The part a point lies on (index into [`PARTS`]) and the distance to it.
    pub fn nearest_part(self, p: DVec3) -> (usize, f64) {
        self.parts(p)
            .into_iter()
            .map(f64::abs)
            .enumerate()
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .expect("four parts")
    }
}

/// Signed distance to a body with a flat bottom and top whose side is `radial` away.
fn cylinder(radial: f64, z: f64, bottom: f64, top: f64) -> f64 {
    let axial = (bottom - z).max(z - top);
    if radial > 0.0 && axial > 0.0 {
        radial.hypot(axial)
    } else {
        radial.max(axial)
    }
}

fn block(p: DVec3) -> f64 {
    let (s, c) = 22.0f64.to_radians().sin_cos();
    let (x, y) = (p.x + 62.0, p.y + 14.0);
    let q =
        DVec3::new(c * x + s * y, -s * x + c * y, p.z - 24.0).abs() - DVec3::new(18.0, 15.0, 24.0);
    q.max(DVec3::ZERO).length() + q.max_element().min(0.0)
}

fn vase(p: DVec3, flutes: f64) -> f64 {
    let r = p.x.hypot(p.y);
    let dz = p.z.clamp(0.0, 115.0) - 55.0;
    let angle = 6.0 * p.y.atan2(p.x);
    let radius =
        32.0 + 9.0 * (0.055 * dz).cos() - 8.0 * (0.015 * dz).powi(2) + flutes * angle.sin();
    // To first order the distance is the radial difference over the length of its gradient.
    let side = if radius <= 14.0 {
        r - 14.0
    } else {
        let by_z = -9.0 * 0.055 * (0.055 * dz).sin() - 16.0 * 0.015 * 0.015 * dz;
        let by_angle = 6.0 * flutes * angle.cos();
        (r - radius) / (1.0 + by_z * by_z + (by_angle / r.max(1.0)).powi(2)).sqrt()
    };
    cylinder(side, p.z, 0.0, 115.0)
}

/// How far clean frames placed at their true pose lie from the shape, per part: errors below this
/// come from the renderer, not from tracking. `points`: object frame, without scenery.
pub fn renderer_floor(shape: Shape, points: &[DVec3]) -> Value {
    let mut by_part: [Vec<f64>; 4] = Default::default();
    for p in points {
        let (part, d) = shape.nearest_part(*p);
        by_part[part].push(d);
    }
    let mut out = serde_json::Map::new();
    let names = if shape == Shape::Bracket { ["base", "tall", "short", "rib"] } else { PARTS };
    for (name, d) in names.iter().zip(by_part) {
        let d = sorted(d.into_iter());
        if !d.is_empty() {
            out.insert((*name).into(), json!({ "median_mm": quantile(&d, 0.5), "p99_mm": quantile(&d, 0.99), "points": d.len() }));
        }
    }
    let all = sorted(points.iter().map(|p| shape.distance(*p)));
    out.insert("all".into(), json!({ "median_mm": quantile(&all, 0.5), "p99_mm": quantile(&all, 0.99), "points": all.len() }));
    Value::Object(out)
}

// ------------------------------------------------------------------------------------- coverage

fn cell_of(p: DVec3, size: f64) -> [i32; 3] {
    (p / size).floor().to_array().map(|v| v as i32)
}

/// The surface a pass should cover: the 2 mm cells of the object that at least three of the
/// sampled clean `views` (points at their true pose) saw, each as the mean of its points.
pub fn coverage_cells(views: &[Vec<DVec3>], turntable: bool) -> Vec<DVec3> {
    let mut cells: HashMap<[i32; 3], (u32, DVec3, u32)> = HashMap::new();
    for view in views {
        let mut seen = HashSet::new();
        for &p in view
            .iter()
            .filter(|p| p.z > 5.0 && !(turntable && is_scenery(**p)))
        {
            let key = cell_of(p, COVERAGE_CELL_MM);
            let cell = cells.entry(key).or_default();
            cell.0 += u32::from(seen.insert(key));
            cell.1 += p;
            cell.2 += 1;
        }
    }
    let mut out: Vec<([i32; 3], DVec3)> = cells
        .into_iter()
        .filter(|(_, c)| c.0 >= COVERAGE_MIN_VIEWS)
        .map(|(k, c)| (k, c.1 / c.2 as f64))
        .collect();
    out.sort_by_key(|c| c.0);
    out.into_iter().map(|c| c.1).collect()
}

/// Share of `cells` with a point within 1.5 mm.
pub fn coverage(cells: &[DVec3], points: &[DVec3]) -> f64 {
    let mut grid: HashMap<[i32; 3], Vec<DVec3>> = HashMap::new();
    for &p in points {
        grid.entry(cell_of(p, COVERAGE_REACH_MM))
            .or_default()
            .push(p);
    }
    let hit = |c: &&DVec3| {
        let [x, y, z] = cell_of(**c, COVERAGE_REACH_MM);
        (-1..=1).any(|dx| {
            (-1..=1).any(|dy| {
                (-1..=1).any(|dz| {
                    grid.get(&[x + dx, y + dy, z + dz]).is_some_and(|near| {
                        near.iter().any(|p| p.distance(**c) <= COVERAGE_REACH_MM)
                    })
                })
            })
        })
    };
    cells.iter().filter(hit).count() as f64 / cells.len().max(1) as f64
}

// ------------------------------------------------------------------------------------- markers

/// The nearest true sticker and its distance (object frame).
fn nearest_sticker(p: DVec3) -> (DVec3, f64) {
    let stickers = MOCK_MARKERS
        .iter()
        .map(|m| DVec3::new(m[0] as f64, m[1] as f64, 0.0));
    stickers
        .map(|m| (m, m.distance(p)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .expect("the simulator has stickers")
}

/// The object <- map transform of a captured marker map, fitted to the true stickers from `guess`.
/// Fails when the map does not lie on them: nothing tracked on it could be judged.
pub fn map_anchor(map: &[Vec3], guess: &Pose) -> Result<Pose, String> {
    let mut a = *guess;
    let mut distances = Vec::new();
    for _ in 0..5 {
        let pairs: Vec<(Vec3, DVec3)> = map
            .iter()
            .filter_map(|p| {
                let (sticker, d) = nearest_sticker(a.apply(p.as_dvec3()));
                (d < 8.0).then_some((*p, sticker))
            })
            .collect();
        if pairs.len() < 3 {
            return Err(format!(
                "the captured map has {} markers, only {} of them near a true sticker",
                map.len(),
                pairs.len()
            ));
        }
        let (from, to): (Vec<Vec3>, Vec<Vec3>) =
            pairs.iter().map(|(p, s)| (*p, s.as_vec3())).unzip();
        let (q, t) = scancraft_slam::kabsch::kabsch_align(&from, &to)
            .ok_or("the captured map's markers give no unique fit")?;
        a = Pose {
            q: q.as_dquat().normalize(),
            t: t.as_dvec3(),
        };
        distances = sorted(
            pairs
                .iter()
                .map(|(p, s)| a.apply(p.as_dvec3()).distance(*s)),
        );
    }
    let median = quantile(&distances, 0.5).unwrap_or(f64::INFINITY);
    if median > 0.5 {
        return Err(format!("the captured map does not fit the true stickers: median {median:.2} mm over {} markers", distances.len()));
    }
    Ok(a)
}

// ------------------------------------------------------------------------------------- per frame

/// One line per frame (CSV): how far round, what became of it, how far off it is, and the points
/// it added to the pass. For finding out why a case is bad.
pub fn trace(run: &PassRun) -> String {
    use std::fmt::Write;
    let turns = true_turns(run.truth);
    let first = run.outcomes.iter().enumerate().find_map(|(k, o)| {
        if let Outcome::Tracked(p) = o {
            Some(run.truth[k].then(&p.inverse()))
        } else {
            None
        }
    });
    let a = match run.anchor {
        Anchor::Known(a) => a,
        Anchor::FirstPose => first.unwrap_or(Pose::IDENTITY),
    };
    let stored: HashMap<usize, usize> = run.stored.iter().map(|s| (s.frame, s.points)).collect();
    let times: HashMap<usize, f64> = run.times_ms.iter().copied().collect();
    let mut out = String::from("frame,turn_deg,state,rot_deg,trans_mm,stored_points,ms,inliers,rmse_mm,conflict,loss_reason\n");
    for (k, o) in run.outcomes.iter().enumerate() {
        let (state, error) = match o {
            Outcome::Tracked(p) => ("tracked", Some(pose_error(&a.then(p), &run.truth[k]))),
            Outcome::Lost => ("lost", None),
            Outcome::LeftOut => ("left_out", None),
            Outcome::Idle => ("idle", None),
            Outcome::Skipped => ("skipped", None),
            Outcome::Blanked => ("blanked", None),
            Outcome::Dropped => ("dropped", None),
            Outcome::RolledBack => ("rolled_back", None),
        };
        let error = error.map_or(",".into(), |(deg, mm)| format!("{deg:.4},{mm:.3}"));
        let points = stored.get(&k).map_or(String::new(), |n| n.to_string());
        let _ = writeln!(
            out,
            "{},{:.2},{state},{error},{points},{},{}",
            k + 1,
            turns[k],
            times.get(&k).map_or(String::new(), |t| format!("{t:.1}")),
            run.diagnostics.get(k).filter(|s| !s.is_empty()).map_or(",,,", String::as_str)
        );
    }
    out
}
