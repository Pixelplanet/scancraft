//! Background fusion of keyframes into the display surface.
//!
//! Merging a keyframe (~100k points at 0.5 mm pitch) into the surfel model costs ~100–150 ms,
//! about a whole frame interval of the POP 4; done on the tracking thread it made the app fall
//! behind whenever the scanner moved. Tracking only needs the coarse registration model, so the
//! fine surface is merged here, on its own thread, and shows up a moment later.

use crate::carve::{FreeSpaceView, SeenPixels};
use crate::still::{PartWindow, StillLimit, StillOut};
use crate::surface::{SurfaceModel, View};
use crate::voxel_map::FrameSampler;
use crate::PackedPoint;
use glam::Vec3;
use rayon::prelude::*;
use scancraft_core::{Point3D, PointCloud, Transform};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::mpsc::{channel, Sender};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, OnceLock};

/// One keyframe to merge: points (sensor frame) placed at `pose`, then free-space carving with
/// the keyframe's view.
pub(crate) struct FuseJob {
    pub frame: Option<u64>,
    pub pose: Transform,
    pub points: Vec<(Vec3, Vec3)>,
    /// Surface the frame measured less well ([`SurfaceModel::insert_fill`]), merged after `points`.
    pub fill: Vec<PackedPoint>,
    /// The fill, if it is still being worked out ([`Keyframe`](crate::Keyframe) keeps it as well).
    pub later: Option<Arc<OnceLock<Vec<PackedPoint>>>>,
    pub view: Option<FreeSpaceView>,
    /// Of a part on a turntable, without what stands still around it ([`crate::still`]).
    pub leave_out_still: bool,
    pub carve_margin_mm: f32,
    pub carve_margin_per_mm: f32,
}

/// Merges a job into the model (also used synchronously for rebuilds, so both give the same
/// surface). Returns the number of new surfels.
pub(crate) fn fuse_into(model: &mut SurfaceModel, job: &FuseJob) -> usize {
    let mut bounds = (job.pose.translation, job.pose.translation);
    let fill = believable_fill(model, job);
    model.next_frame(job.leave_out_still, &job.pose, [&job.points, &fill]);
    let new_points = insert_points(model, &job.pose, &job.points, false, &mut bounds) + insert_points(model, &job.pose, &fill, true, &mut bounds);
    finish(model, job, bounds);
    new_points
}

/// A frame's fill as it is stored and merged: thinned to the fusion pitch, each point with whether
/// everything around it was seen (thinned points could not tell).
pub(crate) fn thinned_fill(fill: &PointCloud, voxel_mm: f32, mut seen: Option<SeenPixels>) -> Vec<PackedPoint> {
    let all: Vec<_> = fill.points.iter().map(|p| (Vec3::from(p.position), Vec3::from(p.normal))).filter(|(_, n)| n.length_squared() > 0.5).collect();
    if let Some(seen) = &mut seen {
        all.iter().for_each(|(p, _)| seen.add(*p));
    }
    let thinned = FrameSampler::default().sample(voxel_mm, &all);
    thinned.iter().map(|&(p, n)| PackedPoint::fill(p, n, seen.as_ref().is_some_and(|s| s.all_around(p)))).collect()
}

/// How many of the last fills a new one is held against, and how many of them must look through a
/// point of it for that point to be left out.
const LAST_FILLS: usize = 8;
const LOOKED_THROUGH: usize = 2;

/// The job's fill without the points that hang where the fills before it looked through; from now
/// on it is one of those itself. A fill covers whole dark surfaces, so one frame placed a few
/// millimetres off (just after a loss) would else hang a second table over the real one, which the
/// frame's few measured points hardly show and which measured surface alone never takes away.
fn believable_fill(model: &mut SurfaceModel, job: &FuseJob) -> Vec<(Vec3, Vec3)> {
    let all = job.fill.iter().map(PackedPoint::unpack);
    let Some(view) = job.view.as_ref().filter(|_| !job.fill.is_empty()) else { return all.collect() };
    let fill: Vec<(Vec3, Vec3)> = all.collect();
    let (to_world, margin, per_mm) = (job.pose.to_mat4(), job.carve_margin_mm, job.carve_margin_per_mm);
    let own = FreeSpaceView::with_fill(view, job.points.iter().map(|(p, _)| (*p, false)).chain(job.fill.iter().map(|p| (p.p.into(), p.all_around()))));
    let views = &model.fill_views;
    let believable = |&(p, _): &(Vec3, Vec3)| {
        let world = to_world.transform_point3(p);
        let through = views.iter().filter(|(to_sensor, view)| {
            let q = to_sensor.transform_point3(world);
            view.sees_through(q, margin + per_mm * q.y)
        });
        through.take(LOOKED_THROUGH).count() < LOOKED_THROUGH
    };
    let fill = on_carve_threads(|| fill.par_iter().with_min_len(1024).filter(|p| believable(p)).copied().collect());
    model.fill_views.push_back((job.pose.inverse().to_mat4(), own));
    if model.fill_views.len() > LAST_FILLS {
        model.fill_views.pop_front();
    }
    fill
}

/// Inserts points (sensor frame) at `pose`, growing `bounds` (the world-space box this view
/// saw, sensor to measured surface). Returns the number of new surfels.
fn insert_points(model: &mut SurfaceModel, pose: &Transform, points: &[(Vec3, Vec3)], fill: bool, bounds: &mut (Vec3, Vec3)) -> usize {
    // Pose-led passes require each surfel to have been seen from spread-out viewpoints
    // (`SurfaceFilter::min_view_spread_mm`). The rule is off for dense depth sources: they then
    // pay no per-point work and their model is byte-identical to before.
    let view = (model.filter().min_view_spread_mm > 0.0).then(|| View { position: pose.translation, forward: pose.rotation * Vec3::Y });
    // One matrix for all points: `Transform::transform_point3` builds it again on every call.
    let to_world = pose.to_mat4();
    let placed: Vec<(Vec3, Vec3, f32)> = points
        .iter()
        .map(|&(p, n)| {
            // Squarely seen surface is measured better than surface seen at a grazing angle.
            let view_cos = n.dot(p.normalize_or_zero()).abs();
            let w = to_world.transform_point3(p);
            bounds.0 = bounds.0.min(w);
            bounds.1 = bounds.1.max(w);
            (w, pose.rotation * n, view_cos)
        })
        .collect();
    if fill { model.insert_fill(&placed, view) } else { model.insert_frame(&placed, view) }
}

/// Free-space carving with the job's view inside `bounds`, then a visibility refresh.
fn finish(model: &mut SurfaceModel, job: &FuseJob, bounds: (Vec3, Vec3)) {
    carve(model, job, bounds);
    let _refresh = scancraft_core::prof::span("fusion.refresh");
    model.refresh();
}

fn carve(model: &mut SurfaceModel, job: &FuseJob, (lo, hi): (Vec3, Vec3)) {
    let pose = job.pose;
    if let Some(view) = &job.view {
        let _carve = scancraft_core::prof::span("fusion.carve");
        let to_sensor = pose.inverse().to_mat4();
        let (margin, per_mm) = (job.carve_margin_mm, job.carve_margin_per_mm);
        // Only surfels inside what this view saw can be seen through.
        let pad = Vec3::splat(margin + 10.0);
        // The job's own fill is the last one in the list.
        let with_fill = (!job.fill.is_empty()).then(|| model.fill_views.back().cloned()).flatten();
        let through = |view: &FreeSpaceView, p: Vec3| {
            let q = to_sensor.transform_point3(p);
            view.sees_through(q, margin + per_mm * q.y)
        };
        on_carve_threads(|| {
            model.carve_with_fill(lo - pad, hi + pad, |p| through(view, p), |p| with_fill.as_ref().is_some_and(|(_, view)| through(view, p)))
        });
    }
}

/// Runs `work` with a few Rayon threads of its own, not the shared ones: a shared thread may be
/// waiting for this very merge ([`Fusion::flush`] in a job over all passes), and would then never
/// come to help it. A rebuild started on Rayon threads (opening a project) stays on those.
pub(crate) fn on_carve_threads<R: Send>(work: impl FnOnce() -> R + Send) -> R {
    static THREADS: OnceLock<Option<rayon::ThreadPool>> = OnceLock::new();
    if rayon::current_thread_index().is_some() {
        return work();
    }
    match THREADS.get_or_init(|| threads("carve", 4)) {
        Some(pool) => pool.install(work),
        None => work(),
    }
}

/// Starts working out a frame's fill and does not wait for it. On threads of its own: on the shared
/// ones it could wait for a flush that waits for it, on those above it would hold up the merges.
pub(crate) fn on_a_fill_thread(work: impl FnOnce() + Send + 'static) {
    static THREADS: OnceLock<Option<rayon::ThreadPool>> = OnceLock::new();
    match THREADS.get_or_init(|| threads("fill", 2)) {
        Some(pool) => pool.spawn(work),
        None => work(),
    }
}

fn threads(name: &'static str, most: usize) -> Option<rayon::ThreadPool> {
    let cores = std::thread::available_parallelism().map_or(2, |n| n.get());
    rayon::ThreadPoolBuilder::new().num_threads((cores / 2).clamp(1, most)).thread_name(move |i| format!("scancraft-{name}-{i}")).build().ok()
}

/// Points merged per lock hold, so readers of the model never wait for a whole keyframe.
/// A multiple of the lookup block, so a merge in pieces gives the same model as a rebuild's.
const CHUNK: usize = 4 * crate::surface::LOOKUP_BLOCK;

/// While merging lags behind, what is shown is worked out again only after this many jobs, the more
/// of them the further it lags: a third of the time of a merge goes there, and the model itself does
/// not depend on it.
const JOBS_PER_REFRESH: std::ops::RangeInclusive<usize> = 4..=16;

#[derive(Default)]
struct Outbox {
    points: Vec<Point3D>,
    /// Combined still-things limit(s) since the consumer last polled: applied before appending `points`.
    limit: Option<StillLimit>,
}

pub(crate) struct Fusion {
    model: Arc<Mutex<SurfaceModel>>,
    tx: Option<Sender<FuseJob>>,
    /// Jobs submitted but not merged yet, with a condition variable to wait for zero.
    pending: Arc<(Mutex<usize>, Condvar)>,
    /// Output surfels after the last merged job (readable without the lock).
    visible: Arc<AtomicUsize>,
    /// The same for what stands still beside the part.
    left_out: Arc<AtomicUsize>,
    /// What the pass says about the depth window and about what stands still, as of the last merged job
    /// ([`SurfaceModel::part_window`], [`SurfaceModel::still_out`]); kept for what the worker says while the pass runs.
    said: Arc<Mutex<(Option<PartWindow>, StillOut)>>,
    /// Surface that became visible in merged jobs and any new still-things limit, taken together so
    /// the consumer always sees points produced after the limit. Filled by the thread after each
    /// refresh, so taking it never waits for a merge.
    outbox: Arc<Mutex<Outbox>>,
    frame_counts: Arc<Mutex<Vec<(u64, usize)>>>,
    /// Model revision (withdrawals) after the last merged job, and the one the last
    /// `take_update` consumer has seen.
    revision: Arc<AtomicU64>,
    seen_revision: AtomicU64,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Fusion {
    pub fn new(model: SurfaceModel) -> Self {
        let model = Arc::new(Mutex::new(model));
        let pending = Arc::new((Mutex::new(0usize), Condvar::new()));
        let visible = Arc::new(AtomicUsize::new(0));
        let left_out = Arc::new(AtomicUsize::new(0));
        let said = Arc::new(Mutex::new((None, StillOut::default())));
        let outbox = Arc::new(Mutex::new(Outbox::default()));
        let frame_counts = Arc::new(Mutex::new(Vec::new()));
        let revision = Arc::new(AtomicU64::new(model.lock().unwrap().revision()));
        let (tx, rx) = channel::<FuseJob>();
        let thread = {
            let (model, pending, visible) = (model.clone(), pending.clone(), visible.clone());
            let left_out = left_out.clone();
            let said = said.clone();
            let (outbox, revision) = (outbox.clone(), revision.clone());
            let frame_counts = frame_counts.clone();
            std::thread::Builder::new()
                .name("scancraft-fusion".into())
                .spawn(move || {
                    // Merged since what is shown was last worked out.
                    let mut unshown = 0;
                    while let Ok(mut job) = rx.recv() {
                        let _s = scancraft_core::prof::span("fusion.job");
                        if let Some(fill) = job.later.take() {
                            let _wait = scancraft_core::prof::span("fusion.wait_for_fill");
                            job.fill = fill.wait().clone();
                        }
                        let mut bounds = (job.pose.translation, job.pose.translation);
                        let insert = scancraft_core::prof::span("fusion.insert");
                        let believed = {
                            let mut m = model.lock().unwrap();
                            let believed = believable_fill(&mut m, &job);
                            m.next_frame(job.leave_out_still, &job.pose, [&job.points, &believed]);
                            *said.lock().unwrap() = (m.part_window(), m.still_out());
                            if m.stands_mixed() {
                                outbox.lock().unwrap().limit = None;
                            }
                            believed
                        };
                        for (points, fill) in [(&job.points, false), (&believed, true)] {
                            for chunk in points.chunks(CHUNK) {
                                insert_points(&mut model.lock().unwrap(), &job.pose, chunk, fill, &mut bounds);
                            }
                        }
                        drop(insert);
                        {
                            let _finish = scancraft_core::prof::span("fusion.finish");
                            let mut m = model.lock().unwrap();
                            unshown += 1;
                            let waiting = *pending.0.lock().unwrap() - 1;
                            // Hand out a new still-things limit only after `refresh()` has evaluated
                            // the model with it, so `reported` and `outbox` always agree with the limit.
                            let (new, new_limit) = if waiting > 0 && unshown < waiting.clamp(*JOBS_PER_REFRESH.start(), *JOBS_PER_REFRESH.end()) {
                                carve(&mut m, &job, bounds);
                                (Vec::new(), None)
                            } else {
                                finish(&mut m, &job, bounds);
                                unshown = 0;
                                (m.take_new(), m.take_new_limit())
                            };
                            visible.store(m.len(), Ordering::Relaxed);
                            left_out.store(m.left_out(), Ordering::Relaxed);
                            revision.store(m.revision(), Ordering::Relaxed);
                            if let Some(frame) = job.frame {
                                frame_counts.lock().unwrap().push((frame, new.len()));
                            }
                            if new_limit.is_some() || !new.is_empty() {
                                let mut out = outbox.lock().unwrap();
                                if let Some(lim) = new_limit {
                                    out.points.retain(|p| lim.keeps(p.position.into()));
                                    out.limit = Some(match out.limit.take() {
                                        Some(prev) => prev.and(lim),
                                        None => lim,
                                    });
                                }
                                out.points.extend(new);
                            }
                        }
                        let (count, cv) = &*pending;
                        let mut n = count.lock().unwrap();
                        *n = n.saturating_sub(1);
                        cv.notify_all();
                    }
                })
                .expect("spawn fusion thread")
        };
        let seen_revision = AtomicU64::new(revision.load(Ordering::Relaxed));
        Self { model, tx: Some(tx), pending, visible, left_out, said, outbox, frame_counts, revision, seen_revision, thread: Some(thread) }
    }

    pub fn submit(&self, job: FuseJob) {
        let pending = {
            let mut count = self.pending.0.lock().unwrap();
            *count += 1;
            *count
        };
        if scancraft_core::prof::enabled() && (pending == 10 || pending.is_multiple_of(50)) {
            eprintln!("fusion outstanding {pending} jobs");
        }
        if let Some(tx) = &self.tx {
            if tx.send(job).is_err() {
                *self.pending.0.lock().unwrap() -= 1;
            }
        }
    }

    /// Waits until every submitted job is merged.
    pub fn flush(&self) {
        let (count, cv) = &*self.pending;
        let mut n = count.lock().unwrap();
        while *n > 0 {
            n = cv.wait(n).unwrap();
        }
    }

    /// The model after all submitted jobs.
    pub fn lock(&self) -> MutexGuard<'_, SurfaceModel> {
        self.flush();
        self.model.lock().unwrap()
    }

    /// Surface merged since the previous call (never waits for a merge in progress).
    pub fn take_new(&self) -> Vec<Point3D> {
        std::mem::take(&mut self.outbox.lock().unwrap().points)
    }

    /// Surface merged since the previous call together with any new still-things limit, taken
    /// atomically: apply the limit to existing points first, then append the returned points.
    pub fn take_new_with_limit(&self) -> (Vec<Point3D>, Option<StillLimit>) {
        let mut out = self.outbox.lock().unwrap();
        (std::mem::take(&mut out.points), out.limit.take())
    }

    pub fn take_frame_counts(&self) -> Vec<(u64, usize)> {
        std::mem::take(&mut *self.frame_counts.lock().unwrap())
    }

    /// Whether points already handed out were withdrawn since the last [`mark_seen`](Self::mark_seen).
    pub fn withdrawn_since_seen(&self) -> bool {
        self.revision.load(Ordering::Relaxed) != self.seen_revision.load(Ordering::Relaxed)
    }

    /// After a consumer took a full copy of `model` (or a rebuild made one current): nothing is
    /// pending any more.
    pub fn mark_seen(&self, model: &mut SurfaceModel) {
        model.mark_all_reported();
        // (A limit of frames that are gone, or one that is in the copy already.)
        model.take_new_limit();
        let mut out = self.outbox.lock().unwrap();
        out.points.clear();
        out.limit = None;
        self.revision.store(model.revision(), Ordering::Relaxed);
        self.seen_revision.store(model.revision(), Ordering::Relaxed);
        self.left_out.store(model.left_out(), Ordering::Relaxed);
        // Nothing more than was said: a rebuild must not bring back a hint that `forget_window`
        // dropped. The next merged job says it afresh.
        let mut said = self.said.lock().unwrap();
        *said = (said.0.and(model.part_window()), model.still_out());
    }

    pub fn take_new_limit(&self) -> Option<StillLimit> {
        self.outbox.lock().unwrap().limit.take()
    }

    /// What the pass says about the depth window, as of the last merged job (never waits for a
    /// merge in progress): for the worker's hint while the pass runs.
    pub fn part_window(&self) -> Option<PartWindow> {
        self.said.lock().unwrap().0
    }

    /// Whether what stands still is left out from the scanner's place in the last merged job (never waits either).
    pub fn still_out(&self) -> StillOut {
        self.said.lock().unwrap().1
    }

    /// A new session starts: the scanner may have been moved since, so nothing is said about its distance before a
    /// frame of its own is merged. (Call when no job is pending.)
    pub fn forget_window(&self) {
        self.said.lock().unwrap().0 = None;
    }

    pub fn left_out(&self) -> usize {
        self.left_out.load(Ordering::Relaxed)
    }

    pub fn visible(&self) -> usize {
        self.visible.load(Ordering::Relaxed)
    }

    pub fn set_visible(&self, n: usize) {
        self.visible.store(n, Ordering::Relaxed);
    }
}

impl Drop for Fusion {
    fn drop(&mut self) {
        self.tx = None; // ends the thread's loop
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface::SurfaceFilter;
    use scancraft_core::PinholeIntrinsics;
    use std::time::Duration;

    #[test]
    fn a_merge_ends_while_every_shared_rayon_thread_waits_for_it() {
        let (tx, rx) = channel();
        // On a thread of its own: a merge that needed the shared threads would never end.
        std::thread::spawn(move || {
            let fusion = Fusion::new(SurfaceModel::new(0.5, SurfaceFilter::default()));
            let k = PinholeIntrinsics { fx: 100.0, fy: 100.0, cx: 40.0, cy: 32.0 };
            let points: Vec<_> = (0..20_000).map(|i| (Vec3::new((i % 200) as f32 * 0.6 - 60.0, 300.0, (i / 200) as f32 * 0.6 - 30.0), -Vec3::Y)).collect();
            let held = fusion.model.lock().unwrap();
            fusion.submit(FuseJob {
                frame: None,
                pose: Transform::default(),
                points,
                fill: Vec::new(),
                later: None,
                view: FreeSpaceView::from_u16(80, 64, k, 0.1, vec![4000; 80 * 64]),
                carve_margin_mm: 1.0,
                carve_margin_per_mm: 0.0,
                leave_out_still: false,
            });
            let waiting = AtomicUsize::new(0);
            std::thread::scope(|scope| {
                scope.spawn(|| {
                    rayon::broadcast(|_| {
                        waiting.fetch_add(1, Ordering::SeqCst);
                        fusion.flush();
                    })
                });
                while waiting.load(Ordering::SeqCst) < rayon::current_num_threads() {
                    std::thread::sleep(Duration::from_millis(1));
                }
                drop(held);
            });
            let _ = tx.send(fusion.lock().stored());
        });
        assert!(rx.recv_timeout(Duration::from_secs(60)).expect("the merge never ended") > 0);
    }

    #[test]
    fn a_fusion_that_lags_behind_shows_the_same_surface_in_the_end() {
        let k = PinholeIntrinsics { fx: 100.0, fy: 100.0, cx: 40.0, cy: 32.0 };
        let filter = SurfaceFilter::default().one_layer();
        let jobs = || (0..11).map(|j| {
            let at = |i: i32, y: f32| (Vec3::new((i % 200) as f32 * 0.4 - 40.0, y, (i / 200) as f32 * 0.4 - 20.0), -Vec3::Y);
            FuseJob {
                frame: Some(j),
                pose: Transform { translation: Vec3::new(j as f32 * 3.0, 0.0, 0.0), ..Default::default() },
                // Frame 5 sees a sheet in front that every later one sees through.
                points: (0..20_000).map(|i| at(i, if j == 5 && i < 4000 { 290.0 } else { 300.0 })).collect(),
                fill: Vec::new(),
                later: None,
                view: FreeSpaceView::from_u16(80, 64, k, 0.1, vec![3000; 80 * 64]),
                carve_margin_mm: 1.0,
                carve_margin_per_mm: 0.0,
                leave_out_still: false,
            }
        });
        // (And a dark table far below, which only fills see, one of them placed too near.)
        let jobs = || jobs().chain(dark_table(&[0.0, 0.0, 0.0, -10.0, 0.0], 0.5, |_, _| false).into_iter().zip(11..).map(|(mut job, j)| {
            job.pose.translation += Vec3::new(0.0, 500.0, 0.0);
            FuseJob { frame: Some(j), ..job }
        }));
        let mut alone = SurfaceModel::new(0.5, filter.clone());
        jobs().for_each(|job| { fuse_into(&mut alone, &job); });
        let fusion = Fusion::new(SurfaceModel::new(0.5, filter));
        // All of them wait at once.
        let held = fusion.model.lock().unwrap();
        jobs().for_each(|job| fusion.submit(job));
        drop(held);
        let bits = |m: &SurfaceModel| m.points().iter().map(|p| p.position.map(f32::to_bits)).collect::<Vec<_>>();
        assert!(alone.len() > 5_000 && bits(&fusion.lock()) == bits(&alone));
        assert_eq!(fusion.visible(), alone.len());
        let counts = fusion.take_frame_counts();
        assert_eq!(counts.iter().map(|c| c.0).collect::<Vec<_>>(), (0..16).collect::<Vec<_>>(), "every merge is reported");
        let new = fusion.take_new();
        assert_eq!(counts.iter().map(|c| c.1).sum::<usize>(), new.len());
        let behind = new.iter().filter(|p| p.position[1] > 295.0).count();
        assert!(behind >= alone.len(), "{behind} handed out, {} there", alone.len());
    }

    /// A black table 300 mm away of which nothing is measured well: only fills see it, from a
    /// scanner that slides along it. Each frame is placed this much too far (too near) by mistake.
    /// Pixels for which `empty` holds (counted from the middle) see nothing.
    fn dark_table(wrong_mm: &[f32], pitch: f32, empty: impl Fn(i32, i32) -> bool) -> Vec<FuseJob> {
        // Half the pixels of the POP 4 in each direction.
        let (w, h, k) = (240, 192, PinholeIntrinsics { fx: 742.0, fy: 742.0, cx: 119.5, cy: 95.5 });
        let nothing = scancraft_core::DepthMap::new(w, h, 0.1, vec![0; (w * h) as usize]).with_intrinsics(k);
        let table = |z: f32| {
            let mut cloud = PointCloud::new();
            for (u, v) in (0..h as i32).flat_map(|v| (0..w as i32).map(move |u| (u, v))).filter(|&(u, v)| !empty(u - w as i32 / 2, v - h as i32 / 2)) {
                cloud.push(Point3D::new([(u as f32 - k.cx) / k.fx * z, z, (k.cy - v as f32) / k.fy * z]).with_normal([0.0, -1.0, 0.0]));
            }
            cloud
        };
        let view = FreeSpaceView::from_depth(&nothing, 4);
        wrong_mm.iter().enumerate().map(|(j, &wrong)| FuseJob {
            frame: None,
            pose: Transform { translation: Vec3::new(j as f32 * 2.0, wrong, 0.0), ..Default::default() },
            points: Vec::new(),
            fill: thinned_fill(&table(300.0), pitch, view.as_ref().map(|v| SeenPixels::of(v, 4, &[]))),
            later: None,
            view: view.clone(),
            carve_margin_mm: 3.0,
            carve_margin_per_mm: 0.005,
            leave_out_still: false,
        }).collect()
    }

    /// How much surface (points) lies within 2 mm of each distance, in the part every frame sees.
    fn at_distances<const N: usize>(jobs: &[FuseJob], pitch: f32, y: [f32; N]) -> [usize; N] {
        with_rules(SurfaceFilter::default().one_layer(), jobs, pitch, y)
    }

    fn with_rules<const N: usize>(rules: SurfaceFilter, jobs: &[FuseJob], pitch: f32, y: [f32; N]) -> [usize; N] {
        let mut model = SurfaceModel::new(pitch, rules);
        jobs.iter().for_each(|job| { fuse_into(&mut model, job); });
        let shown = model.points();
        y.map(|y| shown.iter().filter(|p| (p.position[1] - y).abs() < 2.0 && (-15.0..25.0).contains(&p.position[0]) && p.position[2].abs() < 25.0).count())
    }

    #[test]
    fn a_fill_placed_too_near_does_not_hang_a_second_table_over_the_first() {
        let all = |_, _| false;
        // (High detail, standard and the fast preview.)
        for pitch in [0.3, 0.5, 1.0] {
            let [table] = at_distances(&dark_table(&[0.0; 6], pitch, all), pitch, [300.0]);
            assert!(table as f32 > 500.0 / (pitch * pitch), "{pitch} mm: the fills show the table: {table}");
            // The last frame of a pass: nothing after it could take it away.
            let [now, sheet] = at_distances(&dark_table(&[0.0, 0.0, 0.0, 0.0, 0.0, -10.0], pitch, all), pitch, [300.0, 290.0]);
            assert!(sheet == 0 && now > table * 9 / 10, "{pitch} mm, the last one too near: {sheet} points float over {now}");
            // The first one: only what follows can tell.
            let [now, sheet] = at_distances(&dark_table(&[-10.0, 0.0, 0.0, 0.0, 0.0, 0.0], pitch, all), pitch, [300.0, 290.0]);
            assert!(sheet == 0 && now > table * 9 / 10, "{pitch} mm, the first one too near: {sheet} points float over {now}");
            // One placed too far looks through all the others: alone it takes nothing away and keeps nothing out.
            for wrong in [[0.0, 0.0, 10.0, 0.0, 0.0, 0.0], [10.0, 0.0, 0.0, 0.0, 0.0, 0.0]] {
                let [now] = at_distances(&dark_table(&wrong, pitch, all), pitch, [300.0]);
                assert!(now > table * 8 / 10, "{pitch} mm, one too far {wrong:?}: {now} of {table} left");
            }
        }
    }

    #[test]
    fn a_fill_placed_too_near_does_not_hang_over_what_was_measured_either() {
        // The table is measured well but for a dark strip at the side. In the last frame all of it is dark.
        let mut jobs = dark_table(&[0.0, 0.0, 0.0, 0.0, 0.0, -10.0], 0.5, |_, _| false);
        let (w, k) = (60, jobs[0].view.as_ref().unwrap().intrinsics());
        for job in &mut jobs[..5] {
            let strip = |p: &PackedPoint| p.p[0] < -30.0;
            job.points = job.fill.iter().filter(|p| !strip(p)).map(PackedPoint::unpack).map(|(p, n)| (p, n.normalize())).collect();
            job.fill.retain(strip);
            let measured = |c: usize| (c % w) as f32 > k.cx - 30.0 * k.fx / 300.0 + 1.5;
            job.view = FreeSpaceView::from_u16(w, 48, k, 0.1, (0..w * 48).map(|c| if measured(c) { 3000 } else { 0 }).collect());
        }
        let [table, sheet] = at_distances(&jobs, 0.5, [300.0, 290.0]);
        assert!(sheet == 0 && table > 2000, "{sheet} points float over {table}");
    }

    #[test]
    fn fills_can_be_taken_away_with_any_weight() {
        let rules = SurfaceFilter { fill_weight: 1.0, ..SurfaceFilter::default().one_layer() };
        let [table, sheet] = with_rules(rules, &dark_table(&[-10.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0.5, |_, _| false), 0.5, [300.0, 290.0]);
        assert!(sheet == 0 && table > 2000, "{sheet} points float over {table}");
    }

    #[test]
    fn a_view_with_fill_says_nothing_at_its_border_or_beside_an_empty_cell() {
        let job = &dark_table(&[0.0], 0.5, |_, _| false)[0];
        let (view, k) = (job.view.as_ref().unwrap(), job.view.as_ref().unwrap().intrinsics());
        let at = |c: usize, z: f32| Vec3::new(((c % 60) as f32 - k.cx) / k.fx * z, z, (k.cy - (c / 60) as f32) / k.fy * z);
        // Every cell has a point that claims everything around it was seen, but for one cell without any.
        let gap = 20 * 60 + 30;
        let own = FreeSpaceView::with_fill(view, (0..60 * 48).filter(|&c| c != gap).map(|c| (at(c, 300.0), true)));
        for c in 0..60 * 48 {
            let (x, y): (usize, usize) = (c % 60, c / 60);
            let known = (1..59).contains(&x) && (1..47).contains(&y) && (x.abs_diff(30) > 1 || y.abs_diff(20) > 1);
            assert_eq!(own.sees_through(at(c, 280.0), 4.4), known, "cell {x}, {y}");
        }
    }

    #[test]
    fn measured_and_filled_pixels_together_show_that_everything_was_seen() {
        let (w, k) = (240, PinholeIntrinsics { fx: 742.0, fy: 742.0, cx: 119.5, cy: 95.5 });
        let view = FreeSpaceView::from_depth(&scancraft_core::DepthMap::new(w, 192, 0.1, vec![0; 240 * 192]).with_intrinsics(k), 4).unwrap();
        // Every third pixel is measured, the others are filled.
        let at = |i: u32| Vec3::new(((i % w) as f32 - k.cx) / k.fx * 300.0, 300.0, (k.cy - (i / w) as f32) / k.fy * 300.0);
        let measured: Vec<_> = (0..w * 192).filter(|i| i % 3 == 0).map(|i| (at(i), -Vec3::Y)).collect();
        let mut fill = PointCloud::new();
        (0..w * 192).filter(|i| i % 3 != 0).for_each(|i| fill.push(Point3D::new(at(i).into()).with_normal([0.0, -1.0, 0.0])));
        let marked = |measured: &[(Vec3, Vec3)]| {
            let points = thinned_fill(&fill, 0.5, Some(SeenPixels::of(&view, 4, measured)));
            points.iter().filter(|p| p.all_around()).count() as f32 / points.len() as f32
        };
        assert!(marked(&measured) > 0.85 && marked(&[]) == 0.0, "{} {}", marked(&measured), marked(&[]));
    }

    #[test]
    fn the_mark_of_a_fill_does_not_depend_on_the_length_of_its_normal() {
        for length in [0.75, 1.0, 1.25, 1.6] {
            for all_around in [false, true] {
                let p = PackedPoint::fill(Vec3::Y * 300.0, Vec3::new(0.36, -0.8, 0.48) * length, all_around);
                assert!(p.is_fill() && p.all_around() == all_around, "{length} {all_around}");
            }
        }
    }

    #[test]
    fn a_fill_never_takes_away_what_was_measured() {
        let mut jobs = dark_table(&[0.0; 9], 0.3, |_, _| false);
        // Something small over the table, measured well once; a fill saw it as well, more often.
        let part = |i: i32| (Vec3::new((i % 50) as f32 * 0.3, 280.0, (i / 50) as f32 * 0.3), -Vec3::Y);
        jobs[0].points = (0..2500).map(part).collect();
        for (j, job) in jobs.iter_mut().enumerate().take(4) {
            job.fill = (0..2500).map(part).map(|(p, n)| PackedPoint::fill(p - Vec3::X * (j as f32 * 2.0), n, true)).collect();
        }
        let [alone, _] = at_distances(&jobs[..4], 0.3, [280.0, 300.0]);
        let [later, table] = at_distances(&jobs, 0.3, [280.0, 300.0]);
        assert!(alone > 1000 && later == alone, "{later} of {alone} measured points left");
        assert!(table > 5000);
    }

    #[test]
    fn one_frame_counts_once_against_a_fill() {
        // Two frames see the table, the third, placed too far, both measures and fills it.
        let mut jobs = dark_table(&[0.0, 0.0, 10.0], 0.3, |_, _| false);
        jobs[2].view = FreeSpaceView::from_u16(60, 48, jobs[2].view.as_ref().unwrap().intrinsics(), 0.1, vec![3000; 60 * 48]);
        let ([before], [after]) = (at_distances(&jobs[..2], 0.3, [300.0]), at_distances(&jobs, 0.3, [300.0]));
        assert!(before > 5000 && after > before * 9 / 10, "{after} of {before}");
    }

    #[test]
    fn a_fill_does_not_look_past_a_thin_thing_it_did_not_see() {
        // A dark fin two pixels wide stands on the table: from above only the gap it leaves shows.
        for (gap, through) in [(0, true), (2, false)] {
            for pitch in [0.3, 0.5, 1.0] {
                let job = &dark_table(&[0.0], pitch, |u, _| (0..gap).contains(&(u + 1)))[0];
                let view = FreeSpaceView::with_fill(job.view.as_ref().unwrap(), job.fill.iter().map(|p| (p.p.into(), p.all_around())));
                // (In the gap, in the cells beside it, and well away from it.)
                for (x, through) in [(0.0, through), (-2.4, through), (2.4, through), (12.0, true)] {
                    let seen = (-20..20).filter(|&z| view.sees_through(Vec3::new(x, 275.0, z as f32), 4.4)).count();
                    assert!(if through { seen > 30 } else { seen == 0 }, "{gap} pixels wide, {pitch} mm, {x} mm beside: {seen} of 40");
                }
            }
        }
    }

    /// The background fusion must keep up with ~12-15 keyframes per second. The yardstick runs on
    /// the same machine under the same load: looking up the 27 voxels around every point of the
    /// keyframe in a standard hash map, which used to be only the first step of a merge.
    #[test]
    #[ignore = "timing, run in release"]
    fn merging_a_keyframe_costs_less_than_plain_neighbour_lookups() {
        let k = PinholeIntrinsics { fx: 100.0, fy: 100.0, cx: 80.0, cy: 64.0 };
        let wall = |x: f32, z: f32| 300.0 + 6.0 * (x * 0.08).sin() + 4.0 * (z * 0.11).cos();
        let mut model = SurfaceModel::new(0.5, SurfaceFilter::default());
        let mut plain: std::collections::HashMap<[i32; 3], u32> = Default::default();
        let (mut merge_ms, mut lookup_ms) = (Vec::new(), Vec::new());
        for frame in 0..240 {
            let shift = Vec3::new((frame % 20) as f32 * 30.0, 0.0, (frame / 20) as f32 * 40.0);
            let noise = |i: i32| ((i * 7919 + frame * 104_729) % 1000) as f32 * 2e-4;
            let points: Vec<_> = (0..28_000).map(|i| {
                let (x, z) = ((i % 200) as f32 * 0.5 - 50.0 + noise(i), (i / 200) as f32 * 0.5 - 35.0 + noise(i + 1));
                (Vec3::new(x, wall(x + shift.x, z + shift.z) + noise(i + 2), z), -Vec3::Y)
            }).collect();
            let keys: Vec<[i32; 3]> = points.iter().map(|&(p, _)| ((p + shift) / 0.5).floor().to_array().map(|v| v as i32)).collect();
            let job = FuseJob {
                frame: None,
                pose: Transform { translation: shift, ..Default::default() },
                points,
                fill: Vec::new(),
                later: None,
                view: FreeSpaceView::from_u16(160, 128, k, 0.1, vec![3000; 160 * 128]),
                carve_margin_mm: 1.0,
                carve_margin_per_mm: 0.003,
                leave_out_still: false,
            };
            let start = std::time::Instant::now();
            fuse_into(&mut model, &job);
            merge_ms.push(start.elapsed().as_secs_f64() * 1000.0);
            let start = std::time::Instant::now();
            let mut found = 0;
            for &[x, y, z] in &keys {
                for n in 0..27 {
                    found += plain.contains_key(&[x + n / 9 - 1, y + n / 3 % 3 - 1, z + n % 3 - 1]) as usize;
                }
            }
            std::hint::black_box(found);
            lookup_ms.push(start.elapsed().as_secs_f64() * 1000.0);
            for (i, key) in keys.into_iter().enumerate() {
                plain.insert(key, i as u32);
            }
        }
        let median = |mut v: Vec<f64>| { v.sort_by(f64::total_cmp); v[v.len() / 2] };
        let (merge, lookup) = (median(merge_ms.split_off(160)), median(lookup_ms.split_off(160)));
        println!("merge {merge:.1} ms, plain lookups {lookup:.1} ms, {} surfels", model.stored());
        assert!(merge < lookup, "a merge takes {merge:.1} ms, plain lookups {lookup:.1} ms");
    }
}
