//! Pose graph: the poses of all kept frames solved together from links between pairs of frames.
//!
//! A link says where one frame stands seen from another, only in the directions their shared
//! surface holds ([`Link::info`] is zero in the others). A link that does not fit the others loses
//! its weight. No motion model, no axis, no smoothness.

use crate::math::{cholesky_solve, congruent, dot, mul, Pose, M6, V6};
use glam::{DMat3, DVec3};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};

/// `b <- a`, with its information about [`Pose::small`] about `pivot` in `b`'s frame.
#[derive(Clone, Debug)]
pub struct Link {
    pub a: usize,
    pub b: usize,
    pub rel: Pose,
    pub pivot: DVec3,
    pub lever: f64,
    pub info: M6,
    /// [`crate::pair::Pair::loose_info`]: only to tell whether a frame is free, not to move it.
    pub loose_info: M6,
    /// Share of the normal energy in the least-held direction, 0..=1.
    pub weakest_share: f64,
    /// The stored relative pose in weak directions: no measurement of its own, so it never counts
    /// as a link that holds frames together. Loses its weight at `FIRM_CUT`: across a jump of the
    /// tracker the stored step is wrong.
    pub firm: bool,
}

impl Link {
    /// What is left between the poses of both frames and the link (radians, mm).
    pub fn residual(&self, poses: &[Pose]) -> V6 {
        poses[self.b]
            .inverse()
            .then(&poses[self.a])
            .then(&self.rel.inverse())
            .small_of(self.pivot)
    }

    /// Squared error in units of its predicted size, over all held directions.
    pub fn chi2(&self, poses: &[Pose]) -> f64 {
        let x = self.residual(poses);
        dot(&x, &mul(&self.info, &x))
    }
}

/// The stored pose of a frame as weak evidence. Where links hardly hold a direction, many small
/// errors add up over a long chain and would shift half the pass by more than the tracker was off:
/// there the stored pose decides. Where links hold, it has no say, and beyond `cut` times `mm` it
/// loses its weight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hold {
    pub mm: f64,
    pub cut: f64,
    /// RMS distance of a frame's surface from its middle, for the size of turns, mm.
    pub lever: f64,
}

/// Predicted errors at which a stored step loses most of its weight.
const FIRM_CUT: f64 = 4.0;

/// Geman-McClure: 1 for a good link, towards 0 beyond `cut` predicted errors.
fn weight(chi2: f64, cut: f64) -> f64 {
    let c = cut * cut;
    (c / (c + chi2)).powi(2)
}

pub struct Solved {
    pub poses: Vec<Pose>,
    /// Weight of each link, 0..=1.
    pub weights: Vec<f64>,
    pub rounds: usize,
}

/// Above this many free frames, use the block-sparse SSOR-PCG solver (with dense fallback).
const SPARSE_FROM_FRAMES: usize = 80;

fn transpose6(m: &M6) -> M6 {
    std::array::from_fn(|r| std::array::from_fn(|c| m[c][r]))
}

fn mat6_vec(m: &M6, v: &V6) -> V6 {
    std::array::from_fn(|r| {
        m[r][0] * v[0]
            + m[r][1] * v[1]
            + m[r][2] * v[2]
            + m[r][3] * v[3]
            + m[r][4] * v[4]
            + m[r][5] * v[5]
    })
}

/// Exact inverse of a symmetric positive definite 6×6 matrix via Cholesky factorization.
fn inv6(m: &M6) -> Option<M6> {
    let mut l = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..=i {
            let mut s = m[i][j];
            for k in 0..j {
                s -= l[i][k] * l[j][k];
            }
            if i == j {
                if !(s > 0.0 && s.is_finite()) {
                    return None;
                }
                l[i][j] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    let mut inv = [[0.0f64; 6]; 6];
    for col in 0..6 {
        let mut y = [0.0f64; 6];
        for i in 0..6 {
            let mut s = if i == col { 1.0 } else { 0.0 };
            for k in 0..i {
                s -= l[i][k] * y[k];
            }
            y[i] = s / l[i][i];
        }
        let mut x = [0.0f64; 6];
        for i in (0..6).rev() {
            let mut s = y[i];
            for k in i + 1..6 {
                s -= l[k][i] * x[k];
            }
            x[i] = s / l[i][i];
        }
        for i in 0..6 {
            inv[i][col] = x[i];
        }
    }
    Some(inv)
}

fn vec_dot(a: &[V6], b: &[V6]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| {
            x[0] * y[0]
                + x[1] * y[1]
                + x[2] * y[2]
                + x[3] * y[3]
                + x[4] * y[4]
                + x[5] * y[5]
        })
        .sum()
}

fn vec_norm(a: &[V6]) -> f64 {
    vec_dot(a, a).sqrt()
}

/// Solves the 6×6 block-sparse SPD normal equations with symmetric Gauss-Seidel (ω = 1.0)
/// preconditioned conjugate gradients. Returns `None` if it fails to converge or hits non-SPD.
fn ssor_pcg_solve(
    diag: &[M6],
    off: &BTreeMap<(usize, usize), M6>,
    rhs: &[V6],
) -> Option<Vec<V6>> {
    let m = diag.len();
    let mut inv_diag = Vec::with_capacity(m);
    for d in diag {
        inv_diag.push(inv6(d)?);
    }
    let mut lower: Vec<Vec<(usize, M6)>> = vec![Vec::new(); m];
    let mut upper: Vec<Vec<(usize, M6)>> = vec![Vec::new(); m];
    for (&(hi, lo), &mat) in off {
        lower[hi].push((lo, mat));
        upper[lo].push((hi, transpose6(&mat)));
    }
    let matvec = |x: &[V6], out: &mut [V6]| {
        for i in 0..m {
            let mut sum = mat6_vec(&diag[i], &x[i]);
            for &(j, ref a) in &lower[i] {
                let ax = mat6_vec(a, &x[j]);
                for k in 0..6 {
                    sum[k] += ax[k];
                }
            }
            for &(j, ref a) in &upper[i] {
                let ax = mat6_vec(a, &x[j]);
                for k in 0..6 {
                    sum[k] += ax[k];
                }
            }
            out[i] = sum;
        }
    };
    let apply_ssor = |r: &[V6], z: &mut [V6]| {
        // Forward sweep: y = (D + L)^{-1} r.
        for i in 0..m {
            let mut t = r[i];
            for &(j, ref a) in &lower[i] {
                let az = mat6_vec(a, &z[j]);
                for k in 0..6 {
                    t[k] -= az[k];
                }
            }
            z[i] = mat6_vec(&inv_diag[i], &t);
        }
        // Backward sweep: z = y - D^{-1} U z.
        for i in (0..m).rev() {
            let mut t = [0.0f64; 6];
            for &(j, ref a) in &upper[i] {
                let az = mat6_vec(a, &z[j]);
                for k in 0..6 {
                    t[k] += az[k];
                }
            }
            let dt = mat6_vec(&inv_diag[i], &t);
            for k in 0..6 {
                z[i][k] -= dt[k];
            }
        }
    };

    let norm_b = vec_norm(rhs);
    if !norm_b.is_finite() {
        return None;
    }
    if norm_b == 0.0 {
        return Some(vec![[0.0; 6]; m]);
    }
    let tol = 1e-9 * norm_b;
    let mut x = vec![[0.0f64; 6]; m];
    let mut r = rhs.to_vec();
    let mut z = vec![[0.0f64; 6]; m];
    let mut ap = vec![[0.0f64; 6]; m];
    apply_ssor(&r, &mut z);
    let mut p = z.clone();
    let mut rz = vec_dot(&r, &z);
    if !(rz >= 0.0 && rz.is_finite()) {
        return None;
    }
    let max_iter = (m * 2).clamp(400, 1500);
    for _ in 0..max_iter {
        matvec(&p, &mut ap);
        let p_ap = vec_dot(&p, &ap);
        if !(p_ap > 0.0 && p_ap.is_finite()) {
            break;
        }
        let alpha = rz / p_ap;
        for i in 0..m {
            for k in 0..6 {
                x[i][k] += alpha * p[i][k];
                r[i][k] -= alpha * ap[i][k];
            }
        }
        let r_norm = vec_norm(&r);
        if !r_norm.is_finite() {
            return None;
        }
        if r_norm <= tol {
            break;
        }
        apply_ssor(&r, &mut z);
        let rz_new = vec_dot(&r, &z);
        if !(rz_new > 0.0 && rz_new.is_finite()) {
            break;
        }
        let beta = rz_new / rz;
        for i in 0..m {
            for k in 0..6 {
                p[i][k] = z[i][k] + beta * p[i][k];
            }
        }
        rz = rz_new;
    }
    // Check true residual in case of round-off drift or early stop.
    matvec(&x, &mut ap);
    for i in 0..m {
        for k in 0..6 {
            r[i][k] = rhs[i][k] - ap[i][k];
        }
    }
    let final_r = vec_norm(&r);
    let finite = final_r.is_finite() && x.iter().flatten().all(|v| v.is_finite());
    (finite && final_r <= 1e-5 * norm_b).then_some(x)
}

/// Converts assembled block-sparse normal equations into a dense lower-triangular matrix + rhs.
fn dense_fallback(diag: &[M6], off: &BTreeMap<(usize, usize), M6>, rhs: &[V6]) -> Option<Vec<f64>> {
    let m = diag.len();
    let n = m * 6;
    let mut h = vec![0.0f64; n * n];
    let mut g = vec![0.0f64; n];
    for i in 0..m {
        let p = i * 6;
        for r in 0..6 {
            g[p + r] = rhs[i][r];
            for c in 0..=r {
                h[(p + r) * n + p + c] = diag[i][r][c];
            }
        }
    }
    for (&(hi, lo), &mat) in off {
        let (ph, pl) = (hi * 6, lo * 6);
        for r in 0..6 {
            for c in 0..6 {
                h[(ph + r) * n + pl + c] = mat[r][c];
            }
        }
    }
    cholesky_solve(&mut h, &mut g, n).then_some(g)
}

fn assemble_sparse(
    poses: &[Pose],
    free: &[bool],
    place: &[usize],
    used: &[&Link],
    held: Option<(&[Pose], &[DVec3], Hold)>,
    middle: DVec3,
    cut: f64,
    m: usize,
) -> (Vec<M6>, BTreeMap<(usize, usize), M6>, Vec<V6>) {
    let mut diag = vec![[[0.0f64; 6]; 6]; m];
    let mut rhs = vec![[0.0f64; 6]; m];
    let mut off: BTreeMap<(usize, usize), M6> = BTreeMap::new();
    for l in used {
        let x = l.residual(poses);
        let info_x = mul(&l.info, &x);
        let w = weight(dot(&x, &info_x), if l.firm { FIRM_CUT } else { cut });
        let back = DMat3::from_quat(poses[l.b].q.conjugate());
        let r = poses[l.b].apply(l.pivot) - middle;
        let cross = DMat3::from_cols(DVec3::X.cross(r), DVec3::Y.cross(r), DVec3::Z.cross(r));
        let lower = back * cross;
        let j: M6 = std::array::from_fn(|row| {
            std::array::from_fn(|col| match (row < 3, col < 3) {
                (true, true) | (false, false) => back.col(col % 3)[row % 3],
                (false, true) => lower.col(col)[row - 3],
                (true, false) => 0.0,
            })
        });
        let block = congruent(&j, &l.info, &j);
        let push: V6 =
            std::array::from_fn(|c| (0..6).map(|r| j[r][c] * info_x[r]).sum::<f64>() * w);
        for (from, sign) in [(l.a, 1.0), (l.b, -1.0)] {
            if !free[from] {
                continue;
            }
            let p = place[from] / 6;
            for r in 0..6 {
                rhs[p][r] -= sign * push[r];
                for c in 0..=r {
                    let v = w * block[r][c];
                    diag[p][r][c] += v;
                    if c != r {
                        diag[p][c][r] += v;
                    }
                }
            }
        }
        if free[l.a] && free[l.b] {
            let (ia, ib) = (place[l.a] / 6, place[l.b] / 6);
            let (hi, lo) = (ia.max(ib), ia.min(ib));
            let entry = off.entry((hi, lo)).or_insert([[0.0; 6]; 6]);
            for r in 0..6 {
                for c in 0..6 {
                    entry[r][c] -= w * block[r][c];
                }
            }
        }
    }
    if let Some((stored, middles, hold)) = held {
        for i in (0..poses.len()).filter(|&i| free[i]) {
            let at = stored[i].apply(middles[i]);
            let x = poses[i].then(&stored[i].inverse()).small_of(at);
            let size = |r: usize| {
                if r < 3 {
                    (hold.lever / hold.mm).powi(2)
                } else {
                    hold.mm.powi(-2)
                }
            };
            let chi2: f64 = (0..6).map(|r| size(r) * x[r] * x[r]).sum();
            let w = weight(chi2, hold.cut);
            let r = at - middle;
            let cross = DMat3::from_cols(DVec3::X.cross(r), DVec3::Y.cross(r), DVec3::Z.cross(r));
            let j = |row: usize, col: usize| match (row < 3, col < 3) {
                (true, true) | (false, false) => f64::from(row % 3 == col % 3),
                (false, true) => cross.col(col)[row - 3],
                (true, false) => 0.0,
            };
            let p = place[i] / 6;
            for a in 0..6 {
                rhs[p][a] -= w * (0..6).map(|r| j(r, a) * size(r) * x[r]).sum::<f64>();
                for b in 0..=a {
                    let v = w * (0..6).map(|r| j(r, a) * size(r) * j(r, b)).sum::<f64>();
                    diag[p][a][b] += v;
                    if b != a {
                        diag[p][b][a] += v;
                    }
                }
            }
        }
    }
    // A trace of damping keeps a hardly held frame from jumping; it does not move the
    // solution, because it acts on the step only.
    for d in &mut diag {
        for k in 0..6 {
            d[k][k] += if k < 3 { 1.0 } else { 1e-4 };
        }
    }
    (diag, off, rhs)
}

/// Solves the frames with `free[i]`; the others stay. `held`: the stored poses with the middle of
/// each frame's surface (its own frame) and how much they count. `None` when cancelled or when
/// nothing holds a free frame.
pub fn solve(
    start: &[Pose],
    free: &[bool],
    links: &[Link],
    held: Option<(&[Pose], &[DVec3], Hold)>,
    cuts: &[f64],
    cancel: &AtomicBool,
) -> Option<Solved> {
    let mut poses = start.to_vec();
    let mut place = vec![usize::MAX; poses.len()];
    let mut n = 0;
    for i in 0..poses.len() {
        if free[i] {
            place[i] = n;
            n += 6;
        }
    }
    let free_count = n / 6;
    let used: Vec<&Link> = links.iter().filter(|l| free[l.a] || free[l.b]).collect();
    // The middle of everything the links see, to keep turns and shifts apart.
    let middle = used
        .iter()
        .map(|l| poses[l.b].apply(l.pivot))
        .sum::<DVec3>()
        / used.len().max(1) as f64;
    let mut rounds = 0;
    for (at, &cut) in cuts.iter().enumerate() {
        let last = at + 1 == cuts.len();
        for _ in 0..if last { 12 } else { 3 } {
            if n == 0 {
                break;
            }
            if cancel.load(Ordering::Relaxed) {
                return None;
            }
            rounds += 1;
            let g: Vec<f64> = if free_count > SPARSE_FROM_FRAMES {
                let (diag, off, rhs) =
                    assemble_sparse(&poses, free, &place, &used, held, middle, cut, free_count);
                if let Some(sol) = ssor_pcg_solve(&diag, &off, &rhs) {
                    sol.into_iter().flatten().collect()
                } else {
                    dense_fallback(&diag, &off, &rhs)?
                }
            } else {
                let mut h = vec![0.0f64; n * n];
                let mut g = vec![0.0f64; n];
                for l in &used {
                    let x = l.residual(&poses);
                    let info_x = mul(&l.info, &x);
                    let w = weight(dot(&x, &info_x), if l.firm { FIRM_CUT } else { cut });
                    // A turn about `middle` and a shift, both in the world, as the link sees them.
                    let back = DMat3::from_quat(poses[l.b].q.conjugate());
                    let r = poses[l.b].apply(l.pivot) - middle;
                    let cross =
                        DMat3::from_cols(DVec3::X.cross(r), DVec3::Y.cross(r), DVec3::Z.cross(r));
                    let lower = back * cross;
                    let j: M6 = std::array::from_fn(|row| {
                        std::array::from_fn(|col| match (row < 3, col < 3) {
                            (true, true) | (false, false) => back.col(col % 3)[row % 3],
                            (false, true) => lower.col(col)[row - 3],
                            (true, false) => 0.0,
                        })
                    });
                    let block = congruent(&j, &l.info, &j);
                    let push: V6 =
                        std::array::from_fn(|c| (0..6).map(|r| j[r][c] * info_x[r]).sum::<f64>() * w);
                    for (from, sign) in [(l.a, 1.0), (l.b, -1.0)] {
                        if !free[from] {
                            continue;
                        }
                        let p = place[from];
                        for r in 0..6 {
                            g[p + r] -= sign * push[r];
                            for c in 0..=r {
                                h[(p + r) * n + p + c] += w * block[r][c];
                            }
                        }
                    }
                    if free[l.a] && free[l.b] {
                        let (hi, lo) = (place[l.a].max(place[l.b]), place[l.a].min(place[l.b]));
                        for r in 0..6 {
                            for c in 0..6 {
                                h[(hi + r) * n + lo + c] -= w * block[r][c];
                            }
                        }
                    }
                }
                if let Some((stored, middles, hold)) = held {
                    for i in (0..poses.len()).filter(|&i| free[i]) {
                        let at = stored[i].apply(middles[i]);
                        let x = poses[i].then(&stored[i].inverse()).small_of(at);
                        let size = |r: usize| {
                            if r < 3 {
                                (hold.lever / hold.mm).powi(2)
                            } else {
                                hold.mm.powi(-2)
                            }
                        };
                        let chi2: f64 = (0..6).map(|r| size(r) * x[r] * x[r]).sum();
                        let w = weight(chi2, hold.cut);
                        let r = at - middle;
                        let cross =
                            DMat3::from_cols(DVec3::X.cross(r), DVec3::Y.cross(r), DVec3::Z.cross(r));
                        let j = |row: usize, col: usize| match (row < 3, col < 3) {
                            (true, true) | (false, false) => f64::from(row % 3 == col % 3),
                            (false, true) => cross.col(col)[row - 3],
                            (true, false) => 0.0,
                        };
                        let p = place[i];
                        for a in 0..6 {
                            g[p + a] -= w * (0..6).map(|r| j(r, a) * size(r) * x[r]).sum::<f64>();
                            for b in 0..=a {
                                h[(p + a) * n + p + b] +=
                                    w * (0..6).map(|r| j(r, a) * size(r) * j(r, b)).sum::<f64>();
                            }
                        }
                    }
                }
                // A trace of damping keeps a hardly held frame from jumping; it does not move the
                // solution, because it acts on the step only.
                for k in 0..n {
                    h[k * n + k] += if k % 6 < 3 { 1.0 } else { 1e-4 };
                }
                if !cholesky_solve(&mut h, &mut g, n) {
                    return None;
                }
                g
            };
            let mut largest = 0.0f64;
            for i in 0..poses.len() {
                if free[i] {
                    let x: V6 = std::array::from_fn(|k| g[place[i] + k]);
                    poses[i] = Pose::small(&x, middle).then(&poses[i]);
                    largest = x[..3]
                        .iter()
                        .map(|v| v.abs() * 100.0)
                        .chain(x[3..].iter().map(|v| v.abs()))
                        .fold(largest, f64::max);
                }
            }
            if largest < if last { 1e-4 } else { 0.05 } {
                break;
            }
        }
    }
    let cut = cuts.last().copied().unwrap_or(1.0);
    let weights = links
        .iter()
        .map(|l| weight(l.chi2(&poses), if l.firm { FIRM_CUT } else { cut }))
        .collect();
    Some(Solved {
        poses,
        weights,
        rounds,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DQuat;

    fn link(a: usize, b: usize, truth: &[Pose]) -> Link {
        let info = std::array::from_fn(|r| {
            std::array::from_fn(|c| {
                if r != c {
                    0.0
                } else if r < 3 {
                    1e6
                } else {
                    100.0
                }
            })
        });
        Link {
            a,
            b,
            rel: truth[b].inverse().then(&truth[a]),
            pivot: DVec3::new(0.0, 300.0, 0.0),
            lever: 50.0,
            info,
            loose_info: info,
            weakest_share: 0.1,
            firm: false,
        }
    }

    /// A drifted circle closes, and one wrong link loses its weight.
    #[test]
    fn a_circle_is_pulled_onto_its_links_and_a_wrong_link_is_switched_off() {
        let turn = |deg: f64| {
            let q = DQuat::from_rotation_z(deg.to_radians());
            Pose {
                q,
                t: q * DVec3::new(0.0, -300.0, 0.0),
            }
        };
        let truth: Vec<Pose> = (0..36).map(|i| turn(i as f64 * 10.0)).collect();
        let drift = |i: usize| {
            Pose::small(
                &[0.0, 0.0, 0.002 * i as f64, 0.05 * i as f64, 0.0, 0.0],
                DVec3::ZERO,
            )
        };
        let start: Vec<Pose> = truth
            .iter()
            .enumerate()
            .map(|(i, t)| drift(i).then(t))
            .collect();
        let mut links: Vec<Link> = (0..36)
            .flat_map(|i| [1, 2].map(|d| link(i, (i + d) % 36, &truth)))
            .collect();
        let mut wrong = link(5, 20, &truth);
        wrong.rel = Pose::small(&[0.1, 0.0, 0.0, 8.0, 0.0, 0.0], DVec3::new(0.0, 300.0, 0.0))
            .then(&wrong.rel);
        links.push(wrong);
        let free: Vec<bool> = (0..36).map(|i| i > 0).collect();
        let solved = solve(
            &start,
            &free,
            &links,
            None,
            &[100.0, 10.0, 3.0],
            &AtomicBool::new(false),
        )
        .unwrap();
        for (got, want) in solved.poses.iter().zip(&truth) {
            let e = got.then(&want.inverse());
            assert!(e.angle_deg() < 0.01 && e.t.length() < 0.05, "{e:?}");
        }
        assert!(solved.weights[72] < 0.01, "{}", solved.weights[72]);
        assert_eq!(solved.poses[0], start[0]);
        assert!(
            solve(&start, &free, &links, None, &[3.0], &AtomicBool::new(true)).is_none(),
            "cancelled"
        );
    }

    /// Links that hardly hold a direction, all wrong by a little the same way, bend a long chain;
    /// the stored poses stop that.
    #[test]
    fn stored_poses_hold_a_chain_its_links_hardly_hold() {
        let truth: Vec<Pose> = (0..60)
            .map(|i| Pose {
                q: DQuat::IDENTITY,
                t: DVec3::X * i as f64,
            })
            .collect();
        let links: Vec<Link> = (0..59)
            .map(|i| {
                let mut l = link(i, i + 1, &truth);
                l.info[3][3] = 4.0; // half a millimetre
                l.rel = Pose::small(&[0.0, 0.0, 0.0, 0.1, 0.0, 0.0], l.pivot).then(&l.rel);
                l
            })
            .collect();
        let free: Vec<bool> = (0..60).map(|i| i > 0).collect();
        let middles = vec![DVec3::new(0.0, 300.0, 0.0); 60];
        let hold = Hold {
            mm: 0.5,
            cut: 4.0,
            lever: 50.0,
        };
        let end = |held| {
            let solved = solve(&truth, &free, &links, held, &[5.0], &AtomicBool::new(false));
            solved.unwrap().poses[59].t.distance(truth[59].t)
        };
        let (with, without) = (end(Some((&truth[..], &middles[..], hold))), end(None));
        assert!(with < 0.3 && without > 5.0, "{with} mm, {without} mm");
    }

    /// The stored step in a weak direction is dropped where other links show that it was a jump,
    /// and used where nothing else is known.
    #[test]
    fn a_stored_step_that_was_a_jump_loses_its_say() {
        let truth: Vec<Pose> = (0..20)
            .map(|i| Pose {
                q: DQuat::IDENTITY,
                t: DVec3::X * i as f64,
            })
            .collect();
        // Stored: everything from frame 10 on slid by 6 mm.
        let slid = Pose {
            q: DQuat::IDENTITY,
            t: DVec3::X * 6.0,
        };
        let stored: Vec<Pose> = (0..20)
            .map(|i| {
                if i < 10 {
                    truth[i]
                } else {
                    slid.then(&truth[i])
                }
            })
            .collect();
        let mut links: Vec<Link> = Vec::new();
        for i in 0..19 {
            let mut l = link(i, i + 1, &truth);
            // Neighbours do not hold the slide; the stored step says it, 0.5 mm.
            l.info[3][3] = 0.0;
            links.push(l.clone());
            l.info = [[0.0; 6]; 6];
            l.info[3][3] = 4.0;
            l.rel = stored[i + 1].inverse().then(&stored[i]);
            l.firm = true;
            links.push(l);
        }
        let free: Vec<bool> = (0..20).map(|i| i > 0).collect();
        let shift = |links: &[Link]| {
            let cancel = AtomicBool::new(false);
            let cuts = [300.0, 60.0, 12.0, 5.0];
            let solved = solve(&stored, &free, links, None, &cuts, &cancel).unwrap();
            let far = |i: usize| solved.poses[i].t.x - truth[i].t.x;
            (0..20)
                .map(far)
                .fold(0.0, |m: f64, x| if x.abs() > m.abs() { x } else { m })
        };
        assert!((shift(&links) - 6.0).abs() < 0.1, "{}", shift(&links));
        // Links farther apart that see an edge hold it.
        for (a, b) in [(7, 11), (8, 12), (9, 13), (6, 10)] {
            let mut l = link(a, b, &truth);
            l.info[3][3] = 25.0;
            links.push(l);
        }
        assert!(shift(&links).abs() < 0.3, "{}", shift(&links));
    }

    #[test]
    fn sparse_pcg_matches_dense_cholesky_and_is_deterministic() {
        let count = 120usize;
        let turn = |deg: f64| {
            let q = DQuat::from_rotation_z(deg.to_radians());
            Pose {
                q,
                t: q * DVec3::new(0.0, -300.0, 0.0),
            }
        };
        let truth: Vec<Pose> = (0..count)
            .map(|i| turn(i as f64 * (360.0 / count as f64)))
            .collect();
        let drift = |i: usize| {
            Pose::small(
                &[0.0, 0.0, 0.001 * i as f64, 0.03 * i as f64, -0.02 * i as f64, 0.0],
                DVec3::ZERO,
            )
        };
        let start: Vec<Pose> = truth
            .iter()
            .enumerate()
            .map(|(i, t)| drift(i).then(t))
            .collect();
        let mut links: Vec<Link> = Vec::new();
        for i in 0..count {
            for d in [1, 2, 4, 8, count / 2] {
                links.push(link(i, (i + d) % count, &truth));
            }
        }
        let free: Vec<bool> = (0..count).map(|i| i > 0).collect();
        let mut place = vec![usize::MAX; count];
        let mut n = 0;
        for i in 0..count {
            if free[i] {
                place[i] = n;
                n += 6;
            }
        }
        let used: Vec<&Link> = links.iter().filter(|l| free[l.a] || free[l.b]).collect();
        let middle = used
            .iter()
            .map(|l| start[l.b].apply(l.pivot))
            .sum::<DVec3>()
            / used.len() as f64;
        let middles = vec![DVec3::new(0.0, 300.0, 0.0); count];
        let hold = Hold {
            mm: 0.5,
            cut: 4.0,
            lever: 50.0,
        };
        let (diag, off, rhs) = assemble_sparse(
            &start,
            &free,
            &place,
            &used,
            Some((&truth[..], &middles[..], hold)),
            middle,
            10.0,
            n / 6,
        );
        let sparse: Vec<f64> = ssor_pcg_solve(&diag, &off, &rhs)
            .expect("pcg converges")
            .into_iter()
            .flatten()
            .collect();
        let dense = dense_fallback(&diag, &off, &rhs).expect("dense solves");
        let max_diff = sparse
            .iter()
            .zip(&dense)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0f64, f64::max);
        assert!(max_diff < 1e-7, "max_diff={max_diff}");

        let run = |threads: usize| {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(threads)
                .build()
                .expect("pool");
            pool.install(|| {
                solve(
                    &start,
                    &free,
                    &links,
                    Some((&truth[..], &middles[..], hold)),
                    &[100.0, 10.0, 5.0],
                    &AtomicBool::new(false),
                )
                .expect("solved")
                .poses
            })
        };
        let one = run(1);
        let four = run(4);
        assert_eq!(one, four, "must be bit-exact across thread counts");
        for (got, want) in one.iter().zip(&truth) {
            let e = got.then(&want.inverse());
            assert!(e.angle_deg() < 0.01 && e.t.length() < 0.05, "{e:?}");
        }
    }
}
