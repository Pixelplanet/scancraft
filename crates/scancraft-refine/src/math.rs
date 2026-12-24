//! Rigid poses and small symmetric matrices in `f64`, and a dense Cholesky solver.

use glam::{DQuat, DVec3};
use rayon::prelude::*;
use scancraft_core::{Transform, Vec3};

/// A rigid pose.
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

    pub fn to_transform(&self) -> Transform {
        Transform {
            rotation: self.q.as_quat().normalize(),
            translation: self.t.as_vec3(),
            scale: Vec3::ONE,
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

    /// The motion that turns by `x[0..3]` (radians) about `pivot` and then moves by `x[3..6]`.
    pub fn small(x: &V6, pivot: DVec3) -> Self {
        let q = DQuat::from_scaled_axis(DVec3::new(x[0], x[1], x[2]));
        Self {
            q,
            t: pivot + DVec3::new(x[3], x[4], x[5]) - q * pivot,
        }
    }

    /// The inverse of [`Pose::small`]: turn (radians) and shift of `pivot`.
    pub fn small_of(&self, pivot: DVec3) -> V6 {
        let q = if self.q.w < 0.0 { -self.q } else { self.q };
        let r = q.to_scaled_axis();
        let v = self.apply(pivot) - pivot;
        [r.x, r.y, r.z, v.x, v.y, v.z]
    }
}

pub type V6 = [f64; 6];
pub type M6 = [[f64; 6]; 6];

pub fn add_outer(m: &mut M6, v: &V6, w: f64) {
    for a in 0..6 {
        for b in a..6 {
            m[a][b] += w * v[a] * v[b];
        }
    }
}

/// Copies the upper triangle to the lower one.
pub fn mirror(m: &mut M6) {
    for a in 0..6 {
        for b in 0..a {
            m[a][b] = m[b][a];
        }
    }
}

pub fn mul(m: &M6, v: &V6) -> V6 {
    std::array::from_fn(|a| (0..6).map(|b| m[a][b] * v[b]).sum())
}

pub fn dot(a: &V6, b: &V6) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// `aᵀ m b`.
pub fn congruent(a: &M6, m: &M6, b: &M6) -> M6 {
    let mb: M6 =
        std::array::from_fn(|r| std::array::from_fn(|c| (0..6).map(|k| m[r][k] * b[k][c]).sum()));
    std::array::from_fn(|r| std::array::from_fn(|c| (0..6).map(|k| a[k][r] * mb[k][c]).sum()))
}

/// Eigenvalues (ascending) and unit eigenvectors (`.1[k]` belongs to value `k`) of a symmetric
/// matrix, by Jacobi rotations.
pub fn eigen(m: &M6) -> (V6, [V6; 6]) {
    let mut a = *m;
    let mut v: M6 = std::array::from_fn(|r| std::array::from_fn(|c| f64::from(r == c)));
    for _ in 0..40 {
        let off: f64 = (0..6)
            .flat_map(|r| (r + 1..6).map(move |c| (r, c)))
            .map(|(r, c)| a[r][c] * a[r][c])
            .sum();
        let scale: f64 = (0..6).map(|r| a[r][r] * a[r][r]).sum();
        if off <= 1e-26 * scale.max(1e-300) {
            break;
        }
        for p in 0..5 {
            for q in p + 1..6 {
                if a[p][q] == 0.0 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = if theta >= 0.0 { 1.0 } else { -1.0 }
                    / (theta.abs() + (theta * theta + 1.0).sqrt());
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for row in &mut a {
                    let (x, y) = (row[p], row[q]);
                    row[p] = c * x - s * y;
                    row[q] = s * x + c * y;
                }
                for k in 0..6 {
                    let (x, y) = (a[p][k], a[q][k]);
                    a[p][k] = c * x - s * y;
                    a[q][k] = s * x + c * y;
                }
                for row in &mut v {
                    let (x, y) = (row[p], row[q]);
                    row[p] = c * x - s * y;
                    row[q] = s * x + c * y;
                }
            }
        }
    }
    let mut order = [0, 1, 2, 3, 4, 5];
    order.sort_by(|&x, &y| a[x][x].total_cmp(&a[y][y]));
    (
        order.map(|k| a[k][k]),
        order.map(|k| std::array::from_fn(|r| v[r][k])),
    )
}

/// Dot product in eight lanes, so that the compiler can use vector instructions.
fn product(a: &[f64], b: &[f64]) -> f64 {
    let ((a8, a1), (b8, b1)) = (a.as_chunks::<8>(), b.as_chunks::<8>());
    let mut lanes = [0.0; 8];
    for (x, y) in a8.iter().zip(b8) {
        for k in 0..8 {
            lanes[k] += x[k] * y[k];
        }
    }
    lanes.iter().sum::<f64>() + a1.iter().zip(b1).map(|(x, y)| x * y).sum::<f64>()
}

/// Rows factorised together.
const BLOCK: usize = 48;

/// Solves `a x = b` for a symmetric positive definite `a` (lower triangle, row-major, `n x n`),
/// overwriting both; `b` becomes `x`. False if `a` is not positive definite.
pub fn cholesky_solve(a: &mut [f64], b: &mut [f64], n: usize) -> bool {
    debug_assert!(a.len() == n * n && b.len() == n);
    // First column with a value in each row: a pose graph is sparse, and rows stay empty before it.
    let first: Vec<usize> = (0..n)
        .map(|r| (0..=r).find(|&c| a[r * n + c] != 0.0).unwrap_or(r))
        .collect();
    // The entries `from..to` of a row, from the finished rows above it.
    let fill = |r: usize, row: &mut [f64], done: &[f64], start: usize, to: usize| {
        for c in first[r].max(start)..to {
            let other = &done[(c - start) * n..(c - start) * n + c + 1];
            let from = first[r].max(first[c]);
            let s = if from < c {
                product(&row[from..c], &other[from..c])
            } else {
                0.0
            };
            row[c] = (row[c] - s) / other[c];
        }
    };
    // A block of rows is finished one after the other, then its columns in all rows below at the
    // same time. Every entry is computed as in the plain order, so the bits are the same.
    for start in (0..n).step_by(BLOCK) {
        let end = (start + BLOCK).min(n);
        for r in start..end {
            let (done, rest) = a[start * n..].split_at_mut((r - start) * n);
            let row = &mut rest[..n];
            fill(r, row, done, start, r);
            let s: f64 = row[first[r]..r].iter().map(|x| x * x).sum();
            let d = row[r] - s;
            if !(d > 0.0 && d.is_finite()) {
                return false;
            }
            row[r] = d.sqrt();
        }
        let (done, below) = a[start * n..].split_at_mut((end - start) * n);
        below
            .par_chunks_mut(n)
            .with_min_len(BLOCK)
            .enumerate()
            .for_each(|(k, row)| fill(end + k, row, done, start, end));
    }
    for r in 0..n {
        let row = &a[r * n..r * n + r + 1];
        let s: f64 = (first[r]..r).map(|c| row[c] * b[c]).sum();
        b[r] = (b[r] - s) / row[r];
    }
    for r in (0..n).rev() {
        b[r] /= a[r * n + r];
        let x = b[r];
        for c in first[r]..r {
            b[c] -= a[r * n + c] * x;
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eigen_and_cholesky_solve_a_known_system() {
        // A = B Bᵀ + I for a made-up B.
        let b: M6 =
            std::array::from_fn(|r| std::array::from_fn(|c| ((r * 7 + c * 3) % 5) as f64 - 1.7));
        let a: M6 = std::array::from_fn(|r| {
            std::array::from_fn(|c| {
                (0..6).map(|k| b[r][k] * b[c][k]).sum::<f64>() + f64::from(r == c)
            })
        });
        let (values, vectors) = eigen(&a);
        for (value, vector) in values.iter().zip(&vectors) {
            let av = mul(&a, vector);
            assert!(av
                .iter()
                .zip(vector)
                .all(|(x, y)| (x - value * y).abs() < 1e-9));
            assert!((dot(vector, vector) - 1.0).abs() < 1e-12);
        }
        assert!(values.windows(2).all(|w| w[0] <= w[1]));
        let want = [1.0, -2.0, 0.5, 3.0, 0.0, -1.0];
        let mut x = mul(&a, &want).to_vec();
        let mut flat: Vec<f64> = a.iter().flatten().copied().collect();
        assert!(cholesky_solve(&mut flat, &mut x, 6));
        assert!(
            x.iter().zip(&want).all(|(x, y)| (x - y).abs() < 1e-9),
            "{x:?}"
        );
        let mut bad = vec![0.0; 36];
        assert!(!cholesky_solve(&mut bad, &mut [0.0; 6], 6));
    }

    /// Larger than a block, with empty corners as in a pose graph.
    #[test]
    fn a_large_system_is_solved_whatever_the_number_of_threads() {
        let n = 330;
        let mut full = vec![0.0; n * n];
        for r in 0..n {
            for c in 0..=r {
                if r - c < 40 || (r > 290 && c < 30) {
                    full[r * n + c] = (((r * 31 + c * 17) % 23) as f64 - 11.0) / 23.0;
                }
            }
            full[r * n + r] = 60.0;
        }
        let want: Vec<f64> = (0..n).map(|i| (i % 7) as f64 - 3.0).collect();
        let at = |r: usize, c: usize| full[r.max(c) * n + r.min(c)];
        let b: Vec<f64> = (0..n)
            .map(|r| (0..n).map(|c| at(r, c) * want[c]).sum())
            .collect();
        let run = |threads: usize| {
            let pool = rayon::ThreadPoolBuilder::new().num_threads(threads);
            let (mut a, mut x) = (full.clone(), b.clone());
            let pool = pool.build().expect("a pool");
            assert!(pool.install(|| cholesky_solve(&mut a, &mut x, n)));
            x
        };
        let one = run(1);
        assert!(one.iter().zip(&want).all(|(x, y)| (x - y).abs() < 1e-9));
        assert_eq!(one, run(5));
    }

    #[test]
    fn a_small_motion_about_a_pivot_is_read_back() {
        let pivot = DVec3::new(10.0, 300.0, -20.0);
        let x = [0.02, -0.01, 0.03, 1.0, -2.0, 0.5];
        let back = Pose::small(&x, pivot).small_of(pivot);
        assert!(
            x.iter().zip(&back).all(|(a, b)| (a - b).abs() < 1e-12),
            "{back:?}"
        );
    }
}
