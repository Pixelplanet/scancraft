//! Lookup tables of the fused surface: grid cell to index.
//!
//! Merging one keyframe asks for the 27 voxels around each of ~28 000 points. With a plain
//! `HashMap` per voxel, hashing and cache misses were most of the merge time, and the background
//! fusion fell further behind with every keyframe. Voxels are therefore stored in blocks of
//! 4 x 4 x 4, so the 27 neighbours sit in at most 8 blocks, and the keys are hashed with two
//! multiplications instead of SipHash (they come from geometry, not from an attacker).

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

/// Hasher for grid cells (`[i32; 3]`).
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct CellHasher(u64);

const MIX: u64 = 0x9E37_79B9_7F4A_7C15; // 2^64 / golden ratio, odd

impl Hasher for CellHasher {
    fn write(&mut self, bytes: &[u8]) {
        for part in bytes.chunks(8) {
            let mut word = [0u8; 8];
            word[..part.len()].copy_from_slice(part);
            self.write_u64(u64::from_le_bytes(word));
        }
    }

    fn write_u64(&mut self, v: u64) {
        // The upper half of the product carries every input bit; folding it down spreads them
        // over the low bits, which choose the bucket.
        let m = (self.0 ^ v).wrapping_mul(MIX);
        self.0 = m ^ (m >> 32);
    }

    /// The length prefix of an array: the same for every key.
    fn write_usize(&mut self, _: usize) {}

    fn finish(&self) -> u64 {
        self.0.wrapping_mul(MIX)
    }
}

pub(crate) type CellMap<V> = HashMap<[i32; 3], V, BuildHasherDefault<CellHasher>>;

const EDGE_BITS: i32 = 2;
const BLOCK: usize = 1 << (3 * EDGE_BITS);
const EMPTY: u32 = u32::MAX;

/// `HashMap<[i32; 3], u32>` for densely clustered voxels. `u32::MAX` cannot be stored.
#[derive(Debug, Clone, Default)]
pub(crate) struct VoxelIndex {
    blocks: CellMap<u32>,
    slots: Vec<[u32; BLOCK]>,
}

fn split(key: [i32; 3]) -> ([i32; 3], usize) {
    let low = |v: i32| (v & ((1 << EDGE_BITS) - 1)) as usize;
    (key.map(|v| v >> EDGE_BITS), (low(key[0]) << (2 * EDGE_BITS)) | (low(key[1]) << EDGE_BITS) | low(key[2]))
}

impl VoxelIndex {
    pub fn get(&self, key: [i32; 3]) -> Option<u32> {
        let (block, slot) = split(key);
        let v = self.slots[*self.blocks.get(&block)? as usize][slot];
        (v != EMPTY).then_some(v)
    }

    pub fn insert(&mut self, key: [i32; 3], value: u32) {
        debug_assert_ne!(value, EMPTY);
        let (block, slot) = split(key);
        let slots = &mut self.slots;
        let b = *self.blocks.entry(block).or_insert_with(|| {
            slots.push([EMPTY; BLOCK]);
            (slots.len() - 1) as u32
        });
        self.slots[b as usize][slot] = value;
    }

    pub fn remove(&mut self, key: [i32; 3]) {
        let (block, slot) = split(key);
        if let Some(&b) = self.blocks.get(&block) {
            self.slots[b as usize][slot] = EMPTY;
        }
    }

    #[inline]
    fn block(&self, key: [i32; 3]) -> &[u32; BLOCK] {
        self.blocks.get(&key).map_or(&[EMPTY; BLOCK], |&b| &self.slots[b as usize])
    }

    /// Centre, +x, -x, +y, -y, +z, -z in that order. Only neighbours
    /// across a block face need a second hash lookup.
    #[inline]
    pub fn cross(&self, key: [i32; 3]) -> [Option<u32>; 7] {
        let (block, at) = split(key);
        let slots = self.block(block);
        let lookup = |axis: usize, delta: i32| {
            let mut k = key;
            k[axis] = k[axis].wrapping_add(delta);
            let (other, pos) = split(k);
            if other[axis] == block[axis] { slots[pos] } else { self.block(other)[pos] }
        };
        let out = [slots[at], lookup(0, 1), lookup(0, -1), lookup(1, 1), lookup(1, -1), lookup(2, 1), lookup(2, -1)];
        out.map(|v| (v != EMPTY).then_some(v))
    }

    /// The entries of the 3 x 3 x 3 voxels around `key`, in x, y, z order.
    /// Each axis reaches at most two blocks. Fetch each block once and
    /// use the low bits to address its slots, keeping the scan order for ties.
    pub fn around(&self, key: [i32; 3]) -> [Option<u32>; 27] {
        let lo = key.map(|v| v.wrapping_sub(1));
        let base = lo.map(|v| v >> EDGE_BITS);
        let hi = key.map(|v| v.wrapping_add(1) >> EDGE_BITS);
        let mut blocks = [&[EMPTY; BLOCK]; 8];
        let keys = [base, hi];
        for x in 0..=usize::from(hi[0] != base[0]) {
            for y in 0..=usize::from(hi[1] != base[1]) {
                for z in 0..=usize::from(hi[2] != base[2]) {
                    blocks[4 * x + 2 * y + z] = self.block([keys[x][0], keys[y][1], keys[z][2]]);
                }
            }
        }
        let [x, y, z] = lo.map(|v| (v & 3) as usize);
        std::array::from_fn(|i| {
            let (a, b, c) = (x + i / 9, y + i / 3 % 3, z + i % 3);
            let block = 4 * (a >> 2) + 2 * (b >> 2) + (c >> 2);
            let v = blocks[block][16 * (a & 3) + 4 * (b & 3) + (c & 3)];
            (v != EMPTY).then_some(v)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_block_index_answers_like_a_hash_map() {
        let mut seed = 7u32;
        let mut next = |n: u32| {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed >> 8) % n
        };
        let mut index = VoxelIndex::default();
        let mut map: HashMap<[i32; 3], u32> = HashMap::new();
        for i in 0..40_000 {
            // Around the origin, so negative keys and block borders are covered.
            let key = [next(23) as i32 - 11, next(23) as i32 - 11, next(23) as i32 - 11];
            match next(3) {
                0 => {
                    index.remove(key);
                    map.remove(&key);
                }
                _ => {
                    index.insert(key, i);
                    map.insert(key, i);
                }
            }
            let probe = [next(27) as i32 - 13, next(27) as i32 - 13, next(27) as i32 - 13];
            assert_eq!(index.get(probe), map.get(&probe).copied());
            let mut expected = Vec::new();
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        expected.push(map.get(&[probe[0] + dx, probe[1] + dy, probe[2] + dz]).copied());
                    }
                }
            }
            assert_eq!(index.around(probe).to_vec(), expected);
            assert_eq!(index.cross(probe), [13, 22, 4, 16, 10, 14, 12].map(|i| expected[i]));
        }
    }

    #[test]
    fn the_cell_hash_spreads_a_flat_patch_over_the_buckets() {
        use std::hash::{BuildHasher, Hash};
        // A 128 x 128 patch in each coordinate plane into 2^14 buckets by the low bits, as the
        // table picks them: an even spread leaves about 37 % empty.
        for axis in 0..3 {
            let mut used = vec![false; 1 << 14];
            for a in 0..128 {
                for b in 0..128 {
                    let mut key = [a - 64, b - 64, 5];
                    key.rotate_right(axis);
                    let mut h = BuildHasherDefault::<CellHasher>::default().build_hasher();
                    key.hash(&mut h);
                    used[(h.finish() & 0x3fff) as usize] = true;
                }
            }
            let used = used.iter().filter(|&&u| u).count();
            assert!(used > 9_000, "axis {axis}: {used} of 16384 buckets used");
        }
    }
}
