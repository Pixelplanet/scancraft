//! Row-parallel image work on a few short-lived threads.
//!
//! Not on rayon's shared pool: during a scan the tracker keeps that pool busy, and a picture would wait for a free
//! worker. Starting the threads costs well under a millisecond per picture.

/// Most threads one picture is split over (the scan needs the other cores).
const MAX_THREADS: usize = 4;
/// Fewer items than this per thread are not worth a thread.
const MIN_ITEMS_PER_THREAD: usize = 32 * 1024;

/// Threads worth starting for `items` values.
pub(crate) fn threads_for(items: usize) -> usize {
    let cores = std::thread::available_parallelism().map_or(1, |n| n.get());
    (items / MIN_ITEMS_PER_THREAD).clamp(1, MAX_THREADS).min(cores)
}

/// Splits `data` (rows of `row_len` items) into blocks of whole rows and runs `work(first_row, block)` on each.
/// Returns the results in row order.
pub(crate) fn for_row_blocks<T: Send, R: Send>(data: &mut [T], row_len: usize, work: impl Fn(usize, &mut [T]) -> R + Sync) -> Vec<R> {
    if data.is_empty() || row_len == 0 {
        return Vec::new();
    }
    let rows = data.len().div_ceil(row_len);
    let block_rows = rows.div_ceil(threads_for(data.len()));
    if block_rows >= rows {
        return vec![work(0, data)];
    }
    let work = &work;
    std::thread::scope(|scope| {
        let mut blocks = data.chunks_mut(block_rows * row_len).enumerate();
        let first = blocks.next();
        let others: Vec<_> = blocks.map(|(i, block)| scope.spawn(move || work(i * block_rows, block))).collect();
        let mut out: Vec<R> = first.map(|(_, block)| work(0, block)).into_iter().collect();
        out.extend(others.into_iter().map(|t| t.join().unwrap_or_else(|e| std::panic::resume_unwind(e))));
        out
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blocks_cover_every_row_once_and_in_order() {
        for (rows, row_len) in [(1usize, 7usize), (3, 5), (511, 640), (1024, 1280)] {
            let mut data = vec![0u32; rows * row_len];
            let firsts = for_row_blocks(&mut data, row_len, |first, block| {
                for (k, row) in block.chunks_mut(row_len).enumerate() {
                    row.iter_mut().for_each(|v| *v += (first + k) as u32 + 1);
                }
                first
            });
            assert!(firsts.windows(2).all(|w| w[0] < w[1]) && firsts[0] == 0 && firsts.len() <= MAX_THREADS);
            assert!(data.chunks(row_len).enumerate().all(|(y, row)| row.iter().all(|&v| v == y as u32 + 1)));
        }
        assert!(for_row_blocks(&mut [0u8; 0], 4, |_, _| ()).is_empty());
    }
}
