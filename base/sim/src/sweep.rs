//! Independent runs of one test, shared between the cores.

use std::sync::atomic::{AtomicU64, Ordering};

/// Call `run` once for each of `0..n`, on several threads. For sweeps that
/// repeat a whole scenario with one thing different each time, such as the
/// access at which the device goes away: every call builds its own
/// [`Sim`](crate::Sim). Panics if a call does, once all threads have ended.
pub fn sweep(n: u64, run: impl Fn(u64) + Sync) {
    // More would crowd out the other tests that run beside this one.
    const MOST: usize = 16;
    let threads = std::thread::available_parallelism().map_or(1, |t| t.get().min(MOST));
    if threads == 1 || n < 2 {
        return (0..n).for_each(run);
    }
    let next = AtomicU64::new(0);
    std::thread::scope(|s| {
        for _ in 0..threads {
            s.spawn(|| {
                loop {
                    let k = next.fetch_add(1, Ordering::Relaxed);
                    if k >= n {
                        break;
                    }
                    run(k);
                }
            });
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_index_runs_once() {
        for n in [0, 1, 2, 1000] {
            let seen: Vec<AtomicU64> = (0..n).map(|_| AtomicU64::new(0)).collect();
            sweep(n, |k| {
                seen[k as usize].fetch_add(1, Ordering::Relaxed);
            });
            assert!(seen.iter().all(|s| s.load(Ordering::Relaxed) == 1));
        }
    }

    #[test]
    #[should_panic(expected = "a scoped thread panicked")]
    fn a_failure_is_not_lost() {
        sweep(100, |k| assert_ne!(k, 57));
    }
}
