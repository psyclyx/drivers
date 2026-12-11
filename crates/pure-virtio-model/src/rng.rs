//! The virtio-rng backend: fills every posted buffer with deterministic
//! pseudo-random bytes (xorshift64*), so a test can assert on
//! "not all zero" and reproduce a run.

use pure_sim::Bus;

use crate::Chain;

/// The backend's state.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RngState {
    /// Generator state.
    pub seed: u64,
    /// Bytes delivered.
    pub served: u64,
    /// Requests answered.
    pub requests: u64,
}

impl Default for RngState {
    fn default() -> Self {
        Self {
            seed: 0x9e37_79b9_7f4a_7c15,
            served: 0,
            requests: 0,
        }
    }
}

impl RngState {
    fn next(&mut self) -> u64 {
        // xorshift64*
        let mut x = self.seed;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.seed = x;
        x.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    /// Fill the chain's in-buffers with `limit` bytes (or all of them).
    pub(crate) fn handle(&mut self, bus: &mut Bus, chain: &Chain, limit: Option<u32>) -> u32 {
        self.requests += 1;
        let cap = chain.in_capacity() as usize;
        let n = limit.map_or(cap, |l| (l as usize).min(cap));
        let mut data = Vec::with_capacity(n);
        while data.len() < n {
            let w = self.next().to_le_bytes();
            let take = (n - data.len()).min(8);
            data.extend_from_slice(&w[..take]);
        }
        let written = chain.write_in(bus, &data);
        self.served += u64::from(written);
        written
    }
}
