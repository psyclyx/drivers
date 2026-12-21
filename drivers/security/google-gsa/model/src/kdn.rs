//! Stateful key-distribution target. Occupancy only. DMA contents are
//! consumed for ordering checks and never retained in the log.
use super::address;
use sim::Ctx;

/// A retained firmware slot map and the volatile FMP slot map.
#[derive(Default)]
pub struct Bank {
    /// Master keys, PRDT IVs and software per-file derivation selected.
    pub configured: bool,
    /// Retained secure-processor slots.
    pub retained: u16,
    /// Active FMP slots.
    pub live: u16,
    /// Scripted output of software derivation. Synthetic data only.
    pub child: [u8; 32],
}

impl Bank {
    /// Reset the storage engine while retaining firmware state.
    pub fn host_reset(&mut self) {
        self.live = 0;
    }

    pub(super) fn execute(&mut self, cx: &mut Ctx, cmd: u32, args: &[u32], rsp: &mut [u32; 16]) {
        match (cmd, args) {
            (75, [2, 0]) => self.configured = true,
            (74, []) if self.configured => self.live = self.retained,
            (72 | 73, &[lo, hi, cap, n, option]) if self.configured && hi < 16 && n <= 128 => {
                let addr = address(lo, hi);
                let mut sink = [0u8; 128];
                if n != 0 {
                    cx.bus().read(addr, &mut sink[..n as usize]);
                }
                rsp[2] = 1;
                match cmd {
                    72 if n > 0 && option == 0 && cap == n.max(32) => {
                        cx.bus().write(addr, &self.child);
                        rsp[3] = 32;
                    }
                    73 if option < 15 && cap == n => {
                        let mask = 1u16 << option;
                        if n == 0 {
                            self.live &= !mask;
                            self.retained &= !mask;
                        } else {
                            self.live |= mask;
                            self.retained |= mask;
                        }
                    }
                    _ => rsp[1] = 1,
                }
            }
            _ => rsp[1] = 1,
        }
    }
}
