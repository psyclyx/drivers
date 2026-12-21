//! Independent check on the staged GS trios. Record each programmed
//! slice before enable, including the sampled reset levels.
use super::{BIAS, PhyModel, STRIDE, SYSREG};
use exynos_csiphy::regs as r;
use hw::Instant;

/// Expected lane gates and reset sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrioRole {
    /// Receives the sensor link or supplies shared analog controls.
    Primary,
    /// Held in reset during programming and released before the primary lanes.
    Companion,
}

#[derive(Clone, Copy, Default)]
struct Lane {
    setup: u64,
    held: u32,
    free: u32,
    enabled: u32,
    on: bool,
}
pub(super) struct State {
    bias: u8,
    lanes: [Lane; BIAS / 0x100],
}
impl Default for State {
    fn default() -> Self {
        Self {
            bias: 0,
            lanes: [Lane::default(); BIAS / 0x100],
        }
    }
}
impl State {
    pub(super) fn write(&mut self, off: usize, value: u32, reset: u32) {
        if off == SYSREG {
            // A sampled release bit must stay high from activation.
            // The caller supplies the slice-to-bit mapping on observation.
            for lane in &mut self.lanes {
                lane.enabled &= value;
            }
            return;
        }
        if (BIAS..BIAS + 24).contains(&off) {
            self.bias |= 1 << ((off - BIAS) / 4);
            // Changing common bias disturbs every active slice.
            for lane in self.lanes.iter_mut().filter(|l| l.on) {
                lane.setup = 0;
            }
        }
        let Some(lane) = self.lanes.get_mut(off / 0x100) else {
            return;
        };
        let slot = off % 0x100;
        if slot == r::GNR0.offset {
            if value & 1 == 0 {
                *lane = Lane {
                    held: !reset,
                    free: reset,
                    ..Lane::default()
                };
            } else {
                if self.bias != 0x3f {
                    lane.setup = 0;
                }
                lane.on = true;
                lane.enabled = reset;
            }
        } else if lane.on {
            lane.setup = 0;
        } else {
            lane.held &= !reset;
            lane.free &= reset;
            lane.setup |= 1 << (slot / 4);
        }
    }
}

impl PhyModel {
    /// Check the GS lane word set, reset ordering, shared bias and
    /// uninterrupted activation time for this port. Tuning values themselves
    /// are installation-specific. The caller can inspect them with
    /// [Self::word].
    #[must_use]
    pub fn trio_ready(&self, now: Instant, id: usize, reset: u8, role: TrioRole) -> bool {
        if id >= BIAS / STRIDE || reset >= 32 || !self.presence.is_present() {
            return false;
        }
        let mask = 1u32 << reset;
        if self.word(SYSREG, r::RESET_N) & mask == 0 {
            return false;
        }
        let base = id * STRIDE;
        let mut words = 0u64;
        for reg in [
            r::GNR1,
            r::TIME0,
            r::TIME1,
            r::DESKEW0,
            r::DESKEW4,
            r::CRC0,
            r::CRC1,
            r::CRC2,
            r::CDR,
        ] {
            words |= 1 << (reg.offset / 4);
        }
        for i in 0..8 {
            words |= 1 << (r::ANA.at(i, 4).offset / 4);
        }
        (1..=3).all(|i| {
            let off = base + i * 0x100;
            let lane = self.trio.lanes[off / 0x100];
            let (gate, level) = match role {
                TrioRole::Primary => (3, lane.free),
                TrioRole::Companion => (1, lane.held),
            };
            lane.on
                && lane.enabled & mask != 0
                && level & mask != 0
                && lane.setup & words == words
                && self.word(off, r::GNR0) == gate
                && self.word(off, r::DESKEW0) == 0
                && self.word(off, r::DESKEW4) == 0
                && self
                    .enabled(off)
                    .is_some_and(|at| now >= at + self.cfg.settle)
        })
    }
}
