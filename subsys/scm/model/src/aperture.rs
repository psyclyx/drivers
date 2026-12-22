//! Secure routing of the GPU SMMU's context banks.
use crate::endpoint::{Endpoint, Service};
use scm::{Mode, Reply, Request};
use sim::{Bus, Sim};

/// Firmware for one GPU SMMU.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Monitor {
    /// Banks the block implements.
    pub banks: u8,
    /// Bank the command processor may rewrite.
    pub routed: Option<u8>,
    /// Accepted calls.
    pub accepted: usize,
    /// Word returned in a1, which has no defined meaning.
    pub junk: u64,
}
impl Default for Monitor {
    fn default() -> Self {
        Self {
            banks: 8,
            routed: None,
            accepted: 0,
            junk: 0,
        }
    }
}
impl Monitor {
    /// Attach to a simulated host, expecting the ordinary retrying call.
    #[must_use]
    pub fn endpoint<D: sim::Device>(s: &Sim<D>) -> Endpoint<'_, D, Self> {
        Endpoint::new(s).with_mode(Mode::Standard)
    }
    /// Could the command processor switch tables through `bank` now?
    #[must_use]
    pub fn switches(&self, bank: u8) -> bool {
        self.routed == Some(bank)
    }
    /// Decode one call by position, or `None` for another command.
    pub fn accept(&mut self, r: &Request) -> Option<Reply> {
        if r.command.id() != 0x0200_0c1b {
            return None;
        }
        // Four plain values.
        assert_eq!(r.arginfo(), 4);
        let w = r.words();
        // Bits 31:16 all ones, register selector 0, bank in the low byte.
        assert_eq!(w[0] >> 8, 0x00ff_ff00);
        assert_eq!(w[1..4], [u64::from(u32::MAX); 3]);
        let bank = w[0] as u8;
        assert!(bank < self.banks, "bank {bank} does not exist");
        self.routed = Some(bank);
        self.accepted += 1;
        Some(Reply([self.junk, 0, 0]))
    }
}
impl Service for Monitor {
    fn reply(&mut self, _: &mut Bus, r: &Request) -> Option<Reply> {
        self.accept(r)
    }
}
