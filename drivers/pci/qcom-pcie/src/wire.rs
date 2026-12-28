//! Board programs, performance levels and the requester hash table.
//! linux: `pci-msm.c` msm_pcie_phy_init_sequence,
//! msm_pcie_cesta_load_sm_seq, msm_pcie_cesta_map_save and
//! msm_pcie_config_sid.
use crate::{Invalid, LinkSpeed, Result, regs::parf::Stream};

/// Bytes of the PHY register window.
pub const PHY_SIZE: u32 = 0x2000;
/// Bytes of the state manager window.
pub const MANAGER_SIZE: usize = 0x7000;
/// Requester IDs a port can map.
pub const STREAMS: usize = 16;

/// One PHY register write, then a pause.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhyWrite {
    /// Byte offset in the PHY window.
    pub offset: u16,
    /// Register value.
    pub value: u32,
    /// Microseconds before the next write.
    pub delay_us: u32,
}

/// The board's PHY sequence: `qcom,phy-sequence` words in host order,
/// three for each write. Calibration data stays with the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhySequence<'a>(&'a [u32]);
impl<'a> PhySequence<'a> {
    /// Check the shape and every offset.
    pub const fn new(words: &'a [u32]) -> Result<Self> {
        let mut i = 0;
        if words.is_empty() || !words.len().is_multiple_of(3) {
            return Err(crate::Error::Invalid(Invalid::Phy));
        }
        while i < words.len() {
            if words[i] >= PHY_SIZE || words[i] & 3 != 0 {
                return Err(crate::Error::Invalid(Invalid::Phy));
            }
            i += 3;
        }
        Ok(Self(words))
    }
    /// Writes in order.
    pub fn iter(&self) -> impl Iterator<Item = PhyWrite> + 'a {
        self.0.as_chunks::<3>().0.iter().map(|w| PhyWrite {
            offset: w[0] as u16,
            value: w[1],
            delay_us: w[2],
        })
    }
}

/// The state manager's program (`qcom,pcie-sm-*`). It turns the port's
/// clocks and rails on and off with CLKREQ# while the CPU sleeps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sequencer<'a> {
    program: &'a [u32],
    branch: &'a [u32],
    branch_offset: u16,
    start_offset: u16,
}
impl<'a> Sequencer<'a> {
    /// Check that the parts fit the window without overlap.
    pub const fn new(
        program: &'a [u32],
        branch: &'a [u32],
        branch_offset: u16,
        start_offset: u16,
    ) -> Result<Self> {
        let first = branch_offset as usize;
        let start = start_offset as usize;
        if program.is_empty()
            || (first | start) & 3 != 0
            || program.len() > first / 4
            || start < first
            || branch.len() > (start - first) / 4
            || start >= MANAGER_SIZE
        {
            return Err(crate::Error::Invalid(Invalid::Sequencer));
        }
        Ok(Self {
            program,
            branch,
            branch_offset,
            start_offset,
        })
    }
    /// Offset and value of each instruction word.
    pub fn words(&self) -> impl Iterator<Item = (usize, u32)> + 'a {
        let first = usize::from(self.branch_offset);
        let at = |base: usize| move |(i, &w): (usize, &u32)| (base + i * 4, w);
        self.program
            .iter()
            .enumerate()
            .map(at(0))
            .chain(self.branch.iter().enumerate().map(at(first)))
    }
    /// The register whose bit 0 starts the program.
    #[must_use]
    pub const fn start(&self) -> usize {
        self.start_offset as usize
    }
}

/// What the port needs from the CESTA resource manager.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Performance {
    /// `D3COLD_STATE`: everything off.
    Off,
    /// `D0_STATE`: on, for this link speed.
    Link(LinkSpeed),
    /// `DRV_STATE`: on for this speed while CLKREQ# is active, off in an
    /// L1 substate.
    Handover(LinkSpeed),
}
impl Performance {
    /// Performance ordinal to vote in the resource manager's power
    /// states 0 (idle) and 1 (active).
    #[must_use]
    pub const fn levels(self) -> [u8; 2] {
        // PERF_LVL_D3COLD, PERF_LVL_L1SS, PERF_LVL_GEN1 and so on.
        match self {
            Self::Off => [0, 0],
            Self::Link(s) => [s.code() + 1, s.code() + 1],
            Self::Handover(s) => [1, s.code() + 1],
        }
    }
}

/// One requester and its stream, relative to the port's first stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StreamEntry {
    /// Bus, device and function.
    pub requester: u16,
    /// `iommu-map` stream minus `qcom,smmu-sid-base`.
    pub sid: u8,
}

/// `crc8()` over the big-endian requester ID, polynomial 7, MSB first.
#[must_use]
pub const fn hash(requester: u16) -> u8 {
    let mut left = requester;
    let mut i = 0;
    while i < 16 {
        left = if left & 0x8000 != 0 {
            (left << 1) ^ 0x0700
        } else {
            left << 1
        };
        i += 1;
    }
    (left >> 8) as u8
}

/// Hash entries to program, with collisions chained to the next slot.
#[derive(Debug, Clone, Copy)]
pub struct StreamTable {
    slots: [(u8, Stream); STREAMS],
    len: usize,
}
impl StreamTable {
    /// Place every entry in order. A chain cannot leave slot 255, since
    /// a zero link ends it.
    pub fn new(entries: &[StreamEntry]) -> Result<Self> {
        let mut table = Self::empty();
        if entries.len() > STREAMS {
            return Err(Invalid::Streams.into());
        }
        for e in entries {
            table.insert(hash(e.requester), *e)?;
        }
        Ok(table)
    }
    pub(crate) const fn empty() -> Self {
        Self {
            slots: [(0, Stream(0)); STREAMS],
            len: 0,
        }
    }
    pub(crate) fn insert(&mut self, mut at: u8, e: StreamEntry) -> Result<()> {
        while let Some((_, old)) = self.slots[..self.len].iter_mut().find(|s| s.0 == at) {
            if old.get(Stream::REQUESTER) == u32::from(e.requester) {
                return Err(Invalid::Streams.into());
            }
            at = at.checked_add(1).ok_or(Invalid::Streams)?;
            *old = old.with(Stream::NEXT, u32::from(at));
        }
        self.slots[self.len] = (
            at,
            Stream(0)
                .with(Stream::REQUESTER, u32::from(e.requester))
                .with(Stream::SID, u32::from(e.sid)),
        );
        self.len += 1;
        Ok(())
    }
    /// Occupied slots.
    pub fn iter(&self) -> impl Iterator<Item = (u8, Stream)> + '_ {
        self.slots[..self.len].iter().copied()
    }
    /// Follow a requester as the hardware does.
    #[must_use]
    pub fn lookup(&self, requester: u16) -> Option<u8> {
        self.follow(hash(requester), requester)
    }
    pub(crate) fn follow(&self, mut at: u8, requester: u16) -> Option<u8> {
        for _ in 0..=self.len {
            let (_, e) = self.iter().find(|s| s.0 == at)?;
            if e.get(Stream::REQUESTER) == u32::from(requester) {
                return Some(e.get(Stream::SID) as u8);
            }
            at = match e.get(Stream::NEXT) {
                0 => return None,
                n => n as u8,
            };
        }
        None
    }
}

/// Training state, `MSM_PCIE_LTSSM_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ltssm(pub u8);
impl Ltssm {
    /// Full power.
    pub const L0: Self = Self(0x11);
    /// Standby in one direction.
    pub const L0S: Self = Self(0x12);
    /// Data can flow without leaving a low power state.
    #[must_use]
    pub const fn active(self) -> bool {
        matches!(self, Self::L0 | Self::L0S)
    }
}
