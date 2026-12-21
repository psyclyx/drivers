//! Command queue descriptors, JESD84-B51 and Linux `cqhci.h`.
//! Memory contains 32 task/link pairs followed by a separate ADMA2
//! transfer array for each data tag. Addresses and words are little endian.

use crate::wire::Direction;
use crate::wire::adma::AdmaLayout;
use qcom_ice::Context;

/// Number of task slots.
pub const SLOTS: usize = 32;
/// Reserved task tag for direct commands.
pub const DIRECT: u8 = 31;
/// Task descriptor list alignment.
pub const ALIGN: u64 = 1024;
/// Valid data link (ACT = 6).
pub const LINK: u32 = 0x31;
/// Invalid end link in the direct-command slot.
pub const DIRECT_LINK: u32 = 2;

hw::flags! {
    /// Optional task attributes at their wire bit positions.
    pub struct Flags(u16){
        /// Write to nonvolatile media.
        FORCED_PROGRAM=6,"CQHCI_FORCED_PROG";
        /// Metadata tag.
        DATA_TAG=11,"CQHCI_DATA_TAG";
        /// High priority.
        PRIORITY=13,"CQHCI_PRIORITY";
        /// Process preceding tasks first.
        BARRIER=14,"CQHCI_QBAR";
        /// Request eMMC reliable write.
        RELIABLE=15,"CQHCI_REL_WRITE";
    }
}
impl Flags {
    pub(crate) const WRITE: Self = Self::FORCED_PROGRAM
        .with(Self::DATA_TAG)
        .with(Self::RELIABLE);
    pub(crate) const VALID: Self = Self::WRITE.with(Self::PRIORITY).with(Self::BARRIER);
}

/// Task words with the optional upper crypto context.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Task {
    /// Flags, action and block count or direct command index.
    pub control: u32,
    /// Sector address or direct argument.
    pub argument: u32,
    /// Encryption context for 128-bit tasks. Zero bypasses encryption.
    pub crypto: u64,
}
impl Task {
    // VALID, END, interrupt and ACT=5.
    const BASE: u32 = 0x2f;
    /// Linux `cqhci_prep_task_desc` and `cqhci_prep_crypto_desc`. Validate
    /// the DUN and complete unit range with `Profile::check_io` first.
    #[must_use]
    pub const fn data(
        lba: u32,
        blocks: u16,
        dir: Direction,
        flags: Flags,
        context: Option<Context>,
    ) -> Self {
        let read = if matches!(dir, Direction::Read) {
            1 << 12
        } else {
            0
        };
        let crypto = if let Some(ctx) = context {
            (ctx.dun & 0xffff_ffff) | (ctx.slot as u64) << 32 | 1 << 47
        } else {
            0
        };
        Self {
            control: Self::BASE | (flags.0 & Flags::VALID.0) as u32 | read | (blocks as u32) << 16,
            argument: lba,
            crypto,
        }
    }

    /// Barrier direct command with R1 (`busy=false`) or R1b.
    #[must_use]
    pub const fn direct(opcode: u8, argument: u32, busy: bool) -> Self {
        let response = if busy { 3 << 23 } else { 2 << 23 | 1 << 22 };
        Self {
            control: Self::BASE | 1 << 14 | ((opcode as u32 & 63) << 16) | response,
            argument,
            crypto: 0,
        }
    }
}

/// Linux `cqhci_host_alloc_tdl`. 64-bit DMA uses padded 16-byte links
/// and transfer records. Encrypted queues always use 16-byte tasks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    dma64: bool,
    crypto: bool,
    per_tag: u8,
}

impl Layout {
    /// Layout with `per_tag` transfer descriptors per data tag.
    #[must_use]
    pub const fn new(dma64: bool, crypto: bool, per_tag: u8) -> Self {
        Self {
            dma64,
            crypto,
            per_tag,
        }
    }
    /// Task length in bytes.
    #[must_use]
    pub const fn task(self) -> usize {
        if self.crypto { 16 } else { 8 }
    }
    /// Link and transfer descriptor length in bytes.
    #[must_use]
    pub const fn link(self) -> usize {
        if self.dma64 { 16 } else { 8 }
    }
    /// ADMA transfer encoding.
    #[must_use]
    pub const fn adma(self) -> AdmaLayout {
        if self.dma64 {
            AdmaLayout::Addr64V4
        } else {
            AdmaLayout::Addr32
        }
    }
    /// Byte stride of task/link pairs.
    #[must_use]
    pub const fn stride(self) -> usize {
        self.task() + self.link()
    }
    /// Task descriptor list size in bytes.
    #[must_use]
    pub const fn list(self) -> usize {
        self.stride() * SLOTS
    }
    /// Transfer array size per data task, in bytes.
    #[must_use]
    pub const fn transfers(self) -> usize {
        self.link() * self.per_tag as usize
    }
    /// Total required allocation.
    #[must_use]
    pub const fn bytes(self) -> usize {
        self.list() + DIRECT as usize * self.transfers()
    }
    /// Byte offset of a task record for a tag in 0..32.
    #[must_use]
    pub const fn task_offset(self, tag: u8) -> usize {
        tag as usize * self.stride()
    }
    /// Byte offset of the data tag's transfer array for a tag in 0..31.
    #[must_use]
    pub const fn data_offset(self, tag: u8) -> usize {
        self.list() + tag as usize * self.transfers()
    }
}
