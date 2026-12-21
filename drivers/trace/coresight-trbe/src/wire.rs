//! Local trace buffer geometry and hardware status.
//! linux: coresight-trbe.c, cpu_errata.c.
use crate::{
    Fault, Invalid, Result, Unsupported,
    regs::{
        ABORT, ADDRESS, ENABLE, FILL_MODE, FILLED, FLAG, IGNORE, IRQ, NVM, PROG, STAGE1, STAGE2,
        STOP, TRIGGER, WRAP,
    },
};
use arm_sysreg::midr;
/// ETE ignore packet used to hide alignment and erratum padding.
pub const PAD: u8 = 0x70;
/// Minimum usable interval requested by the Linux driver.
pub const MIN_TRACE: usize = 64;
/// Maximum fill-mode overwrite on affected implementations.
pub const SKIP: usize = 256;

hw::flags! {
    /// Workarounds applied per CPU. TSB repetition belongs to the CPU transport.
    pub struct Errata(u8){
        /// Do not reuse the beginning of a filled region.
        OVERWRITE=0,"overwrite";
        /// Leave a mapped scratch page after the trace limit.
        OVERRUN=1,"overrun";
        /// Drain again after clearing the enable bit.
        DRAIN=2,"drain";
        /// Extra context synchronization on enable.
        SYNC=3,"sync";
        /// Hardware unsafe to enable.
        BROKEN=4,"broken";
    }
}

impl Errata {
    /// Android arm64 CPU erratum ranges. Apply additional platform
    /// workarounds separately. These are properties of each CPU.
    #[must_use]
    pub fn detect(id: u32) -> Self {
        let revision = (midr::variant(id) << 4) | midr::revision(id);
        match (midr::implementer(id), midr::partnum(id)) {
            // 2064142, 2038923 and 1902691.
            (0x41, 0xd46) if revision <= 2 => {
                let mut e = Self::DRAIN | Self::SYNC;
                if revision < 2 {
                    e |= Self::BROKEN;
                }
                e
            }
            // 2119858, 2224489, 2139208 and 2253138.
            (0x41, 0xd47) | (0x41 | 0x6d, 0xd49) => Self::OVERWRITE | Self::OVERRUN,
            (0x41, 0xd48) if revision <= 0x20 => Self::OVERWRITE | Self::OVERRUN,
            _ => Self::NONE,
        }
    }
}

/// Validated features of one CPU.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Caps {
    /// Main processor identity.
    pub midr: u32,
    /// Required write pointer alignment in bytes.
    pub alignment: usize,
    /// Can update translation flags.
    pub flag: bool,
    /// Applicable workarounds.
    pub errata: Errata,
}

impl Caps {
    /// linux: arm_trbe_probe_cpu. Requires self-hosted trace filtering to
    /// stop packet generation during buffer service.
    pub fn decode(midr: u32, dfr: u64, id: u64, extra: Errata) -> Result<Self> {
        if !matches!(dfr >> 44 & 15, 1..=14) {
            return Err(Unsupported::Extension.into());
        }
        if dfr >> 40 & 15 != 1 {
            return Err(Unsupported::Filter.into());
        }
        if id & PROG != 0 {
            return Err(Unsupported::Owned.into());
        }
        let alignment = 1usize << (id & 15);
        if alignment > 2048 {
            return Err(Unsupported::Alignment.into());
        }
        let errata = Errata::detect(midr) | extra;
        if errata.contains(Errata::BROKEN) {
            return Err(Unsupported::Broken.into());
        }
        Ok(Self {
            midr,
            alignment,
            flag: id & FLAG != 0,
            errata,
        })
    }
}
/// CPU translation granule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum Page {
    /// Four KiB.
    K4 = 4096,
    /// Sixteen KiB.
    K16 = 16384,
    /// Sixty-four KiB.
    K64 = 65536,
}
/// Exclusive contiguous segment of the mapped buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window {
    /// First free byte.
    pub offset: usize,
    /// Maximum contiguous space available, including guards.
    pub bytes: usize,
}

/// One validated fill interval, with exclusive address limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// TRBBASER.
    pub base: u64,
    /// Initial write address.
    pub write: u64,
    /// First byte beyond the programmed capture.
    pub limit: u64,
    /// First byte to report, including padding.
    pub offset: usize,
    /// Alignment and erratum prefix.
    pub padding: usize,
    /// Maximum trace bytes excluding padding.
    pub capacity: usize,
    /// Occupied span including padding and any guard page.
    pub reserved: usize,
}

fn align_up(v: usize, a: usize) -> Result<usize> {
    v.checked_add(a - 1)
        .map(|w| w & !(a - 1))
        .ok_or_else(|| Invalid::Overflow.into())
}
impl Window {
    /// Start at offset zero, with the entire allocation available.
    #[must_use]
    pub const fn whole(bytes: usize) -> Self {
        Self { offset: 0, bytes }
    }
    /// Place a fill-mode capture inside the free segment. Workaround
    /// pages and padding are never taken from a neighboring segment.
    pub fn layout(self, caps: Caps, va: u64, bytes: usize, page: Page) -> Result<Layout> {
        let page = page as usize;
        if !caps.alignment.is_power_of_two()
            || caps.alignment > 2048
            || !va.is_multiple_of(page as u64)
            || !bytes.is_multiple_of(page)
        {
            return Err(Invalid::Alignment.into());
        }
        if caps.errata.contains(Errata::BROKEN) {
            return Err(Unsupported::Broken.into());
        }
        va.checked_add(bytes as u64).ok_or(Invalid::Overflow)?;
        let end = self
            .offset
            .checked_add(self.bytes)
            .ok_or(Invalid::Overflow)?;
        if end > bytes {
            return Err(Invalid::Window.into());
        }
        let overwrite = caps.errata.contains(Errata::OVERWRITE);
        let guard = if caps.errata.contains(Errata::OVERRUN) {
            page
        } else {
            0
        };
        let aligned = align_up(self.offset, if overwrite { page } else { caps.alignment })?;
        let start = if overwrite {
            aligned
                .checked_add(SKIP.max(caps.alignment))
                .ok_or(Invalid::Overflow)?
        } else {
            aligned
        };
        let end = end & !(page - 1);
        let stop = end.checked_sub(guard).ok_or(Invalid::Window)?;
        let capacity = stop
            .checked_sub(start)
            .filter(|&n| n >= MIN_TRACE)
            .ok_or(Invalid::Window)?;
        Ok(Layout {
            base: va + (aligned & !(page - 1)) as u64,
            write: va + start as u64,
            limit: va + stop as u64,
            offset: self.offset,
            padding: start - self.offset,
            capacity,
            reserved: end - self.offset,
        })
    }
}

/// Bytes available after a successful drain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capture {
    /// Start of the logical capture.
    pub offset: usize,
    /// Leading ETE ignore bytes.
    pub padding: usize,
    /// Payload bytes after the prefix.
    pub bytes: usize,
    /// Hardware stopped at the programmed limit.
    pub full: bool,
    /// Original stop and syndrome information.
    pub status: Status,
}

/// Decoded buffer stop action.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Partial capture, no pending interrupt.
    Partial,
    /// Filled the programmed range and wrapped to its base.
    Full,
    /// Unrelated interrupt. Continue at the hardware pointer.
    Spurious,
    /// Fault or unexpected trigger. Stop without exposing the capture.
    Fatal,
}
/// TRBSR_EL1 retained in full for syndrome reporting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status(pub u64);
impl Status {
    /// Buffer owns this PPI.
    pub const fn pending(self) -> bool {
        self.0 & IRQ != 0
    }
    /// Exception class.
    pub const fn ec(self) -> u64 {
        (self.0 >> 26) & 63
    }
    /// Buffer stop class or fault status code.
    pub const fn class(self) -> u64 {
        self.0 & 63
    }
    /// Hardware has stopped collecting packets.
    pub const fn stopped(self) -> bool {
        self.0 & STOP != 0
    }
    /// linux: trbe_get_fault_act. Faults take precedence over wrap.
    pub fn action(self, ptr: u64, base: u64, errata: Errata) -> Action {
        if self.0 & (TRIGGER | ABORT) != 0 || matches!(self.ec(), STAGE1 | STAGE2) {
            return Action::Fatal;
        }
        if !self.pending() {
            return Action::Partial;
        }
        if self.0 & WRAP != 0
            && self.ec() == 0
            && self.class() == FILLED
            && (errata.contains(Errata::OVERWRITE) || ptr == base)
        {
            Action::Full
        } else {
            Action::Spurious
        }
    }
}
impl Layout {
    /// Virtual-address fill mode with external trigger ignored.
    #[must_use]
    pub const fn control(self, previous: u64) -> u64 {
        (previous & !(ADDRESS | ENABLE | IGNORE | FILL_MODE | NVM)) | self.limit | IGNORE
    }
    pub(crate) fn capture(self, status: Status, ptr: u64, full: bool) -> Result<Capture> {
        let bytes = if full {
            self.capacity
        } else {
            let n = ptr.checked_sub(self.write).ok_or(Fault::Pointer)?;
            if n > self.capacity as u64 {
                return Err(Fault::Pointer.into());
            }
            n as usize
        };
        Ok(Capture {
            offset: self.offset,
            padding: self.padding,
            bytes,
            full,
            status,
        })
    }
}
