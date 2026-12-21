//! Read-only directory, message RAM and IMEM access.
use crate::{
    Error, Fault, Invalid, Layout, Master, MasterConfig, Result, SleepRecord, Wait,
    regs::{
        BOOTLOADER_DISPLAY, BOOTLOADER_END, BOOTLOADER_LOAD_KERNEL, BOOTLOADER_LOAD_KERNEL_END,
        BOOTLOADER_LOAD_KERNEL_START, BOOTLOADER_START, ENTRY, MASTER, RPM_OFFSET, RPMH_OFFSET,
        SCLK,
    },
};
use hw::{
    Bound, BusAddr, Diag, Mmio, Reg, Sleep,
    time::{ticks_to_ns, us},
    wait::Paced,
};
/// Resolve the physical record area. The caller validates and maps
/// this address before constructing the reader. linux: soc_sleep_stats_probe.
pub fn locate(directory: &impl Mmio, layout: Layout, resource: BusAddr) -> Result<BusAddr> {
    let offset = match layout {
        Layout::Legacy => 0,
        Layout::Rpm => directory.read(RPM_OFFSET),
        Layout::Rpmh => directory.read(RPMH_OFFSET),
    };
    if offset == u32::MAX {
        return Err(Error::Gone);
    }
    layout
        .address(resource, offset)
        .ok_or_else(|| Invalid::Mapping.into())
}
// The records have no sequence word. Reject visibly torn updates
// across either the split 64-bit fields or the independent counters.
// All-ones timestamps and masks are data. No supported format can
// have an absent tag or a full 32-core mask and count of all ones.
fn snapshot<const N: usize>(m: &impl Mmio, start: Reg<u32>, len: usize) -> Result<[u8; N]> {
    let mut out = [0; N];
    let mut changed = false;
    for checking in [false, true] {
        for (i, bytes) in out[..len].as_chunks_mut::<4>().0.iter_mut().enumerate() {
            let v = m.read(start.at(i, 4)).to_le_bytes();
            if checking {
                changed |= *bytes != v;
            } else {
                bytes.copy_from_slice(&v);
            }
        }
    }
    if m.read(start) == u32::MAX && m.read(start.at(1, 4)) == u32::MAX {
        return Err(Error::Gone);
    }
    if changed {
        return Err(Fault::Changed.into());
    }
    Ok(out)
}
/// Format and available RAM after resolving the directory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Firmware entry layout.
    pub layout: Layout,
    /// Bytes mapped at the record base.
    pub span: usize,
}

/// SoC mode counters.
pub struct Controller<M> {
    m: M,
    cfg: Config,
}
impl<M: Mmio> Controller<M> {
    /// Check the mapping before any reads.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        if cfg.span < cfg.layout.bytes() {
            return Err(Invalid::Mapping.into());
        }
        Ok(Self { m, cfg })
    }
    /// Number of sleep modes in the selected format.
    pub const fn count(&self) -> usize {
        self.cfg.layout.count()
    }
    /// Take a stable snapshot. linux: stats_show.
    pub fn read(&self, index: usize) -> Result<SleepRecord> {
        let layout = self.cfg.layout;
        if index >= layout.count() {
            return Err(Invalid::Index(index).into());
        }
        let r = ENTRY.at(index, layout.stride());
        // The final three appended words are reserved.
        let used = if layout == Layout::Rpmh { 32 } else { 36 };
        let bytes = snapshot::<48>(&self.m, r, used)?;
        layout.decode(&bytes).ok_or_else(|| Invalid::Mapping.into())
    }
}
/// Master handshakes in the RPM message RAM.
pub struct Masters<M> {
    m: M,
    cfg: MasterConfig,
}
impl<M: Mmio> Masters<M> {
    /// Validate the last slot as well as the first.
    pub fn new(m: M, cfg: MasterConfig) -> Result<Self> {
        cfg.offset(cfg.count.checked_sub(1).ok_or(Invalid::Mapping)?)?;
        Ok(Self { m, cfg })
    }
    /// Snapshot a single slot. linux: msm_rpm_master_copy_stats.
    pub fn read(&self, index: usize) -> Result<Master> {
        let r = MASTER.at(self.cfg.offset(index)?, 1);
        let bytes = snapshot::<80>(&self.m, r, self.cfg.version.bytes())?;
        self.cfg
            .version
            .decode(&bytes)
            .ok_or_else(|| Invalid::Mapping.into())
    }
}
/// Bootloader timing on the low-frequency clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Markers {
    /// Bootloader entry.
    pub start: u32,
    /// Bootloader exit.
    pub end: u32,
    /// Display initialization.
    pub display: u32,
    /// Kernel load duration.
    pub kernel: u32,
    /// Optional load start and end.
    pub loading: Option<(u32, u32)>,
}

/// Polling across the asynchronous sleep clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Wait for a matching pair of nonzero ticks.
    pub stable: Bound,
}

impl Timeouts {
    /// linux: msm_timer_get_sclk_ticks samples at one microsecond
    /// intervals. Allow two 32.768 kHz ticks to cross a wrap.
    pub const LINUX: Self = Self {
        stable: Bound::new(us(70), us(1)),
    };
}
/// IMEM markers and the independent MPM2 sleep clock.
pub struct Boot<M> {
    imem: M,
    counter: M,
    hz: u32,
    timeouts: Timeouts,
}
impl<M: Mmio> Boot<M> {
    /// Map at least four IMEM words and one counter word.
    pub fn new(imem: M, counter: M, hz: u32, timeouts: Timeouts) -> Result<Self> {
        if hz == 0 {
            return Err(Invalid::Rate.into());
        }
        Ok(Self {
            imem,
            counter,
            hz,
            timeouts,
        })
    }
    /// Read the four mandatory markers. Request the additional pair only
    /// if the firmware implements them and the mapping spans six words.
    pub fn markers(&self, extended: bool) -> Result<Markers> {
        let read = |r| self.imem.read(r);
        let markers = Markers {
            start: read(BOOTLOADER_START),
            end: read(BOOTLOADER_END),
            display: read(BOOTLOADER_DISPLAY),
            kernel: read(BOOTLOADER_LOAD_KERNEL),
            loading: extended.then(|| {
                (
                    read(BOOTLOADER_LOAD_KERNEL_START),
                    read(BOOTLOADER_LOAD_KERNEL_END),
                )
            }),
        };
        if read(BOOTLOADER_START) == u32::MAX && read(BOOTLOADER_END) == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(markers)
    }
    /// Sample until consecutive reads agree. Zero and all ones can occur
    /// on wrap. Accept the next stable tick and report persistent all ones
    /// as removal. linux: msm_timer_get_sclk_ticks.
    pub async fn ticks(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<u32> {
        let mut wait = Paced::start(h, Wait::Counter, self.timeouts.stable);
        let mut previous = self.counter.read(SCLK);
        loop {
            if let Err(error) = wait.not_yet(previous).await {
                return if previous == u32::MAX {
                    Err(Error::Gone)
                } else {
                    Err(error.into())
                };
            }
            let now = self.counter.read(SCLK);
            if now == previous && now != 0 && now != u32::MAX {
                return Ok(wait.ready(now));
            }
            previous = now;
        }
    }
    /// Convert two clock samples at most one wrap apart to nanoseconds.
    pub const fn elapsed_ns(&self, start: u32, end: u32) -> u64 {
        ticks_to_ns(end.wrapping_sub(start) as u64, self.hz)
    }
}
