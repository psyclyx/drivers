//! Arbiter channel selection and PIO. linux: spmi-pmic-arb.c.
use crate::{
    Error, Fault, Invalid, Result, Unsupported, Wait,
    regs::{
        APID_MAP, APID_MAP_V7, APID_MAP_V8, OWNER, OWNERSHIP_TABLE, PMIC_ARB_CMD,
        PMIC_ARB_FEATURES, PMIC_ARB_RDATA0, PMIC_ARB_RDATA1, PMIC_ARB_STATUS, PMIC_ARB_VERSION,
        PMIC_ARB_WDATA0, PMIC_ARB_WDATA1,
    },
    wire::{self, CHANNELS, Entry, Layout, Version},
};
use core::time::Duration;
use hw::{Bound, Diag, Field, Mmio, Reg, Sleep, lifecycle::enter, wait};
use spmi::{Data, Peripheral, Spmi};

/// Independent mappings from reg-names.
#[derive(Clone, Copy)]
pub struct Windows<M> {
    /// Version and APID table.
    pub core: M,
    /// Read/write channels.
    pub chnls: M,
    /// Observer channels.
    pub obsrvr: M,
    /// PIC group summary.
    pub intr: M,
    /// Ownership.
    pub cnfg: M,
    /// Channel tables of v8, `None` before.
    pub tables: Option<Tables<M>>,
}
/// Windows that hold the channel tables on v8.
#[derive(Clone, Copy)]
pub struct Tables<M> {
    /// chnl_map, shared by all buses.
    pub map: M,
    /// chnl_owner of this bus.
    pub owner: M,
}
/// Command timeout.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Maximum wait per command.
    pub done: Bound,
}
impl Timeouts {
    /// PMIC_ARB_TIMEOUT_US, 1 µs polling.
    pub const LINUX: Self = Self {
        done: Bound::new(Duration::from_micros(1000), Duration::from_micros(1)),
    };
}
/// Topology, from the DT resources.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Execution environment, qcom,ee.
    pub ee: u8,
    /// Position of the bus among the arbiter's enabled children.
    pub bus: u8,
    /// Number of APID mappings in the core window (v5). Later arbiters
    /// report the count of each bus.
    pub channels: u16,
    /// Transfer bounds.
    pub timeouts: Timeouts,
}
impl Config {
    /// Holi with the full 0x1100 core window.
    pub const HOLI: Self = Self {
        ee: 0,
        bus: 0,
        channels: 512,
        timeouts: Timeouts::LINUX,
    };
    /// SM8850 (canoe, v8). Bus 0 has the PMK8850, PMH0101 and PMH0110s,
    /// bus 1 the PMIH010x, PMH0104, PMD802x, PMR735D and PM8010s.
    pub const fn canoe(bus: u8) -> Self {
        Self { bus, ..Self::HOLI }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No registers read.
    Attached,
    /// Discovering channels.
    Starting,
    /// Ready for commands.
    Running,
    /// Software quiesced.
    Stopped,
    /// Discovery failed or a command timed out.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// An exclusive adapter for one bus and its local APID cache. `N` bounds
/// the channels of the bus. An arbiter with two buses has a controller for
/// each, which share only read-only windows.
pub struct Controller<M, const N: usize = CHANNELS> {
    pub(crate) regs: Windows<M>,
    pub(crate) cfg: Config,
    pub(crate) layout: Layout,
    // The bus owns channels base..base + count. The tables below count
    // from base.
    pub(crate) base: u16,
    pub(crate) count: u16,
    pub(crate) routes: [Option<Entry>; N],
    // A partially programmed source must keep its APID reserved. Only
    // armed sources are safe to publish to a hard IRQ handler.
    pub(crate) reserved: [u8; N],
    pub(crate) armed: [u8; N],
    pub(crate) generation: u64,
    pub(crate) ack: Option<(u16, u8)>,
    pending: Option<(u16, bool)>,
    state: State,
}
#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

impl<M: Mmio> Controller<M> {
    /// No hardware access. Store this in caller-provided controller storage.
    pub const fn new(regs: Windows<M>, cfg: Config) -> Self {
        Self::with_capacity(regs, cfg)
    }
}
impl<M: Mmio, const N: usize> Controller<M, N> {
    /// As [`Controller::new`] with room for `N` channels.
    pub const fn with_capacity(regs: Windows<M>, cfg: Config) -> Self {
        Self {
            regs,
            cfg,
            layout: Layout::V5,
            base: 0,
            count: 0,
            routes: [None; N],
            reserved: [0; N],
            armed: [0; N],
            generation: 0,
            ack: None,
            pending: None,
            state: State::Attached,
        }
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Re-read the firmware channels. No PMIC reset.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.pending.is_some()
            || self.state == State::Running
            || self.reserved.iter().any(|&b| b != 0)
        {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        let result = self.discover();
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    fn discover(&mut self) -> Result<()> {
        self.count = 0;
        if self.cfg.ee >= 8 {
            return Err(Error::Invalid(Invalid::Config));
        }
        let version = read(&self.regs.core, PMIC_ARB_VERSION)?;
        self.layout =
            Layout::of(version).ok_or(Error::Unsupported(Unsupported::Version(version)))?;
        if self.cfg.bus >= self.layout.buses {
            return Err(Error::Invalid(Invalid::Config));
        }
        let (base, count) = self.span()?;
        if count == 0 || base + u32::from(count) > u32::from(self.layout.apids) {
            return Err(Error::Invalid(Invalid::Config));
        }
        if usize::from(count) > N {
            return Err(Error::Invalid(Invalid::Capacity));
        }
        self.base = base as u16;
        for i in 0..usize::from(count) {
            let apid = usize::from(self.base) + i;
            let map = match (self.layout.version, &self.regs.tables) {
                (Version::V5, _) => read(&self.regs.core, APID_MAP.at(apid, 4)),
                (Version::V7, _) => read(&self.regs.core, APID_MAP_V7.at(apid, 4)),
                (Version::V8, Some(t)) => read(&t.map, APID_MAP_V8.at(apid, 4)),
                (Version::V8, None) => Err(Error::Invalid(Invalid::Config)),
            }?;
            self.routes[i] = if map == 0 {
                None
            } else {
                let owner = match (self.layout.version, &self.regs.tables) {
                    (Version::V5, _) => read(&self.regs.cnfg, OWNERSHIP_TABLE.at(i, 4)),
                    (Version::V7, _) => read(&self.regs.cnfg, OWNER.at(i, 4)),
                    (Version::V8, Some(t)) => read(&t.owner, OWNER.at(i, 4)),
                    (Version::V8, None) => Err(Error::Invalid(Invalid::Config)),
                }?;
                self.layout.entry(map, owner)
            };
        }
        self.count = count;
        Ok(())
    }
    /// First channel and channel count of this bus. The buses follow each
    /// other in the channel numbering.
    /// linux: pmic_arb_init_apid_v7, pmic_arb_init_apid_v8.
    fn span(&self) -> Result<(u32, u16)> {
        if self.layout.version == Version::V5 {
            return Ok((0, self.cfg.channels));
        }
        let (mut base, mut count) = (0, 0);
        for i in 0..=usize::from(self.cfg.bus) {
            base += u32::from(count);
            count = self
                .layout
                .count(read(&self.regs.core, PMIC_ARB_FEATURES.at(i, 4))?);
        }
        Ok((base, count))
    }
    pub(crate) fn ready(&self) -> Result<()> {
        if self.state != State::Running || self.pending.is_some() {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }
    /// Resolve a peripheral. The local writer wins over an earlier
    /// read-only mapping. IRQ ownership is checked independently.
    /// The index counts from the first channel of the bus.
    /// linux: pmic_arb_read_apid_map_v5, pmic_arb_offset_v5.
    pub(crate) fn route(&self, page: Peripheral, write: bool, irq: bool) -> Result<u16> {
        self.ready()?;
        let mut first = None;
        let mut own = None;
        for (i, v) in self.routes[..usize::from(self.count)].iter().enumerate() {
            let Some(v) = v else { continue };
            if v.page != page {
                continue;
            }
            first.get_or_insert(i as u16);
            if v.owner == self.cfg.ee && (!irq || v.irq) {
                own = Some(i as u16);
            }
        }
        match (own, first) {
            (Some(i), _) => Ok(i),
            (_, Some(i)) if !write && !irq => Ok(i),
            (_, Some(_)) => Err(Error::Unsupported(Unsupported::Owner(page.id()))),
            _ => Err(Error::Unsupported(Unsupported::Peripheral(page.id()))),
        }
    }
    /// The channel that a write to this peripheral would use, for a caller
    /// that has only some of them mapped.
    pub fn writer(&self, page: Peripheral) -> Result<u16> {
        Ok(self.base + self.route(page, true, false)?)
    }
    /// Offset and size in `chnls` of the registers that write to this
    /// peripheral, for a caller that hands them to other hardware.
    /// linux: spmi_pmic_arb_map_address.
    pub fn write_window(&self, page: Peripheral) -> Result<(usize, usize)> {
        let offset = self.layout.offset(self.writer(page)?, self.cfg.ee, false);
        Ok((offset, self.layout.channel))
    }
    /// Geometry found by [`Self::start`].
    pub const fn layout(&self) -> &Layout {
        &self.layout
    }
    /// PIC registers of a channel of this bus.
    pub(crate) fn pic_window(&self, index: u16) -> hw::Window<&M> {
        self.channel(index, false)
    }
    /// Release after disabling owned IRQ lines.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.pending.is_some() || self.reserved.iter().any(|&b| b != 0) {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    fn channel(&self, index: u16, reading: bool) -> hw::Window<&M> {
        let m = if reading {
            &self.regs.obsrvr
        } else {
            &self.regs.chnls
        };
        m.window(self.layout.offset(self.base + index, self.cfg.ee, reading))
    }
    async fn done(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let (apid, reading) = self.pending.ok_or(Error::Invalid(Invalid::State))?;
        let result = wait::bit(
            h,
            Wait::Done,
            &self.channel(apid, reading),
            PMIC_ARB_STATUS,
            Field::<u32>::bit(0),
            true,
            self.cfg.timeouts.done,
        )
        .await;
        let status = match result {
            Err(e) => {
                enter(h, &mut self.state, State::Failed);
                return Err(e.into());
            }
            Ok(status) => status,
        };
        self.pending = None;
        // A cancelled PMIC latch clear completes here even when the
        // waiter is recover(). Never clear it twice and lose a new edge.
        if let Some((page, mask)) = self.ack.take()
            && status & 0x0e == 0
        {
            self.armed[usize::from(page)] |= mask;
        }
        if status & 4 != 0 {
            Err(Error::Device(Fault::Denied))
        } else if status & 2 != 0 {
            Err(Error::Device(Fault::Failure))
        } else if status & 8 != 0 {
            Err(Error::Device(Fault::Dropped))
        } else {
            Ok(())
        }
    }
    /// Finish a cancelled or timed-out operation without issuing a new
    /// command. A completed bus fault is returned with the bus reusable.
    pub async fn recover(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let r = self.done(h).await;
        if self.pending.is_none() && !matches!(r, Err(Error::Invalid(_))) {
            enter(h, &mut self.state, State::Running);
        }
        r
    }
}
impl<M: Mmio, const N: usize> Spmi for Controller<M, N> {
    type Error = Error;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        page: Peripheral,
        reg: u8,
        data: Data<'_>,
    ) -> Result<()> {
        let len = data.len();
        if !spmi::fits(reg, len) {
            return Err(Error::Invalid(Invalid::Transfer));
        }
        let reading = matches!(data, Data::Read(_));
        let apid = self.route(page, !reading, false)?;
        self.pending = Some((apid, reading));
        let m = self.channel(apid, reading);
        if let Data::Write(buf) = data {
            let mut out = [0; 8];
            out[..len].copy_from_slice(buf);
            let raw = u64::from_le_bytes(out);
            m.write(PMIC_ARB_WDATA0, raw as u32);
            if len > 4 {
                m.write(PMIC_ARB_WDATA1, (raw >> 32) as u32);
            }
        }
        m.write(PMIC_ARB_CMD, wire::command(reading, reg, len));
        self.done(h).await?;
        if let Data::Read(buf) = data {
            let m = self.channel(apid, true);
            let first = m.read(PMIC_ARB_RDATA0);
            let last = if len > 4 { m.read(PMIC_ARB_RDATA1) } else { 0 };
            if first == u32::MAX || last == u32::MAX {
                read(&m, PMIC_ARB_STATUS)?;
            }
            let bytes = (u64::from(first) | (u64::from(last) << 32)).to_le_bytes();
            buf.copy_from_slice(&bytes[..len]);
        }
        Ok(())
    }
}
