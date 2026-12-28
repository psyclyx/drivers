//! AP execution environment ownership. linux: gsi_configure_regs,
//! gsi_enable_fw, gsi_setup, gsi_irq_setup and gsi_teardown.
use crate::{
    Fault, Invalid, Irq, IrqHandle, Result, Unsupported, Version, Wait,
    command::{Active, Target},
    regs::{Classes, GSI_CFG, GSI_MCS_CFG, Scratch, read},
    row::Row,
};
use core::time::Duration;
use hw::{
    Barrier, Bound, Diag, Fence, Mmio, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::Paced,
};
/// Hardware timing limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Wait for firmware to enable GSI.
    pub firmware: Bound,
    /// One channel, event or generic command.
    pub command: Bound,
    /// Quiet interval before a channel reset.
    pub reset: Duration,
    /// Interval between STOP retries.
    pub stop: Duration,
    /// Interval between generic command retries.
    pub retry: Duration,
}

impl Timeouts {
    /// GSI_CMD_TIMEOUT, gsi_channel_reset_command and gsi_channel_stop_retry.
    pub const LINUX: Self = Self {
        firmware: Bound::new(ms(100), us(50)),
        command: Bound::new(ms(50), us(10)),
        reset: ms(1),
        stop: ms(3),
        retry: Duration::ZERO,
    };
}
/// Reissues after an explicit retry result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Stop still in progress.
    pub stop: u8,
    /// Remote halt busy.
    pub halt: u8,
    /// Remote flow disable busy.
    pub disable: u8,
}

impl Retries {
    /// gsi_channel_stop_retry, gsi_modem_channel_halt and gsi_modem_channel_flow_control.
    pub const LINUX: Self = Self {
        stop: 10,
        halt: 10,
        disable: 5,
    };
}
/// AP policy, common to every generation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Hardware timing.
    pub timeouts: Timeouts,
    /// Command retry limits.
    pub retries: Retries,
}

impl Config {
    /// Linux driver defaults.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
        retries: Retries::LINUX,
    };
}
/// Firmware and hardware capabilities.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Channels per execution environment.
    pub channels: u8,
    /// Event rings per execution environment.
    pub events: u8,
    /// Complete HW_PARAM_2 value.
    pub parameters: u32,
    /// GSI_SW_VERSION.
    pub firmware: u32,
}

impl Detected {
    /// Extract advertised limits without assuming a board-specific count.
    pub const fn decode(parameters: u32, firmware: u32) -> Option<Self> {
        let channels = ((parameters >> 3) & 31) as u8;
        let events = ((parameters >> 8) & 31) as u8;
        if channels == 0 || events == 0 {
            None
        } else {
            Some(Self {
                channels,
                events,
                parameters,
                firmware,
            })
        }
    }
    /// Extract the limits of GSI 5.x, which reports events in their own
    /// register. The host drives at most the first 32 of either kind.
    pub const fn decode_v5(channels: u32, events: u32, firmware: u32) -> Option<Self> {
        let parameters = channels;
        let (channels, events) = (channels as u8, events as u8);
        if channels == 0 || events == 0 {
            None
        } else {
            Some(Self {
                channels,
                events,
                parameters,
                firmware,
            })
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Register aperture supplied.
    New,
    /// Peripheral and backpressure configured.
    Prepared,
    /// Firmware release requested.
    Enabling,
    /// AP controls channels and event rings.
    Running,
    /// All AP resources released.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Prepared => Configured,
        Enabling => Handoff,
        Running => Running,
        Stopped => Stopped,
    }
}
/// AP command engine and interrupt routing. DMA allocations belong to
/// independent queue groups.
#[derive(Debug)]
pub struct Controller<M> {
    pub(crate) m: M,
    pub(crate) row: &'static Row,
    pub(crate) config: Config,
    state: State,
    detected: Option<Detected>,
    pub(crate) active: Option<Active>,
    pub(crate) channels: u32,
    pub(crate) events: u32,
    enabled: u32,
    ready: u32,
}
impl<M: Mmio> Controller<M> {
    /// Take a GSI 2.11 register mapping without touching the device.
    pub const fn new(m: M, config: Config) -> Self {
        Self::versioned(m, config, Version::V2_11)
    }
    /// Take a register mapping of the given generation without touching the
    /// device. Create its queue groups with [`crate::Queues::versioned`].
    pub const fn versioned(m: M, config: Config, version: Version) -> Self {
        Self {
            m,
            row: version.row(),
            config,
            state: State::New,
            detected: None,
            active: None,
            channels: 0,
            events: 0,
            enabled: 0,
            ready: 0,
        }
    }
    /// Current global lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Register generation chosen at creation.
    pub const fn version(&self) -> Version {
        self.row.version
    }
    /// Supplied timing policy.
    pub const fn config(&self) -> Config {
        self.config
    }
    /// Limits discovered at firmware handoff.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Recover the original aperture.
    pub fn into_mmio(self) -> M {
        self.m
    }
    /// Verify that a retention plan accounts for every allocated AP
    /// channel and event context. A remote or incomplete local command
    /// must retire before clock gating. No interrupts are acknowledged.
    pub fn retention(&self, channels: u32, events: u32) -> Result<()> {
        if self.state != State::Running || channels != self.channels || events != self.events {
            return Err(Invalid::State.into());
        }
        if self.active.is_some() {
            return Err(Invalid::Busy.into());
        }
        let status = read(&self.m, self.row.status)?;
        if status & 1 == 0 {
            return Err(Fault::General(status).into());
        }
        Ok(())
    }
    /// Program the IPA peripheral base and firmware entry points before
    /// loading a new image. Skip for an existing firmware handoff.
    pub fn prepare(&mut self, h: &impl Diag, peripheral: u32) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped)
            || read(&self.m, self.row.status)? & 1 != 0
        {
            return Err(Invalid::State.into());
        }
        if !peripheral.is_multiple_of(4) {
            return Err(Invalid::Address.into());
        }
        crate::program::prepare(&self.m, peripheral);
        self.row.version.prepare(&self.m);
        read(&self.m, self.row.status)?;
        enter(h, &mut self.state, State::Prepared);
        Ok(())
    }
    /// Release an already loaded image. Skip if secure firmware does this.
    pub fn enable<H: Barrier + Diag>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Prepared {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Enabling);
        h.fence(Fence::DmaWrite);
        self.m.write(GSI_MCS_CFG, 1);
        h.fence(Fence::DmaWrite);
        self.m.write(GSI_CFG, 0x205);
        read(&self.m, self.row.status)?;
        Ok(())
    }
    /// Wait for firmware, read limits, and select AP wired interrupts.
    pub async fn handoff<H: Sleep + Diag>(&mut self, h: &H) -> Result<Detected> {
        if self.state == State::Running {
            return Err(Invalid::State.into());
        }
        let mut wait = Paced::start(h, Wait::Firmware, self.config.timeouts.firmware);
        loop {
            let status = read(&self.m, self.row.status)?;
            if status & 1 != 0 {
                wait.ready(());
                break;
            }
            wait.not_yet(status).await?;
        }
        let m = &self.m;
        let limits = read(m, self.row.limits)?;
        let firmware = read(m, self.row.firmware)?;
        let caps = match self.row.version {
            Version::V2_11 => Detected::decode(limits, firmware),
            Version::V5 => Detected::decode_v5(limits, read(m, self.row.event_limit)?, firmware),
        }
        .ok_or(Unsupported::Limits)?;
        self.row.version.wired(m);
        m.write(self.row.intset, 1);
        self.mask_all();
        m.write(self.row.glob_en, 1);
        m.write(self.row.engine_en, 14);
        m.write(self.row.classes_msk, (Classes::GLOBAL | Classes::GENERAL).0);
        read(m, self.row.classes)?;
        self.detected = Some(caps);
        enter(h, &mut self.state, State::Running);
        Ok(caps)
    }
    fn mask_all(&self) {
        let m = &self.m;
        m.write(self.row.classes_msk, 0);
        m.write(self.row.ch_msk, 0);
        m.write(self.row.ev_msk, 0);
        m.write(self.row.ieob_msk, 0);
        m.write(self.row.inter_ch_msk, 0);
        m.write(self.row.inter_ev_msk, 0);
        m.write(self.row.glob_en, 0);
        m.write(self.row.engine_en, 0);
    }
    pub(crate) fn update_mask(&self) {
        let mut classes = Classes::GLOBAL | Classes::GENERAL;
        if self.enabled != 0 {
            classes |= Classes::IEOB;
        }
        if let Some(cmd) = self.active {
            classes |= match cmd.target {
                Target::Event(_) => Classes::EVENT,
                Target::Channel(_) => Classes::CHANNEL,
                Target::Remote(_) => Classes::GLOBAL,
            };
        }
        self.m.write(self.row.classes_msk, classes.0);
    }
    /// Change a reserved event ring between interrupt-driven and polling mode.
    /// Recheck the producer after enabling to cover work arriving while masked.
    pub fn interrupt(&mut self, id: u8, on: bool) -> Result<()> {
        if id >= 32 || self.events & (1 << id) == 0 {
            return Err(Invalid::Index.into());
        }
        if on {
            self.enabled |= 1 << id;
        } else {
            self.enabled &= !(1 << id);
        }
        self.m.write(self.row.ieob_msk, self.enabled);
        self.update_mask();
        read(&self.m, self.row.classes)?;
        Ok(())
    }
    /// Wired AP interrupt handler. A handler in another context owns a clone.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            m: self.m.clone(),
            row: self.row,
        }
    }
    /// Apply the command acknowledgement and latch event work before
    /// reporting any firmware error.
    #[inline]
    pub fn on_irq(&mut self, irq: Irq) -> Result<()> {
        self.ready |= irq.ready & self.events;
        if let Some(a) = self.active.as_mut() {
            a.on_irq(irq);
        }
        irq.check()
    }
    /// Return and clear accumulated IEOB work, including work seen in command waits.
    #[inline]
    pub fn take_ready(&mut self) -> u32 {
        core::mem::take(&mut self.ready)
    }
    pub(crate) fn clear_ready(&mut self, id: u8) {
        self.ready &= !(1 << id);
        self.m.write(self.row.ieob_clr, 1 << id);
    }
    /// Fetch and apply one snapshot synchronously.
    #[inline]
    pub fn service(&mut self) -> Result<Irq> {
        let irq = IrqHandle {
            m: &self.m,
            row: self.row,
        }
        .take_irq()?;
        self.on_irq(irq)?;
        Ok(irq)
    }
    /// Update optional protocol parameters without disturbing command results.
    /// `large_usb` selects the 1024-byte USB packet size.
    pub fn parameters(&mut self, large_usb: Option<bool>, mhi_base: Option<u8>) -> Result<()> {
        if self.state != State::Running || self.active.is_some() {
            return Err(Invalid::State.into());
        }
        let mut word = Scratch(read(&self.m, self.row.scratch)?);
        if let Some(large) = large_usb {
            word = word.with(Scratch::LARGE_USB, u32::from(large));
        }
        if let Some(base) = mhi_base {
            word = word.with(Scratch::MHI, u32::from(base));
        }
        self.m.write(self.row.scratch, word.0);
        read(&self.m, self.row.status)?;
        Ok(())
    }
    /// Mask AP interrupts after releasing all local groups.
    pub fn shutdown(&mut self, h: &impl Diag) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if self.active.is_some() || self.channels != 0 || self.events != 0 {
            return Err(Invalid::Busy.into());
        }
        self.mask_all();
        read(&self.m, self.row.status)?;
        self.detected = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Discard the old EE after platform reset has stopped **all** DMA.
    /// Invalidate every queue with its corresponding reset notification too.
    pub fn lost(&mut self, h: &impl Diag) {
        self.active = None;
        self.channels = 0;
        self.events = 0;
        self.ready = 0;
        self.enabled = 0;
        self.detected = None;
        enter(h, &mut self.state, State::Stopped);
    }
}
