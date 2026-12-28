//! Link ownership and clock-stop transitions. linux: swr-mstr-ctrl.c
//! swrm_probe, swrm_master_init, swrm_runtime_suspend and swrm_runtime_resume.
use crate::{
    Clock, Error, Fault, Invalid, Result, Unsupported, Wait,
    error::STATE,
    ports::Active,
    regs::{self, Params},
};
use core::time::Duration;
use hw::{
    Bound, Diag, Field, Mmio, Reg, Register, Sleep,
    lifecycle::enter,
    mmio::Access,
    time::{ms, us},
    wait::{self, delay},
};
use soundwire::{Bank, wire};

/// Command FIFO layout, selected independently of the revision.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cpu {
    /// Controller command FIFO.
    Primary,
    /// CPU1 command FIFO on revision 1.6.
    Secondary,
    /// Registers of execution environment one on revision 2.x.
    Environment,
}

impl Cpu {
    /// Largest manager port number.
    const fn ports(self) -> u8 {
        match self {
            Self::Primary | Self::Secondary => 8,
            Self::Environment => 14,
        }
    }
}

/// SWRM hardware revision.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Version {
    /// 1.3.
    V1p3 = 0x0104_0000,
    /// 1.5.
    V1p5 = 0x0105_0000,
    /// 1.5.1.
    V1p5p1 = 0x0105_0001,
    /// 1.6.
    V1p6 = 0x0106_0000,
    /// 2.0.
    V2p0 = 0x0200_0000,
    /// 2.1.
    V2p1 = 0x0201_0000,
    /// 2.2.
    V2p2 = 0x0202_0000,
}

#[derive(Clone, Copy)]
struct Features {
    version: Version,
    link: bool,
    continuation: bool,
    bus_reset: bool,
    special_delay: bool,
    environment: bool,
}
const fn second(version: Version) -> Features {
    Features {
        version,
        link: true,
        continuation: true,
        bus_reset: true,
        special_delay: false,
        environment: true,
    }
}
const REVISIONS: [Features; 7] = [
    Features {
        version: Version::V1p3,
        link: false,
        continuation: false,
        bus_reset: false,
        special_delay: true,
        environment: false,
    },
    Features {
        version: Version::V1p5,
        link: false,
        continuation: false,
        bus_reset: false,
        special_delay: false,
        environment: false,
    },
    Features {
        version: Version::V1p5p1,
        link: false,
        continuation: true,
        bus_reset: true,
        special_delay: false,
        environment: false,
    },
    Features {
        version: Version::V1p6,
        link: true,
        continuation: true,
        bus_reset: true,
        special_delay: false,
        environment: false,
    },
    second(Version::V2p0),
    second(Version::V2p1),
    second(Version::V2p2),
];
impl Version {
    fn info(self) -> Features {
        match self {
            Self::V1p3 => REVISIONS[0],
            Self::V1p5 => REVISIONS[1],
            Self::V1p5p1 => REVISIONS[2],
            Self::V1p6 => REVISIONS[3],
            Self::V2p0 => REVISIONS[4],
            Self::V2p1 => REVISIONS[5],
            Self::V2p2 => REVISIONS[6],
        }
    }
    pub(crate) fn special_delay(self) -> bool {
        self.info().special_delay
    }
    /// Control through the registers of one execution environment, with
    /// PCM on every port.
    pub(crate) fn environment(self) -> bool {
        self.info().environment
    }
}
/// Hardware capability limits after applying platform constraints.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Component revision.
    pub version: Version,
    /// Read FIFO depth.
    pub read_depth: u8,
    /// Write FIFO depth.
    pub write_depth: u8,
    /// Available logical numbers.
    pub devices: u8,
    /// Available manager data ports.
    pub ports: u8,
    /// Available physical lanes, zero if unreported.
    pub lanes: u8,
}

impl Detected {
    /// Decode hardware registers. Older blocks do not always report
    /// the number of ports or enumeration slots.
    pub fn from_raw(version: u32, p: Params, cfg: Config) -> Result<Self> {
        cfg.check()?;
        if version == u32::MAX || p.is_all_ones() {
            return Err(Error::Gone);
        }
        let version = REVISIONS
            .iter()
            .find(|i| i.version as u32 == version)
            .ok_or(Error::Unsupported(Unsupported::Version(version)))?
            .version;
        if cfg.cpu == Cpu::Secondary && version != Version::V1p6
            || (cfg.cpu == Cpu::Environment) != version.environment()
        {
            return Err(Error::Unsupported(Unsupported::Cpu));
        }
        let read_depth = p.get(Params::RD_FIFO_DEPTH) as u8;
        let write_depth = p.get(Params::WR_FIFO_DEPTH) as u8;
        if read_depth == 0 || write_depth == 0 {
            return Err(Error::Device(Fault::Parameters(p.0)));
        }
        let ports = (p.get(Params::DOUT_PORTS) + p.get(Params::DIN_PORTS)) as u8;
        let devices = p.get(Params::AUTO_ENUM_SLAVES) as u8;
        let limit = |hw: u8, max| if hw == 0 { max } else { hw.min(max) };
        Ok(Self {
            version,
            read_depth,
            write_depth,
            devices: limit(devices, cfg.devices),
            ports: limit(ports, cfg.ports),
            lanes: p.get(Params::DATA_LANES) as u8,
        })
    }
}
/// Link and FIFO wait bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Link enable or stop.
    pub clock: Bound,
    /// Command FIFO progress.
    pub fifo: Bound,
    /// Special command completion.
    pub broadcast: Bound,
    /// Peripheral discovery or enumerator idle.
    pub enumerate: Bound,
    /// Channel preparation.
    pub prepare: Bound,
    /// Hardware control settle.
    pub gate: Duration,
    /// Link reset settle.
    pub reset: Duration,
    /// Delay before a peripheral write.
    pub write_setup: Duration,
    /// Delay after a peripheral write.
    pub write_hold: Duration,
    /// Delay before a read.
    pub read_setup: Duration,
    /// Delay after issuing a read.
    pub read_hold: Duration,
    /// Read tag recovery delay.
    pub retry: Duration,
    /// Fixed broadcast delay for version 1.3.
    pub legacy: Duration,
    /// Wait for clock release on an input frequency change.
    pub release: Duration,
}

impl Timeouts {
    /// Linux's FIFO and clock status polling and broadcast deadline.
    /// Bound peripheral discovery and the optional preparation handshake.
    pub const LINUX: Self = Self {
        clock: Bound::new(ms(50), us(500)),
        fifo: Bound::new(ms(15), us(500)),
        broadcast: Bound::new(ms(200), us(500)),
        enumerate: Bound::new(ms(500), us(500)),
        prepare: Bound::new(ms(100), us(500)),
        gate: us(500),
        reset: us(100),
        write_setup: us(500),
        write_hold: us(150),
        read_setup: us(100),
        read_hold: us(250),
        retry: us(500),
        legacy: ms(10),
        release: ms(10),
    };
}
/// Link retry limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Command reissues by the controller.
    pub hardware: u8,
    /// Read responses to retry after a tag mismatch.
    pub tags: u8,
}

impl Retries {
    /// Linux hardware retry setting and MAX_FIFO_RD_FAIL_RETRY.
    pub const LINUX: Self = Self {
        hardware: 3,
        tags: 3,
    };
}
/// Link topology limits and hardware integration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// External manager clock.
    pub clock: Clock,
    /// Command interface.
    pub cpu: Cpu,
    /// Maximum enumerated device number.
    pub devices: u8,
    /// Maximum manager port number.
    pub ports: u8,
    /// Generate the frame synchronization in the manager, as the
    /// Bluetooth link does. The bus reset of the start is left out.
    pub self_sync: bool,
    /// Issue implementation-defined clock divider writes.
    pub div2: bool,
    /// All peers support clock stop mode zero.
    pub mode_zero: bool,
    /// Polling bounds and settle times.
    pub timeouts: Timeouts,
    /// Command retries.
    pub retries: Retries,
}

impl Config {
    /// Linux's default enumeration limits. Set mode zero only for a
    /// compatible set of peripherals.
    pub const fn new(clock: Clock, cpu: Cpu) -> Self {
        Self {
            clock,
            cpu,
            devices: 6,
            ports: 8,
            self_sync: false,
            div2: true,
            mode_zero: false,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
    fn check(self) -> Result<()> {
        if self.devices == 0
            || self.devices > wire::DEVICES
            || self.ports == 0
            || self.ports > self.cpu.ports()
            || self.retries.hardware > 15
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(())
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Hardware untouched.
    Attached,
    /// Clock and capability setup.
    Handoff,
    /// Ready to enable.
    Ready,
    /// Hardware resetting.
    Reset,
    /// Automatic enumeration starting.
    Starting,
    /// Link active.
    Running,
    /// Updating a bank or clock state.
    Changing,
    /// Clock stop mode zero.
    Sleeping,
    /// Manager disabled.
    Stopped,
    /// Power domain lost, all prior identities and assignments invalid.
    Offline,
    /// Reset and rebind required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Handoff => Handoff,
        Ready => Configured,
        Reset => Reset,
        Starting => Handoff,
        Running => Running,
        Changing => Handoff,
        Sleeping => Stopped,
        Offline => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// One manager with room for N simultaneous peripheral ports.
pub struct Controller<M, const N: usize> {
    pub(crate) io: M,
    gate: Option<M>,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    detected: Option<Detected>,
    pub(crate) assignments: crate::assignment::Assignments,
    pub(crate) rtag: u8,
    pub(crate) wtag: u8,
    pub(crate) pending: bool,
    pub(crate) status: u32,
    pub(crate) bank: Bank,
    pub(crate) live: [Option<Active>; N],
    pub(crate) words: [Option<u8>; 14],
    pub(crate) pcm: u16,
    pub(crate) broadcast: bool,
    pub(crate) managers: u16,
}
impl<M: Mmio, const N: usize> Controller<M, N> {
    /// Attach an AHB window and an optional independent HCTL window.
    /// No register accesses until handoff.
    pub fn new(io: M, gate: Option<M>, cfg: Config) -> Result<Self> {
        cfg.check()?;
        if N == 0 {
            return Err(Error::Invalid(Invalid::Slots));
        }
        Ok(Self {
            io,
            gate,
            cfg,
            state: State::Attached,
            detected: None,
            assignments: crate::assignment::Assignments::new(),
            rtag: 0,
            wtag: 0,
            pending: false,
            status: 0,
            bank: Bank::Zero,
            live: [None; N],
            words: [None; 14],
            pcm: 0,
            managers: 0,
            broadcast: false,
        })
    }
    /// Integration parameters.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Discovered capabilities.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last successfully started enumeration on this controller. Retained
    /// across clock stop mode zero. Discard outstanding bindings when
    /// replacing the controller, even if the new generation compares equal.
    pub const fn generation(&self) -> u64 {
        self.assignments.enumeration()
    }
    /// Has a control transfer been interrupted?
    pub const fn pending(&self) -> bool {
        self.pending
    }
    /// Data port bank at the last successful switch.
    pub const fn bank(&self) -> Bank {
        self.bank
    }
    /// Mask of active manager ports, bit zero for port one.
    pub const fn active(&self) -> u16 {
        self.managers
    }
    pub(crate) fn caps(&self) -> Result<Detected> {
        if self.state == State::Offline {
            return Err(Error::Gone);
        }
        self.detected.ok_or(STATE)
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.state == State::Offline {
            return Err(Error::Gone);
        }
        if self.pending || self.state != State::Running {
            return Err(STATE);
        }
        Ok(())
    }
    pub(crate) fn get<T: Access + Register>(&self, reg: Reg<T>) -> Result<T> {
        let value = self.io.read(reg);
        if value.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(value)
    }
    pub(crate) fn finish<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        result: Result<()>,
        state: State,
    ) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if result.is_ok() { state } else { State::Failed },
        );
        result
    }
    // linux: swrm_master_init and the retaining branch of
    // swrm_runtime_resume. HCTL may have reverted to hardware control
    // while the external clock was off.
    async fn claim_gate<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        if self.caps()?.version.info().link
            && let Some(gate) = &self.gate
        {
            let old = gate.read(regs::HCTL);
            if old == u32::MAX {
                return Err(Error::Gone);
            }
            gate.write(regs::HCTL, old & !2);
            delay(h, self.cfg.timeouts.gate).await;
            match gate.read(regs::HCTL) {
                u32::MAX => return Err(Error::Gone),
                v if v & 2 != 0 => return Err(Error::Device(Fault::Clock)),
                _ => {}
            }
        }
        Ok(())
    }
    /// Discover revision and FIFO capacities and enable the clock
    /// gate where one is present.
    pub async fn handoff<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Handoff);
        let result = async {
            let v = self.get(regs::COMP_HW_VERSION)?;
            let caps = Detected::from_raw(v, self.get(regs::COMP_PARAMS)?, self.cfg)?;
            self.detected = Some(caps);
            self.claim_gate(h).await
        }
        .await;
        self.finish(h, result, State::Ready)
    }
    async fn link<H: Sleep + Diag + ?Sized>(&self, h: &H, active: bool) -> Result<()> {
        let flags = self.caps()?.version.info();
        if flags.link {
            wait::bit(
                h,
                Wait::Clock,
                &self.io,
                if flags.environment {
                    regs::EE1_LINK_STATUS
                } else {
                    regs::COMP_STATUS
                },
                Field::bit(0),
                active,
                self.cfg.timeouts.clock,
            )
            .await?;
        } else {
            self.get(regs::COMP_HW_VERSION)?;
        }
        Ok(())
    }
    /// Force a link reset. Mute paths first. Re-enumerate all devices
    /// and restore peripheral configuration before restarting streams.
    pub async fn reset<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.detected.is_none()
            || matches!(
                self.state,
                State::Stopped
                    | State::Attached
                    | State::Handoff
                    | State::Failed
                    | State::Sleeping
                    | State::Changing
            )
        {
            self.handoff_again(h).await?;
        }
        enter(h, &mut self.state, State::Reset);
        let result = async {
            self.get(regs::COMP_HW_VERSION)?;
            self.enable_irqs(0);
            self.io.write(regs::COMP_SW_RESET, 1);
            self.io.write(regs::COMP_SW_RESET, 1);
            let flags = self.caps()?.version.info();
            if flags.environment {
                self.settle(h, Wait::Reset, regs::COMP_SW_RESET, Field::range(0, 32))
                    .await?;
            }
            if flags.bus_reset && !self.cfg.self_sync {
                self.io.write(regs::MCP_BUS_CTRL, 1);
            }
            delay(h, self.cfg.timeouts.reset).await;
            self.get(regs::COMP_HW_VERSION)?;
            self.clear_live();
            Ok(())
        }
        .await;
        self.finish(h, result, State::Ready)
    }
    async fn handoff_again<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        enter(h, &mut self.state, State::Attached);
        self.handoff(h).await
    }
    /// Forget volatile state without touching the registers. Call on LPASS
    /// subsystem loss after masking and synchronizing the interrupt handler.
    /// Keep the detached handle retired and discard all peripheral numbers,
    /// port routes and pending work, even for a device with an unchanged ID.
    /// After the domain and clocks return, call [`Self::start`] to reclaim the
    /// gate and reset the link before discovering and restoring peripherals.
    ///
    /// linux: swr-mstr-ctrl.c SWR_DEVICE_SSR_DOWN / SWR_DEVICE_SSR_UP.
    pub fn offline<H: Diag + ?Sized>(&mut self, h: &H) {
        self.clear_live();
        self.detected = None;
        enter(h, &mut self.state, State::Offline);
    }
    fn clear_live(&mut self) {
        self.pending = false;
        self.broadcast = false;
        self.status = 0;
        self.bank = Bank::Zero;
        self.rtag = 0;
        self.wtag = 0;
        self.managers = 0;
        self.pcm = 0;
        self.words.fill(None);
        self.live.fill(None);
    }
    async fn settle<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        what: Wait,
        reg: Reg<u32>,
        field: Field<u32>,
    ) -> Result<()> {
        wait::field(h, what, &self.io, reg, field, 0, self.cfg.timeouts.clock).await?;
        Ok(())
    }
    /// Start the link of a revision before 2.0.
    async fn start_link<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        self.io.write(regs::MCP_BUS_CTRL, 2);
        self.io.write(regs::COMP_CFG, 2);
        self.clear_irqs(u32::MAX);
        self.enable_irqs(self.cfg.cpu.irq_mask());
        self.io.write(regs::COMP_CFG, 3);
        self.link(h, true).await
    }
    /// Revision 2.x starts the link twice. Enumeration and interrupts stay
    /// off while a bus reset and a clock stop bring all peripherals to a
    /// known state.
    async fn start_environment<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.io.write(regs::LINK_MANAGER_EE, 1);
        if self.cfg.self_sync {
            self.io.write(regs::SELF_GENERATE_FRAME_SYNC, 1);
        }
        self.io.write(regs::COMP_CFG, 2);
        self.clear_irqs(u32::MAX);
        self.enable_irqs(0);
        self.io.write(regs::COMP_FEATURE_CFG, 0x140e);
        self.io.write(regs::COMP_CFG, 3);
        self.io.write(regs::EE1_CLK_CTRL, 1);
        self.link(h, true).await?;
        self.io.write(regs::MCP_BUS_CTRL, 1);
        self.settle(h, Wait::Reset, regs::COMP_STATUS, Field::bit(1))
            .await?;
        self.stop_clock(h).await?;
        self.link(h, false).await?;
        self.io.write(regs::ENUMERATOR_CFG, 1);
        self.io.write(regs::COMP_FEATURE_CFG, 0x40e);
        self.clear_irqs(self.cfg.cpu.done() | regs::IGNORED);
        self.enable_irqs(self.cfg.cpu.irq_mask());
        self.io.write(regs::EE1_CLK_CTRL, 1);
        self.link(h, true).await
    }
    async fn initialize<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let flags = self.caps()?.version.info();
        let clock = self.cfg.clock;
        let control = clock.control(clock as u32, clock.shape(0)?, regs::FrameControl(0))?;
        let old = self.get(regs::MCP_CFG)?;
        self.io.write(regs::frame(Bank::Zero), control);
        self.io
            .write(regs::ENUMERATOR_CFG, u32::from(!flags.environment));
        self.io
            .write(regs::MCP_CFG, (old & !0x003e_0002) | (0x1f << 17));
        self.io
            .write(regs::CMD_FIFO_CFG, u32::from(self.cfg.retries.hardware));
        if flags.environment {
            self.start_environment(h).await?;
        } else {
            self.start_link(h).await?;
        }
        if flags.continuation {
            let val = self.get(regs::CMD_FIFO_CFG)?;
            self.io.write(regs::CMD_FIFO_CFG, val | 1 << 31);
        }
        delay(h, self.cfg.timeouts.reset).await;
        if self.get(regs::MCP_STATUS)? & 1 != 0 {
            return Err(Error::Device(Fault::Link));
        }
        self.clear_live();
        Ok(())
    }
    /// Start automatic enumeration. Device availability is separate.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if matches!(self.state, State::Stopped | State::Offline) {
            self.reset(h).await?;
        } else if self.state == State::Attached {
            self.handoff(h).await?;
        }
        if self.state != State::Ready {
            return Err(STATE);
        }
        let generation = self.assignments.successor()?;
        enter(h, &mut self.state, State::Starting);
        let result = self.initialize(h).await;
        self.finish(h, result, State::Running)?;
        self.assignments.reset(generation);
        Ok(())
    }
    /// Enter clock stop mode zero after the final data port is idle.
    /// The caller controls the external clocks and wake interrupt.
    pub async fn suspend<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.running()?;
        if !self.cfg.mode_zero {
            return Err(Error::Unsupported(Unsupported::Mode));
        }
        if self.active() != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        enter(h, &mut self.state, State::Changing);
        let result = async {
            self.enable_irqs(self.cfg.cpu.irq_mask() & !regs::CLASH);
            self.special(h, wire::CONTROL, wire::CLOCK_STOP).await?;
            delay(h, self.cfg.timeouts.reset).await;
            self.link(h, false).await
        }
        .await;
        self.finish(h, result, State::Sleeping)
    }
    /// Resume a retained link after external clocks have stabilized.
    pub async fn resume<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Sleeping {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Changing);
        let result = async {
            self.claim_gate(h).await?;
            if self.caps()?.version.environment() {
                self.io.write(regs::EE1_CLK_CTRL, 1);
            } else {
                self.io.write(regs::MCP_BUS_CTRL, 2);
            }
            self.clear_irqs(regs::CLASH);
            self.enable_irqs(self.cfg.cpu.irq_mask());
            delay(h, self.cfg.timeouts.reset).await;
            self.link(h, true).await
        }
        .await;
        self.finish(h, result, State::Running)
    }
    /// Quiesce an idle link before power-off.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Sleeping {
            self.resume(h).await?;
        }
        self.running()?;
        if self.active() != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let old = self.get(regs::MCP_CFG)?;
        enter(h, &mut self.state, State::Changing);
        self.io.write(regs::MCP_CFG, old | 2);
        self.enable_irqs(0);
        self.io.write(regs::COMP_CFG, 0);
        self.io.write(regs::ENUMERATOR_CFG, 0);
        let result = self.link(h, false).await;
        self.finish(h, result, State::Stopped)
    }
    /// Recover by resetting both FIFOs and the link, then re-enumerating.
    pub async fn recover<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.reset(h).await?;
        self.start(h).await
    }
}
