//! Titan 1080 with CPAS 1.0, the camera subsystem of SM8850. Linux
//! `cpastop_v1080_100.h` and `cam_cpastop_hw.c`.
//!
//! This generation splits the camera NoC. The real-time NoC carries the
//! front ends and their command dispatchers, the other one the offline
//! engines, JPEG and the ICPs. A third, PDX, has a Q-channel and nothing
//! else to program. Each NoC has its own interrupt line, sideband manager
//! and error sources, and each needs its own power handshake.
//!
//! The register map and the interrupt policy differ enough from the older
//! [`crate::Controller`] that this module has its own. It reuses
//! [`State`], [`SlaveFault`], the vocabulary of errors and the whole of
//! [`crate::vote`] and [`crate::publish`].
use crate::{Error, Fault, Invalid, Result, SlaveFault, State, Unsupported, Wait};
use hw::{
    Bound, Diag, Field, Mmio, Reg, Sleep, Waited,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// `CAM_CPAS_CAMERA_VERSION_1080`.
pub const CAMERA_VERSION: u32 = 0x000a_0800;
/// CPAS 1.0.0, `CAM_CPAS_VERSION_100`.
pub const CPAS_VERSION: u32 = 0x1000_0000;

/// Registers, relative to the `cam_cpas_top`, `cam_camnoc_rt` and
/// `cam_camnoc_nrt` windows.
pub mod regs {
    hw::regs! {
        /// Identity and Q-channels, window `cam_cpas_top`.
        pub map TOP {
            /// Camera family revision.
            CAMERA: u32 = 0x000, unordered;
            /// CPAS revision.
            CPAS: u32 = 0x004, unordered;
            /// First capability word.
            CAPABILITIES: u32 = 0x008, unordered;
            /// Second capability word.
            CAPABILITIES1: u32 = 0x0dc, unordered;
            /// Power collapse request of the IPE in bit 0.
            IPE_POWER: u32 = 0x040, unordered;
            /// Real-time NoC quiescence request by writing zero.
            RT_CTRL: u32 = 0x0ec, unordered;
            /// Real-time NoC QACCEPTN in bit 0.
            RT_STATUS: u32 = 0x0f0, unordered;
            /// Offline NoC quiescence request.
            NRT_CTRL: u32 = 0x0f4, unordered;
            /// Offline NoC QACCEPTN in bit 0.
            NRT_STATUS: u32 = 0x0f8, unordered;
            /// Power collapse request of the OFE in bit 0.
            OFE_POWER: u32 = 0x100, unordered;
            /// PDX QACCEPTN in bit 0.
            PDX_STATUS: u32 = 0x12c, unordered;
            /// PDX quiescence request.
            PDX_CTRL: u32 = 0x130, unordered;
        }
    }
    hw::regs! {
        /// Common part of both NoCs. Interface units and codec error
        /// registers are in [`Port`](super::Port) and [`Source`](super::Source).
        pub map NOC {
            /// Slave error logger control.
            ERR_CTL: u32 = 0x008, unordered;
            /// Slave error valid.
            ERR_VALID: u32 = 0x010, unordered;
            /// Release the captured error.
            ERR_CLEAR: u32 = 0x018, unordered;
            /// Four low and high pairs.
            ERR_LOG: u32 = 0x020, array(8,4), unordered;
            /// Armed sideband inputs.
            SBM_ENABLE: u32 = 0x240, unordered;
            /// Pending sideband inputs.
            SBM_STATUS: u32 = 0x248, unordered;
            /// Sideband acknowledgment.
            SBM_CLEAR: u32 = 0x280, unordered;
            /// Interface units and codec error registers.
            UNITS: u32 = 0x2c00, region, unordered;
            /// Divider of the dynamic clock, offline NoC only.
            DCD_DIV: u32 = 0x7c08, unordered;
            /// Address translator of ICP1: enable, offline NoC only.
            XLATE_ENABLE: u32 = 0x8088, unordered;
            /// Offset of the first window.
            XLATE_OFFSET0: u32 = 0x8098, unordered;
            /// Base and offset of the three further windows.
            XLATE_WINDOW: u32 = 0x80a0, array(6,8), unordered;
        }
    }
}
use regs as r;

/// The two NoCs with registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Noc {
    /// `cam_camnoc_rt`.
    RealTime,
    /// `cam_camnoc_nrt`.
    Offline,
}
impl Noc {
    /// Programming order.
    pub const ALL: [Self; 2] = [Self::RealTime, Self::Offline];
    /// Error sources, `cam_cpas_v1080_100_irq_err_{rt,nrt}`. The test
    /// interrupts and the AHB timeout are disabled there and stay so.
    #[must_use]
    pub const fn sources(self) -> &'static [Source] {
        match self {
            Self::RealTime => &[Source::RtSlave, Source::TfeEncode0, Source::TfeEncode1],
            Self::Offline => &[
                Source::NrtSlave,
                Source::IpeEncode,
                Source::OfeEncode,
                Source::OfeDecode,
                Source::Ipe1Decode,
                Source::Ipe0Decode,
            ],
        }
    }
    /// `irq_sbm_{rt,nrt}.sbm_enable`. The offline value includes the AHB
    /// timeout input although its source is off.
    #[must_use]
    pub const fn sideband(self) -> u32 {
        match self {
            Self::RealTime => 0x07,
            Self::Offline => 0x7f,
        }
    }
    const fn sideband_clear(self) -> u32 {
        match self {
            Self::RealTime => 0,
            Self::Offline => 1,
        }
    }
}

/// Error sources with a sideband input.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// Slave error on the real-time NoC.
    RtSlave,
    /// Front-end UBWC encoder.
    TfeEncode0,
    /// Second front-end UBWC encoder.
    TfeEncode1,
    /// Slave error on the offline NoC.
    NrtSlave,
    /// IPE UBWC encoder.
    IpeEncode,
    /// OFE UBWC encoder.
    OfeEncode,
    /// OFE UBWC decoder.
    OfeDecode,
    /// Second IPE UBWC decoder.
    Ipe1Decode,
    /// First IPE UBWC decoder.
    Ipe0Decode,
}
/// Registers of one [`Source`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Row {
    /// Sideband bit, `sbm_port`.
    pub input: u32,
    /// Status register offset.
    pub status: usize,
    /// Clear register offset.
    pub clear: usize,
    /// Value for the clear register.
    pub clear_value: u32,
    /// Enable register offset.
    pub enable: usize,
    /// Value for the enable register.
    pub enable_value: u32,
}
impl Source {
    /// Register row, `struct cam_camnoc_irq_err`.
    #[must_use]
    pub const fn row(self) -> Row {
        let (input, status, enable_value, clear_value) = match self {
            Self::RtSlave | Self::NrtSlave => {
                return Row {
                    input: 1,
                    status: r::ERR_VALID.offset,
                    clear: r::ERR_CLEAR.offset,
                    clear_value: 1,
                    enable: r::ERR_CTL.offset,
                    enable_value: 1,
                };
            }
            Self::TfeEncode0 => (0x02, 0x2d90, 0x0f, 1),
            Self::TfeEncode1 => (0x04, 0x2f90, 0x0f, 1),
            Self::IpeEncode => (0x02, 0x5990, 0x0f, 1),
            Self::OfeEncode => (0x04, 0x6390, 0x0f, 1),
            Self::OfeDecode => (0x08, 0x6510, 0xff, 1),
            Self::Ipe1Decode => (0x10, 0x6b10, 0xff, 0xff),
            Self::Ipe0Decode => (0x20, 0x6d10, 0xff, 1),
        };
        Row {
            input,
            status,
            clear: status + 8,
            clear_value,
            enable: status + 0x10,
            enable_value,
        }
    }
    /// Whether the status word is the slave error logger.
    #[must_use]
    pub const fn is_slave(self) -> bool {
        matches!(self, Self::RtSlave | Self::NrtSlave)
    }
}

/// Network interface units in table order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Port {
    /// RT0: full, DS16, RDI, raw and PDAF outputs of the front ends.
    TfeFull,
    /// RT1: DS, PDAF and FD outputs, and the lite front ends.
    TfeLinear,
    /// RT2: PDAF and statistics.
    TfeStats,
    /// RT3: real-time command dispatchers.
    RtCdm,
    /// NRT0.
    IpeWrite1,
    /// NRT1.
    IpeWrite0,
    /// NRT2: OFE linear writes and CRE writes.
    OfeLinear,
    /// NRT3.
    OfeUbwc,
    /// NRT4.
    OfeRead,
    /// NRT5.
    CreRead,
    /// NRT6: JPEG encoder and DMA, both directions.
    Jpeg,
    /// NRT7.
    IpeRead1,
    /// NRT8.
    IpeRead0,
    /// NRT9: command dispatchers of IPE and OFE.
    OfflineCdm,
}
/// Static arbitration of one [`Port`]. `None` leaves the reset value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Qos {
    /// Sixteen priority nibbles.
    pub priority: Option<u64>,
    /// Urgency word.
    pub urgency: u32,
    /// Danger and safe tables.
    pub thresholds: Option<(u32, u32)>,
    /// Shaping bytes of the QoS generator, which is then switched on.
    pub shaping: Option<u64>,
}
impl Port {
    /// Table order, real-time NoC first.
    pub const ALL: [Self; 14] = [
        Self::TfeFull,
        Self::TfeLinear,
        Self::TfeStats,
        Self::RtCdm,
        Self::IpeWrite1,
        Self::IpeWrite0,
        Self::OfeLinear,
        Self::OfeUbwc,
        Self::OfeRead,
        Self::CreRead,
        Self::Jpeg,
        Self::IpeRead1,
        Self::IpeRead0,
        Self::OfflineCdm,
    ];
    /// The front-end write ports that Linux `enable-smart-qos` retunes.
    pub const SMART: [Self; 3] = [Self::TfeFull, Self::TfeLinear, Self::TfeStats];
    /// The NoC of this unit.
    #[must_use]
    pub const fn noc(self) -> Noc {
        if (self as u8) < 4 {
            Noc::RealTime
        } else {
            Noc::Offline
        }
    }
    /// Offset of the unit's registers.
    #[must_use]
    pub const fn base(self) -> usize {
        match self {
            Self::TfeFull => 0x2c00,
            Self::TfeLinear => 0x2e00,
            Self::TfeStats => 0x3000,
            Self::RtCdm => 0x3200,
            Self::IpeWrite1 => 0x5600,
            Self::IpeWrite0 => 0x5800,
            Self::OfeLinear => 0x6000,
            Self::OfeUbwc => 0x6200,
            Self::OfeRead => 0x6400,
            Self::CreRead => 0x6600,
            Self::Jpeg => 0x6800,
            Self::IpeRead1 => 0x6a00,
            Self::IpeRead0 => 0x6c00,
            Self::OfflineCdm => 0x6e00,
        }
    }
    /// QoS generator control for the two ports that use one.
    const fn generator(self) -> Option<usize> {
        match self {
            Self::CreRead => Some(0x4a88),
            Self::Jpeg => Some(0x4b08),
            _ => None,
        }
    }
    /// `cam_cpas_v1080_100_camnoc_{rt,nrt}_niu`.
    #[must_use]
    pub const fn qos(self) -> Qos {
        let mut q = Qos {
            priority: None,
            urgency: 3,
            thresholds: None,
            shaping: None,
        };
        let (priority, urgency) = match self {
            Self::TfeFull => (0x6666_6666_6665_5554, 0x1e40),
            Self::TfeLinear => (0x6666_6665_5554_4444, 0x1c40),
            Self::TfeStats => (0x6666_6644_4444_4444, 0x1c40),
            Self::IpeWrite1 | Self::IpeWrite0 | Self::OfeLinear | Self::OfeUbwc => {
                q.urgency = 0x30;
                return q;
            }
            Self::CreRead => {
                q.shaping = Some(0x1414_1414_1414_1414);
                return q;
            }
            Self::Jpeg => {
                q.urgency = 0x22;
                q.shaping = Some(0x1010_1010_1010_1010);
                return q;
            }
            _ => return q,
        };
        q.priority = Some(priority);
        q.urgency = urgency;
        q.thresholds = Some((0xffff_ff00, 0xf));
        q
    }
}

/// Raw register at an offset from the tables above.
#[inline]
const fn at(offset: usize) -> Reg<u32> {
    Reg::new(offset)
}
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    Error::live(m.read(r))
}
#[inline]
fn write_priority(m: &impl Mmio, p: Port, lut: u64) {
    m.write(at(p.base() + 0x30), lut as u32);
    m.write(at(p.base() + 0x34), (lut >> 32) as u32);
}
fn program(m: &impl Mmio, p: Port, q: Qos) {
    if let Some(lut) = q.priority {
        write_priority(m, p, lut);
    }
    m.write(at(p.base() + 0x38), q.urgency);
    if let Some((danger, safe)) = q.thresholds {
        m.write(at(p.base() + 0x40), danger);
        m.write(at(p.base() + 0x48), safe);
    }
    if let (Some(ctl), Some(shaping)) = (p.generator(), q.shaping) {
        m.write(at(ctl), 2);
        m.write(at(ctl + 0x18), shaping as u32);
        m.write(at(ctl + 0x1c), (shaping >> 32) as u32);
    }
}

/// Captured errors of one NoC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// Interrupt line.
    pub noc: Noc,
    /// Sideband status, of the armed inputs only.
    pub status: u32,
    /// Slave error logger, sideband input 0.
    pub slave: Option<SlaveFault>,
    codes: [u32; 6],
}
impl Irq {
    /// Status word of a UBWC codec that reported an error. The clients
    /// interpret it: the kernel only prints it.
    #[must_use]
    pub fn codec(&self, source: Source) -> Option<u32> {
        let index = self.noc.sources().iter().position(|s| *s == source)?;
        (!source.is_slave() && self.status & source.row().input != 0).then(|| self.codes[index])
    }
    /// Nothing pending.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.status == 0
    }
}

/// Acknowledge one NoC in its interrupt handler.
#[derive(Debug, Clone)]
pub struct IrqHandle<N> {
    regs: N,
    noc: Noc,
}
impl<N: Mmio> IrqHandle<N> {
    /// Capture and acknowledge. The sources that fired stay masked until
    /// the next [`Controller::start`], as in Linux
    /// `cam_cpastop_handle_camnoc_irqs`, so a broken client cannot flood
    /// the line.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.regs, self.noc)
    }
}

/// Linux clears before it reads the logger. The capture comes first here,
/// because clearing releases the record.
fn take(m: &impl Mmio, noc: Noc) -> Result<Irq> {
    let mut irq = Irq {
        noc,
        // Other inputs are up in normal operation and raise nothing.
        status: read(m, r::SBM_STATUS)? & noc.sideband(),
        slave: None,
        codes: [0; 6],
    };
    if irq.status == 0 {
        return Ok(irq);
    }
    let armed = read(m, r::SBM_ENABLE)?;
    let mut served = 0;
    for (code, source) in irq.codes.iter_mut().zip(noc.sources()) {
        let row = source.row();
        if irq.status & row.input == 0 {
            continue;
        }
        served |= row.input;
        if source.is_slave() {
            irq.slave = Some(SlaveFault {
                control: read(m, r::ERR_CTL)?,
                valid: read(m, r::ERR_VALID)? & 1 != 0,
                words: core::array::from_fn(|i| m.read(r::ERR_LOG.at(i, 4))),
            });
        } else {
            *code = read(m, at(row.status))?;
        }
    }
    // The logger words may be all ones, this one may not.
    read(m, r::SBM_ENABLE)?;
    m.write(r::SBM_CLEAR, noc.sideband_clear());
    for source in noc.sources() {
        let row = source.row();
        if served & row.input != 0 {
            m.write(at(row.clear), row.clear_value);
        }
    }
    m.write(r::SBM_ENABLE, armed & !served);
    Ok(irq)
}

/// Address translator of ICP1, `struct cam_cpas_addr_trans_data`. The
/// four windows start at zero and at the three bases.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Translation {
    /// Added to addresses of each window.
    pub offsets: [u32; 4],
    /// Start of the second to fourth window.
    pub bases: [u32; 3],
}

/// Offline engines whose power domain the ICP firmware may collapse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Engine {
    /// Image processing engine.
    Ipe,
    /// Offline front end.
    Ofe,
}

/// Handshake policy.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// One round of a Q-channel handshake.
    pub channel: Bound,
}
impl Config {
    /// `CAM_CPAS_POLL_QH_RETRY_CNT` probes 200 microseconds apart.
    pub const LINUX: Self = Self {
        channel: Bound::new(ms(1), us(200)),
    };
}

/// Capability words.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capabilities {
    /// `hw_caps_offsets` 0x8 and 0xdc, uninterpreted.
    pub words: [u32; 2],
}

const CHANNELS: [(Reg<u32>, Reg<u32>); 3] = [
    (r::RT_CTRL, r::RT_STATUS),
    (r::NRT_CTRL, r::NRT_STATUS),
    (r::PDX_CTRL, r::PDX_STATUS),
];

/// CPAS top and both NoCs of Titan 1080.
pub struct Controller<T, N> {
    top: T,
    nocs: [N; 2],
    cfg: Config,
    state: State,
    caps: Option<Capabilities>,
    faults: [u64; 2],
}
impl<T: Mmio, N: Mmio> Controller<T, N> {
    /// Attach the `cam_cpas_top`, `cam_camnoc_rt` and `cam_camnoc_nrt`
    /// windows. Touches nothing.
    pub fn new(top: T, rt: N, nrt: N, cfg: Config) -> Result<Self> {
        if cfg.channel.poll.is_zero() && !cfg.channel.limit.is_zero() {
            return Err(Invalid::Interval.into());
        }
        Ok(Self {
            top,
            nocs: [rt, nrt],
            cfg,
            state: State::Attached,
            caps: None,
            faults: [0; 2],
        })
    }
    /// Lifecycle stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Capability words of the last start.
    #[must_use]
    pub const fn capabilities(&self) -> Option<Capabilities> {
        self.caps
    }
    /// Interrupts with an error so far.
    #[must_use]
    pub const fn faults(&self, noc: Noc) -> u64 {
        self.faults[noc as usize]
    }
    /// Return the three mappings.
    pub fn into_inner(self) -> (T, [N; 2]) {
        (self.top, self.nocs)
    }
    /// Interrupt side of `cpas_camnoc_rt` or `cpas_camnoc_nrt`.
    #[must_use]
    pub fn irq_handle(&self, noc: Noc) -> IrqHandle<N>
    where
        N: Clone,
    {
        IrqHandle {
            regs: self.nocs[noc as usize].clone(),
            noc,
        }
    }
    fn running(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    fn lost<H: Diag + ?Sized>(&mut self, h: &H, e: Error, other: State) -> Error {
        let to = if e == Error::Gone { State::Gone } else { other };
        enter(h, &mut self.state, to);
        e
    }

    /// One handshake round over all channels. Linux goes through all of
    /// them before it reports the first failure, and so does this.
    async fn handshake<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        site: Wait,
        force: bool,
    ) -> Result<()> {
        let up = matches!(site, Wait::Active);
        let mut result = Ok(());
        for (ctrl, status) in CHANNELS {
            if force {
                self.top.write(ctrl, 1);
                if !up {
                    wait::delay(h, us(1)).await;
                }
            }
            if !up {
                self.top.write(ctrl, 0);
            }
            match wait::bit(
                h,
                site,
                &self.top,
                status,
                Field::bit(0),
                up,
                self.cfg.channel,
            )
            .await
            {
                Ok(_) => {}
                Err(Waited::Gone { .. }) => return Err(Error::Gone),
                Err(e) => result = result.and(Err(e.into())),
            }
        }
        result
    }
    async fn power_on<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.caps = None;
        let camera = read(&self.top, r::CAMERA)?;
        let cpas = read(&self.top, r::CPAS)?;
        if (camera, cpas) != (CAMERA_VERSION, CPAS_VERSION) {
            return Err(Unsupported::Version((u64::from(camera) << 32) | u64::from(cpas)).into());
        }
        let words = [
            self.top.read(r::CAPABILITIES),
            self.top.read(r::CAPABILITIES1),
        ];
        enter(h, &mut self.state, State::Starting);
        match self.handshake(h, Wait::Active, false).await {
            Err(Error::Gone) => return Err(Error::Gone),
            Err(_) => self.handshake(h, Wait::Active, true).await?,
            Ok(()) => {}
        }
        self.caps = Some(Capabilities { words });
        for noc in Noc::ALL {
            let m = &self.nocs[noc as usize];
            m.write(r::SBM_CLEAR, noc.sideband_clear());
            for source in noc.sources() {
                let row = source.row();
                m.write(at(row.clear), row.clear_value);
                m.write(at(row.enable), row.enable_value);
            }
            m.write(r::SBM_ENABLE, noc.sideband());
        }
        for p in Port::ALL {
            program(&self.nocs[p.noc() as usize], p, p.qos());
        }
        self.nocs[Noc::Offline as usize].write(r::DCD_DIV, 4);
        for noc in Noc::ALL {
            let v = read(&self.nocs[noc as usize], r::SBM_ENABLE)?;
            if v & noc.sideband() != noc.sideband() {
                self.mask();
                return Err(Fault::Config(v).into());
            }
        }
        Ok(())
    }
    fn mask(&self) {
        for m in &self.nocs {
            m.write(r::SBM_ENABLE, 0);
        }
    }
    /// Check the revision, wait for the three Q-channels, arm the error
    /// sources and set the static arbitration. Clocks, power domain and
    /// the first bandwidth votes come before.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Running | State::Quiescing => return Err(Invalid::State.into()),
            _ => {}
        }
        if let Err(e) = self.power_on(h).await {
            return Err(self.lost(h, e, State::Failed));
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Mask the interrupts and quiesce the three NoCs, with a second
    /// forced round as in Linux `cam_cpas_hw_stop`. Keep clocks and power
    /// until this succeeds. It may be repeated after a failure or a
    /// dropped future. Synchronize both interrupt lines first.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.caps.is_none() || self.state == State::Stopped {
            enter(h, &mut self.state, State::Stopped);
            return Ok(());
        }
        enter(h, &mut self.state, State::Quiescing);
        self.mask();
        let mut result = self.handshake(h, Wait::Idle, false).await;
        if !matches!(result, Ok(()) | Err(Error::Gone)) {
            result = self.handshake(h, Wait::Idle, true).await;
        }
        if let Err(e) = result {
            return Err(self.lost(h, e, State::Quiescing));
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }

    /// Replace the priority table of a port with static priorities.
    /// [`SmartQos`] computes the tables of the front-end write ports.
    pub fn set_priority(&self, port: Port, lut: u64) -> Result<()> {
        self.running()?;
        if port.qos().priority.is_none() {
            return Err(Invalid::Port.into());
        }
        write_priority(&self.nocs[port.noc() as usize], port, lut);
        Ok(())
    }
    /// Set or drop the address translation of ICP1 before it boots. Linux
    /// `cam_cpas_hw_set_addr_trans`.
    pub fn translate_icp1(&self, map: Option<Translation>) -> Result<()> {
        self.running()?;
        let m = &self.nocs[Noc::Offline as usize];
        m.write(r::XLATE_ENABLE, u32::from(map.is_some()));
        if let Some(t) = map {
            m.write(r::XLATE_OFFSET0, t.offsets[0]);
            for (i, (base, offset)) in t.bases.iter().zip(&t.offsets[1..]).enumerate() {
                m.write(r::XLATE_WINDOW.at(2 * i, 8), *base);
                m.write(r::XLATE_WINDOW.at(2 * i + 1, 8), *offset);
            }
        }
        Ok(())
    }
    /// Request or withdraw the power collapse of an engine. Linux
    /// `cam_ipe_handle_pc()` and `cam_ofe_handle_pc()` do this before they
    /// hand the power domain to its hardware control, and undo it before
    /// they take the domain back. The domain itself is the caller's.
    pub fn collapse(&self, engine: Engine, off: bool) -> Result<()> {
        self.running()?;
        let reg = match engine {
            Engine::Ipe => r::IPE_POWER,
            Engine::Ofe => r::OFE_POWER,
        };
        if (read(&self.top, reg)? & 1 != 0) != off {
            self.top.write(reg, u32::from(off));
        }
        Ok(())
    }
    /// Account for a captured interrupt.
    #[inline]
    pub fn on_irq<H: Diag + ?Sized>(&mut self, h: &H, snapshot: Result<Irq>) -> Result<Irq> {
        self.running()?;
        let irq = snapshot.map_err(|e| self.lost(h, e, State::Running))?;
        if !irq.is_empty() {
            let n = &mut self.faults[irq.noc as usize];
            *n = n.saturating_add(1);
        }
        Ok(irq)
    }
    /// Poll one NoC on the owner.
    #[inline]
    pub fn poll<H: Diag + ?Sized>(&mut self, h: &H, noc: Noc) -> Result<Irq> {
        self.running()?;
        let snapshot = take(&self.nocs[noc as usize], noc);
        self.on_irq(h, snapshot)
    }
}

/// Bandwidth-driven priority tables of the front-end write ports. Linux
/// `cam_cpas_calculate_smart_qos`. The numbers are device tree
/// properties of the CPAS node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SmartQos {
    /// `niu-size` of [`Port::SMART`].
    pub sizes: [u16; 3],
    /// `rt-wr-priority-min`.
    pub min: u8,
    /// `rt-wr-priority-max`.
    pub max: u8,
    /// `rt-wr-priority-clamp`.
    pub clamp: u8,
    /// `rt-wr-slope-factor` in percent.
    pub slope: u8,
    /// `rt-wr-leaststressed-clamp-threshold`, a table position.
    pub least: u8,
    /// `rt-wr-moststressed-clamp-threshold`, a table position.
    pub most: u8,
    /// `rt-wr-highstress-indicator-threshold` in percent.
    pub high: u8,
    /// `rt-wr-lowstress-indicator-threshold` in percent.
    pub low: u8,
    /// `rt-wr-bw-ratio-scale-factor`.
    pub scale: u8,
}
impl SmartQos {
    /// Properties of the OnePlus 15's `qcom,cam-cpas@900B000`.
    pub const ONEPLUS_15: Self = Self {
        sizes: [0xce, 0x61, 0x83],
        min: 4,
        max: 5,
        clamp: 6,
        slope: 0x46,
        least: 10,
        most: 6,
        high: 50,
        low: 0,
        scale: 1,
    };
    /// Priority tables for the summed camera NoC rates of the three ports
    /// in bytes per second. `None` without traffic: the kernel then keeps
    /// the tables it has.
    pub fn tables(&self, rates: [u64; 3]) -> Result<Option<[u64; 3]>> {
        let nibbles = self.min <= self.max && self.max < 16 && self.clamp < 16;
        let places = self.most <= self.least && self.least < 16;
        if !nibbles || !places || self.low >= self.high || self.sizes.contains(&0) {
            return Err(Invalid::Table.into());
        }
        // `do_div` by the buffer size gives the load per kilobyte. A rate
        // the products below could not hold is not a rate.
        let mut load = [0u64; 3];
        for (l, (rate, size)) in load.iter_mut().zip(rates.iter().zip(self.sizes)) {
            *l = rate / u64::from(size);
            if *l >= 1 << 40 {
                return Err(Invalid::Overflow.into());
            }
        }
        let total: u64 = load.iter().sum();
        let peak = load[0].max(load[1]).max(load[2]);
        if peak == 0 {
            return Ok(None);
        }
        Ok(Some(load.map(|l| self.table(l, total, peak))))
    }
    fn table(&self, load: u64, total: u64, peak: u64) -> u64 {
        let first = if load * 100 > total * u64::from(self.high) {
            self.most
        } else {
            let ramp = u64::from(self.scale) * load * u64::from(self.least - self.most);
            let span = (total * u64::from(self.high - self.low) / 100).max(1);
            self.least.saturating_sub(rounded(ramp, span) as u8)
        };
        (0..16u8).fold(0, |lut, place| {
            let value = if place >= first {
                self.clamp
            } else if place == 0 {
                self.min
            } else {
                let step = u64::from(place) * load * u64::from(self.slope) / 100;
                self.max
                    .min(self.min.saturating_add(rounded(step, peak) as u8))
            };
            lut | u64::from(value) << (4 * place)
        })
    }
}
const fn rounded(value: u64, by: u64) -> u64 {
    value / by + (value % by * 2 >= by) as u64
}

#[cfg(kani)]
mod proofs {
    use super::*;
    /// Two ports never share a register and stay out of the common part.
    #[kani::proof]
    fn ports_are_disjoint() {
        let (a, b): (usize, usize) = (kani::any(), kani::any());
        kani::assume(a < Port::ALL.len() && b < Port::ALL.len() && a != b);
        let (p, q) = (Port::ALL[a], Port::ALL[b]);
        assert!(p.base() >= 0x2c00 && p.base() + 0x4c <= 0x10000);
        if p.noc() == q.noc() {
            assert!(p.base().abs_diff(q.base()) >= 0x200);
        }
        assert_eq!(p.generator().is_some(), p.qos().shaping.is_some());
        assert!(p.qos().thresholds.is_none() || p.qos().priority.is_some());
    }
    /// Every armed source has its own sideband input and registers.
    #[kani::proof]
    #[kani::unwind(8)]
    fn sources_are_disjoint() {
        let noc = if kani::any() {
            Noc::RealTime
        } else {
            Noc::Offline
        };
        let rows = noc.sources();
        let (a, b): (usize, usize) = (kani::any(), kani::any());
        kani::assume(a < rows.len() && b < rows.len() && a != b);
        let (x, y) = (rows[a].row(), rows[b].row());
        assert!(x.input.is_power_of_two() && x.input & noc.sideband() != 0);
        assert_eq!(x.input & y.input, 0);
        assert!(x.status != y.status && x.clear != y.clear && x.enable != y.enable);
        assert!(rows[a].is_slave() == (x.input == 1));
    }
}
