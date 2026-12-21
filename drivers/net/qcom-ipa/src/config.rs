//! Firmware bindings, resource reservations and timing policy.
//! linux: ipa_hardware_config_qsb, ipa_qtime_config, ipa_resource_config,
//! ipa_endpoint_config and ipa3_uc_send_cmd_64b_param.
use crate::{
    Invalid, Result,
    endpoint::{Direction, Endpoint, Mode},
    memory::{Detected, Layout},
    regs::{
        COMP_CFG, DST_RSRC_GRP_01_RSRC_TYPE, IDLE_INDICATION_CFG, QSB_MAX_READS, QSB_MAX_WRITES,
        QTIME_TIMESTAMP_CFG, SRC_RSRC_GRP_01_RSRC_TYPE, TIMERS_PULSE_GRAN_CFG,
        TIMERS_XO_CLK_DIV_CFG,
    },
};
use core::time::Duration;
use hw::{
    Bound, Mmio,
    time::{ms, us},
};
/// Time bounds and hardware settling intervals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Firmware readiness.
    pub handoff: Bound,
    /// Microcontroller command.
    pub command: Bound,
    /// Immediate command DMA.
    pub transfer: Bound,
    /// Tagged pipeline drain.
    pub pipeline: Bound,
    /// End aggregate.
    pub aggregate: Bound,
    /// QMI handshake.
    pub modem: Bound,
    /// Retrying a busy channel.
    pub empty: Duration,
    /// IPA_TAG_SLEEP_MIN_USEC before checking coalescing wake requests.
    pub retention: Duration,
    /// Panic notification hold.
    pub settle: Duration,
}

impl Timeouts {
    /// Linux QMI timeout, IPA_UC_POLL_SLEEP_USEC, IPA_SEND_DELAY and
    /// IPA_GSI_CHANNEL_EMPTY_SLEEP_MIN_USEC. Also caps the otherwise
    /// unbounded command and pipeline waits.
    pub const LINUX: Self = Self {
        handoff: Bound::new(ms(1000), us(100)),
        command: Bound::new(ms(1000), us(100)),
        transfer: Bound::new(ms(1000), us(50)),
        pipeline: Bound::new(ms(1000), us(50)),
        aggregate: Bound::new(ms(10), us(100)),
        modem: Bound::new(ms(60_000), ms(1)),
        empty: ms(1),
        settle: us(100),
        retention: ms(1),
    };
}
/// Transient failure policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Reissues after an explicit channel-not-empty response.
    pub empty: u8,
}

impl Retries {
    /// IPA_GSI_CHANNEL_EMPTY_MAX_RETRY includes the initial request.
    pub const LINUX: Self = Self { empty: 14 };
}
/// Per-master QSB limits.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Bus {
    /// Outstanding writes.
    pub writes: u8,
    /// Outstanding reads.
    pub reads: u8,
    /// Read beats.
    pub beats: u8,
}

impl Bus {
    /// Disable the optional second master.
    pub const OFF: Self = Self {
        writes: 0,
        reads: 0,
        beats: 0,
    };
}
/// Six-bit resource reservation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Limit {
    /// Minimum allocation.
    pub min: u8,
    /// Maximum allocation.
    pub max: u8,
}

impl Limit {
    /// Reserve exactly this many units.
    pub const fn fixed(units: u8) -> Self {
        Self {
            min: units,
            max: units,
        }
    }
    /// Encode one half register.
    pub const fn word(self) -> Option<u32> {
        if self.max >= 64 || self.min > self.max {
            None
        } else {
            Some((self.min as u32) | ((self.max as u32) << 8))
        }
    }
}
/// Three available groups per hardware resource.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Resources {
    /// Packet contexts, descriptor lists, descriptor buffers, HPS DMA and ACK entries.
    pub source: [[Limit; 3]; 5],
    /// Data sectors and DPS DMA.
    pub destination: [[Limit; 3]; 2],
}

impl Resources {
    fn validate(&self) -> Result<()> {
        if self
            .source
            .iter()
            .chain(&self.destination)
            .flatten()
            .any(|l| l.word().is_none())
        {
            return Err(Invalid::Resource.into());
        }
        Ok(())
    }
    fn write(&self, m: &impl Mmio) {
        for (sets, reg) in [
            (&self.source[..], SRC_RSRC_GRP_01_RSRC_TYPE),
            (&self.destination[..], DST_RSRC_GRP_01_RSRC_TYPE),
        ] {
            for (i, row) in sets.iter().enumerate() {
                let [x, y, z] = row.map(|v| v.word().unwrap_or_default());
                m.write(reg.at(i, 32), x | (y << 16));
                m.write(reg.at(i, 32).at(1, 4), z);
            }
        }
    }
}
/// Bus masters, clocks and resource limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fabric {
    /// DDR and optional second master.
    pub masters: [Bus; 2],
    /// XO divider to 100 kHz.
    pub divider: u16,
    /// Idle debounce threshold in cycles.
    pub idle: u16,
    /// Hardware group allocations.
    pub resources: Resources,
}

impl Fabric {
    /// A 19.2 MHz reference. Supply master and resource limits from the IP integration.
    pub const fn xo(master: Bus, resources: Resources) -> Self {
        Self {
            masters: [master, Bus::OFF],
            divider: 192,
            idle: 256,
            resources,
        }
    }
    fn validate(self) -> Result<()> {
        if !(1..=512).contains(&self.divider)
            || self.masters.iter().any(|b| b.reads > 15 || b.writes > 15)
        {
            return Err(Invalid::Clock.into());
        }
        self.resources.validate()
    }
    pub(crate) fn program(self, m: &impl Mmio) -> Result<()> {
        let comp = crate::regs::read(m, COMP_CFG)?;
        m.write(COMP_CFG, comp | (3 << 7));
        let [a, b] = self.masters;
        m.write(
            QSB_MAX_WRITES,
            u32::from(a.writes) | (u32::from(b.writes) << 4),
        );
        m.write(
            QSB_MAX_READS,
            u32::from(a.reads)
                | (u32::from(b.reads) << 4)
                | (u32::from(a.beats) << 16)
                | (u32::from(b.beats) << 24),
        );
        // linux: ipa_qtime_config. Pulse generators zero and one are fixed
        // to the units used by endpoint::timer.
        m.write(TIMERS_XO_CLK_DIV_CFG, 0);
        m.write(QTIME_TIMESTAMP_CFG, 0xe | (1 << 7) | (14 << 8) | (24 << 16));
        m.write(TIMERS_PULSE_GRAN_CFG, 3 | (4 << 3) | (4 << 6));
        let div = u32::from(self.divider) - 1;
        m.write(TIMERS_XO_CLK_DIV_CFG, div);
        m.write(TIMERS_XO_CLK_DIV_CFG, div | (1 << 31));
        m.write(IDLE_INDICATION_CFG, u32::from(self.idle));
        self.resources.write(m);
        Ok(())
    }
}
/// Pipe configuration owner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Owner {
    /// Application processor.
    Ap(Endpoint),
    /// AP xDCI channel and data path with modem-owned tethering rules
    /// and packet processing. Only the USB bridge may attach this pipe.
    Bridge {
        /// AP resource group, 0 through 2.
        group: u8,
        /// Direction toward IPA.
        transmit: bool,
    },
    /// External GSI execution environment.
    Remote {
        /// Execution environment ID.
        ee: u8,
        /// Direction toward IPA.
        transmit: bool,
    },
}

/// Active endpoint to channel binding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pipe {
    /// IPA endpoint.
    pub id: u8,
    /// GSI channel.
    pub channel: u8,
    /// Configuration source and direction.
    pub owner: Owner,
    /// Allocate classifier pointer.
    pub filter: bool,
}

impl Pipe {
    /// Application pipe with filtering initially disabled.
    pub const fn ap(id: u8, channel: u8, config: Endpoint) -> Self {
        Self {
            id,
            channel,
            owner: Owner::Ap(config),
            filter: false,
        }
    }
    /// USB tethering endpoint with a local GSI ring. The AP owns the
    /// resource group and direction-specific data path controls. Leave
    /// packet processing and status destinations to the modem.
    pub const fn bridge(id: u8, channel: u8, group: u8, transmit: bool) -> Self {
        Self {
            id,
            channel,
            owner: Owner::Bridge { group, transmit },
            filter: false,
        }
    }
    /// Whether an AP-owned USB ring serves a modem-configured endpoint.
    pub const fn bridged(self) -> bool {
        matches!(self.owner, Owner::Bridge { .. })
    }
    /// A pipe initialized by another execution environment.
    pub const fn remote(id: u8, channel: u8, ee: u8, transmit: bool) -> Self {
        Self {
            id,
            channel,
            owner: Owner::Remote { ee, transmit },
            filter: false,
        }
    }
    /// Include an entry in each filter table.
    pub const fn filtered(mut self) -> Self {
        self.filter = true;
        self
    }
    /// Direction toward IPA.
    pub const fn transmit(self) -> bool {
        match self.owner {
            Owner::Ap(c) => c.transmit(),
            Owner::Remote { transmit, .. } | Owner::Bridge { transmit, .. } => transmit,
        }
    }
    /// Execution environment. Zero is the application processor.
    pub const fn ee(self) -> u8 {
        match self.owner {
            Owner::Ap(_) | Owner::Bridge { .. } => 0,
            Owner::Remote { ee, .. } => ee,
        }
    }
    /// Local programming only.
    pub fn local(self) -> Result<Endpoint> {
        if let Owner::Ap(e) = self.owner {
            Ok(e)
        } else {
            Err(Invalid::Endpoint.into())
        }
    }
    pub(crate) const fn bit(self) -> u32 {
        1 << self.id
    }
}
/// Producer stop policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Delay {
    /// Hold IPA producer using ENDP_INIT_CTRL.
    Endpoint,
    /// Request remote GSI flow control and release secondary producer delay.
    Flow,
    /// First endpoint-delay workaround. Hold only modem-configured USB
    /// producers via primary GSI flow control after channel start. Skip
    /// endpoint delay and remote producer flow commands on modem restart.
    UsbFlow,
    /// Platform coordinates pausing the producer externally.
    External,
}

/// Immutable integration and timing inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a> {
    /// Local firmware allocations.
    pub layout: Layout<'a>,
    /// Active bindings.
    pub pipes: &'a [Pipe],
    /// Command endpoint ID.
    pub command: u8,
    /// Exception and completion endpoint ID.
    pub lan: u8,
    /// Interconnect limits.
    pub fabric: Fabric,
    /// Optional exact revision check.
    pub revision: Option<u32>,
    /// Producer stop mechanism.
    pub delay: Delay,
    /// Wait policy.
    pub timeouts: Timeouts,
    /// Explicit retry limits.
    pub retries: Retries,
}

impl<'a> Config<'a> {
    /// Linux defaults without any platform address or channel assignments.
    pub const fn new(
        layout: Layout<'a>,
        pipes: &'a [Pipe],
        command: u8,
        lan: u8,
        fabric: Fabric,
    ) -> Self {
        Self {
            layout,
            pipes,
            command,
            lan,
            fabric,
            revision: None,
            delay: Delay::Flow,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
    /// Find a pipe by physical endpoint number.
    pub fn pipe(&self, id: u8) -> Result<Pipe> {
        self.pipes
            .iter()
            .find(|p| p.id == id)
            .copied()
            .ok_or(Invalid::Endpoint.into())
    }
    /// Mask of filter-enabled producers.
    pub fn filtered(&self) -> u32 {
        self.pipes
            .iter()
            .filter(|p| p.filter && p.id < 32)
            .fold(0, |m, p| m | p.bit())
    }
    /// All consumer endpoint bits, excluding remote consumers if requested.
    pub fn consumers(&self, ap: bool) -> u32 {
        self.pipes
            .iter()
            .filter(|p| p.id < 32 && !p.transmit() && (!ap || p.ee() == 0))
            .fold(0, |m, p| m | p.bit())
    }
    fn validate_pipe(&self, i: usize, p: Pipe) -> Result<()> {
        if p.id >= 32
            || p.channel >= 32
            || p.ee() >= 16
            || matches!(p.owner, Owner::Remote { ee: 0, .. })
            || p.filter && !p.transmit()
        {
            return Err(Invalid::Endpoint.into());
        }
        for q in &self.pipes[..i] {
            if p.id == q.id || p.channel == q.channel && p.ee() == q.ee() {
                return Err(Invalid::Channel.into());
            }
        }
        if matches!(p.owner, Owner::Bridge { group: 3.., .. }) {
            return Err(Invalid::Resource.into());
        }
        if let Owner::Ap(e) = p.owner {
            e.validate()?;
            if let Direction::Transmit(tx) = e.direction {
                if let Mode::Dma(dest) = tx.mode
                    && self.pipe(dest)?.transmit()
                {
                    return Err(Invalid::Target.into());
                }
                if let Some(dest) = tx.status
                    && self.pipe(dest)?.transmit()
                {
                    return Err(Invalid::Target.into());
                }
            }
        }
        Ok(())
    }
    /// Preflight the entire configuration without register access.
    pub fn validate(&self) -> Result<()> {
        self.fabric.validate()?;
        if self.pipes.len() > 32 {
            return Err(Invalid::Endpoint.into());
        }
        for (i, &p) in self.pipes.iter().enumerate() {
            self.validate_pipe(i, p)?;
        }
        let cmd = self.pipe(self.command)?;
        let Direction::Transmit(tx) = cmd.local()?.direction else {
            return Err(Invalid::Direction.into());
        };
        if cmd.filter
            || tx.mode != Mode::Dma(self.lan)
            || self.pipe(self.lan)?.local()?.format(self.lan).is_none()
        {
            return Err(Invalid::Target.into());
        }
        self.layout.validate(self.filtered())
    }
    pub(crate) fn check(&self, d: Detected) -> Result<()> {
        if self.revision.is_some_and(|v| v != d.revision) {
            return Err(crate::Unsupported::Version.into());
        }
        if self.pipes.iter().any(|p| !d.supports(p.id, p.transmit())) {
            return Err(crate::Unsupported::Flavor.into());
        }
        self.layout.coverage(d)
    }
}
