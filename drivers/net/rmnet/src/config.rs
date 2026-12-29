//! Negotiated formats and independent service timing bounds.
use crate::{
    Result,
    error::{CONFIG, FORMAT},
};
use core::time::Duration;
use hw::{
    Bound,
    time::{ms, us},
};
use qmap::Mode;
use qmi::{data::Endpoint, wda};
/// Bearer control mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Control {
    /// MAP enable and disable commands.
    Legacy,
    /// QMI Data Flow Control service.
    Qmi,
    /// In-band MAP grants with a dedicated command channel.
    Map(Endpoint),
}

/// Transport limits in one direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Direction {
    /// MAP framing direction.
    pub mode: Mode,
    /// Maximum bytes in a physical transfer including MAP headers.
    pub bytes: u32,
    /// Maximum number of MAP frames per transfer.
    pub datagrams: u16,
}

impl Direction {
    fn negotiated(agg: wda::Aggregation, up: bool) -> Result<Self> {
        let mode = match agg.protocol {
            Some(wda::QMAP) => Mode::Plain,
            Some(wda::V4) if up => Mode::UplinkV4,
            Some(wda::V4) => Mode::DownlinkV4,
            Some(wda::V5) => Mode::V5,
            _ => return Err(FORMAT),
        };
        let bytes = agg.bytes.ok_or(FORMAT)?;
        let datagrams = u16::try_from(agg.packets.ok_or(FORMAT)?).map_err(|_| FORMAT)?;
        Ok(Self {
            mode,
            bytes,
            datagrams,
        })
    }
    /// Per-frame overhead before alignment for an ordinary data packet.
    pub const fn overhead(self) -> u32 {
        match self.mode {
            Mode::Plain => 4,
            Mode::UplinkV4 | Mode::V5 => 8,
            Mode::DownlinkV4 => 12,
        }
    }
    fn valid(self) -> bool {
        self.bytes >= self.overhead() + 20 && self.datagrams != 0
    }
}
/// Independent uplink and downlink framing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Format {
    /// Uplink transfer limits.
    pub up: Direction,
    /// Downlink transfer limits.
    pub down: Direction,
    /// Uplink IP payload alignment in bytes, one to 64.
    pub alignment: u8,
}

impl Format {
    /// Build a format from a WDA response. An omitted protocol or limit
    /// requires an explicit agreement by the host before creating a format.
    pub fn negotiated(v: wda::Current, alignment: u8) -> Result<Self> {
        if v.format.link != Some(wda::RAW)
            || v.format.qos == Some(true)
            || v.padding.is_some_and(|p| p > 63)
        {
            return Err(FORMAT);
        }
        let format = Self {
            up: Direction::negotiated(v.format.up, true)?,
            down: Direction::negotiated(v.format.down, false)?,
            alignment,
        };
        format.validate()?;
        Ok(format)
    }
    /// Check directional modes and representable alignment.
    pub fn validate(self) -> Result<()> {
        if !self.up.valid()
            || !self.down.valid()
            || self.up.mode == Mode::DownlinkV4
            || self.down.mode == Mode::UplinkV4
            || qmap::padding(0, self.alignment).is_err()
        {
            return Err(CONFIG);
        }
        Ok(())
    }
}
/// Service deadlines and timer policies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Complete one QMI request.
    pub service: Bound,
    /// Maximum age of a staged aggregate.
    pub aggregate: Duration,
    /// Inter-packet gap above which one packet bypasses batching.
    pub bypass: Duration,
    /// Wait for grant recovery after a low adjusted grant.
    pub watchdog: Duration,
    /// Configuration and query response deadline.
    pub control: Duration,
    /// Traffic idle interval before requesting power save.
    pub idle: Duration,
}

impl Timeouts {
    /// Linux DFC and WDA timeout, MAP aggregation thresholds, grant
    /// watchdog and idle period. Apply the service deadline to MAP queries.
    pub const LINUX: Self = Self {
        service: Bound::new(ms(1000), us(100)),
        aggregate: ms(1),
        bypass: ms(10),
        watchdog: ms(50),
        control: ms(1000),
        idle: ms(1000),
    };
}
/// Generation of the MAP command set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Commands {
    /// Grants are acknowledged in band, and an unknown request gets a
    /// negative reply.
    Basic,
    /// sm8850. Grants are acknowledged on the control channel. An end
    /// marker confirmation on v5 uplink carries a checksum header. Pending
    /// byte reports, data reports and performance commands take no reply,
    /// and nothing unknown on the data path does.
    Extended,
}
impl Commands {
    /// Traffic a blocked bearer still sends and that skips aggregation.
    pub(crate) fn is_bypass(self, src: &(impl hw::ByteSource + ?Sized)) -> bool {
        match self {
            Self::Basic => raw_ip::is_tcp_ack(src),
            Self::Extended => raw_ip::is_tcp_bare(src),
        }
    }
}
/// Flow control and checksum policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Selected bearer management protocol.
    pub control: Control,
    /// Service and batching timers.
    pub timeouts: Timeouts,
    /// Request more credit when the grant falls to one over this value.
    pub threshold: u32,
    /// Starting grant for a newly activated bearer.
    pub initial: u32,
    /// Initial bytes after a link re-enable.
    pub resume: u32,
    /// Accept v5 hardware checksum success for ordinary packets.
    pub trust_v5: bool,
    /// Bypass aggregation for pure TCP acknowledgements.
    pub priority_ack: bool,
    /// Byte order for burst summary fields.
    pub marker_order: qmap::control::Order,
    /// Which MAP commands the modem uses and where their replies go.
    pub commands: Commands,
}

impl Config {
    /// Downstream defaults before selecting a DFC service.
    pub const LINUX: Self = Self {
        control: Control::Legacy,
        timeouts: Timeouts::LINUX,
        threshold: 5,
        initial: 20_480,
        resume: 1,
        trust_v5: true,
        priority_ack: false,
        marker_order: qmap::control::Order::Little,
        commands: Commands::Basic,
    };
    /// The SM8850 modem over IPA 5.5. The caller selects the DFC service.
    /// linux: vendor/qcom/opensource/datarmnet/core.
    pub const SM8850: Self = Self {
        commands: Commands::Extended,
        ..Self::LINUX
    };
    pub(crate) fn validate(self) -> Result<()> {
        if self.threshold == 0
            || self.timeouts.control.is_zero()
            || self.timeouts.watchdog.is_zero()
        {
            return Err(CONFIG);
        }
        Ok(())
    }
}
