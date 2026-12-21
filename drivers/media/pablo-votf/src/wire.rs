//! VOTF service geometry and wire fields. Linux `votfitf_set_service_cfg`,
//! `votfitf_set_trs_lost_cfg` and `camerapp_hw_votf_rejection_token`.
use crate::{
    Config, Invalid, Module, Result, Unsupported,
    regs::{Port, rx},
};
use hw::Mmio;

/// Ring endpoint, separate from the local index of an MMIO mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Endpoint {
    /// Hardware IP address.
    pub ip: u16,
    /// Zero-based writer or reader ID, at most 15.
    pub id: u8,
}

impl Endpoint {
    /// Name a port. Its specific role is assigned by [Route].
    #[must_use]
    pub const fn new(ip: u16, id: u8) -> Self {
        Self { ip, id }
    }
    fn check(self) -> Result<()> {
        if self.id > 15 {
            return Err(Invalid::Channel(self.id).into());
        }
        Ok(())
    }
    /// Destination word for a writer.
    pub fn destination(self) -> Result<u32> {
        self.check()?;
        Ok((u32::from(self.ip) << 4) | u32::from(self.id))
    }
    pub(crate) fn selector(self, read: bool) -> u32 {
        1 | (u32::from(self.id) << 1) | (u32::from(read) << 5)
    }
}
/// Directed binding of one writer to one reader.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Route {
    /// Writer service (TWS).
    pub source: Endpoint,
    /// Reader service (TRS).
    pub destination: Endpoint,
}

impl Route {
    /// Direct a write port to a read port.
    #[must_use]
    pub const fn new(source: Endpoint, destination: Endpoint) -> Self {
        Self {
            source,
            destination,
        }
    }
    /// Packet word used by C2SERV when both sides wait for a connection.
    pub fn rejection(self) -> Result<u32> {
        self.source.check()?;
        self.destination.check()?;
        Ok((u32::from(self.destination.ip) << 16)
            | 0x0a00
            | (u32::from(self.destination.id) << 4)
            | u32::from(self.source.id))
    }
}
hw::flags! {
    /// Behavior when the server reader loses its connection.
    pub struct Recovery(u8) {
        /// Allow connection recovery.
        RECOVER=0,"RECOVER";
        /// Flush stalled tokens.
        FLUSH=1,"FLUSH";
    }
}

/// Hardware counts whole lines at C2SERV and packed bytes at C2AGENT.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unit {
    /// Count rows.
    Lines,
    /// Count bytes. Partial bytes in a token or frame are rejected.
    Packed {
        /// Pixels in a line.
        width: u16,
        /// Bits per pixel.
        bits: u8,
    },
}
impl Unit {
    fn size(self, lines: u16, bits: u32) -> Result<u32> {
        let n = match self {
            Self::Lines => u64::from(lines),
            Self::Packed { width, bits } => {
                let total = u64::from(width) * u64::from(bits) * u64::from(lines);
                if total & 7 != 0 {
                    return Err(Invalid::Geometry.into());
                }
                total / 8
            }
        };
        if n == 0 || n >= (1u64 << bits) {
            return Err(Invalid::Geometry.into());
        }
        Ok(n as u32)
    }
}
/// Transfer unit, granularity and credit limit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rate {
    /// Unit of the programmed sizes.
    pub unit: Unit,
    /// Transport lines per token.
    pub lines: u16,
    /// Number of outstanding credits.
    pub limit: u8,
}

impl Rate {
    /// Server with explicit line count and credit limit.
    #[must_use]
    pub const fn lines(lines: u16, limit: u8) -> Self {
        Self {
            unit: Unit::Lines,
            lines,
            limit,
        }
    }
    /// Agent with byte-counted tokens.
    #[must_use]
    pub const fn packed(width: u16, bits: u8, lines: u16, limit: u8) -> Self {
        Self {
            unit: Unit::Packed { width, bits },
            lines,
            limit,
        }
    }
    /// Size written to the token field.
    pub fn token(self, module: Module) -> Result<u32> {
        if self.limit == 0 {
            return Err(Invalid::Geometry.into());
        }
        if module.agent() != matches!(self.unit, Unit::Packed { .. }) {
            return Err(Unsupported::Unit.into());
        }
        self.unit
            .size(self.lines, if module.agent() { 20 } else { 8 })
    }
}
/// Reader parameters. Line counts can differ from the writer on conversion links.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sink {
    /// Steady-state token geometry and limit.
    pub rate: Rate,
    /// Rows in the received frame.
    pub height: u16,
    /// First token length in lines. Defaults to the steady-state count.
    pub first: Option<u16>,
    /// Optional number of tokens to discard before the crop.
    pub crop: Option<u16>,
    /// Server loss handling. Agents require no flags.
    pub recovery: Recovery,
}

/// Validated reader counts, in lines or bytes according to the module.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sizes {
    /// Steady-state token size.
    pub token: u32,
    /// First token size.
    pub first: u32,
    /// Total frame size.
    pub frame: u32,
}

impl Sink {
    /// Normal recovery on a server. Agent recovery flags default to zero.
    #[must_use]
    pub const fn new(rate: Rate, height: u16) -> Self {
        let recovery = match rate.unit {
            Unit::Lines => Recovery::RECOVER,
            Unit::Packed { .. } => Recovery::NONE,
        };
        Self {
            rate,
            height,
            first: None,
            crop: None,
            recovery,
        }
    }
    /// Validate and encode reader sizes using the individual SFR widths.
    pub fn sizes(self, module: Module) -> Result<Sizes> {
        let agent = module.agent();
        if self.crop.is_some_and(|n| n > 4095) || self.recovery.0 & !3 != 0 {
            return Err(Invalid::Geometry.into());
        }
        if agent && !self.recovery.is_empty() {
            return Err(Unsupported::Module.into());
        }
        Ok(Sizes {
            token: self.rate.token(module)?,
            first: self.rate.unit.size(
                self.first.unwrap_or(self.rate.lines),
                if agent { 20 } else { 8 },
            )?,
            frame: self
                .rate
                .unit
                .size(self.height, if agent { 30 } else { 14 })?,
        })
    }
}
/// Configuration of the C2SERV crop registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Crop {
    /// Leave the current crop untouched on a dedicated receiver.
    Preserve,
    /// Disable token cropping.
    Disable,
    /// Start the crop after this many tokens.
    From(u16),
}
/// Direct C2SERV reader words, also used by dedicated codec apertures.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LineReader {
    /// Outstanding token limit.
    pub limit: u8,
    /// Lost-connection behavior.
    pub recovery: Recovery,
    /// Crop action.
    pub crop: Crop,
    /// First token length in rows.
    pub first: u8,
    /// Regular token length in rows.
    pub token: u8,
    /// Frame length in transport rows.
    pub height: u16,
}

impl LineReader {
    /// Program an already selected port. A controller or codec owner is
    /// responsible for bounds, enable ordering, clock and synchronization.
    /// The order follows `mfc_core_set_gdc_votf` and `mfc_core_set_dpu_votf`.
    pub fn write(self, m: &impl Mmio, port: Port) {
        let write = |reg, value| m.write(port.reg(reg), value);
        write(rx::RECOVERY, u32::from(self.recovery.0));
        write(rx::LIMIT, u32::from(self.limit));
        match self.crop {
            Crop::Preserve => (),
            Crop::Disable => write(rx::CROP, 0),
            Crop::From(tokens) => {
                write(rx::CROP_START, u32::from(tokens));
                write(rx::CROP, 1);
            }
        }
        write(rx::FIRST, u32::from(self.first));
        write(rx::LINES, u32::from(self.token));
        write(rx::FRAME, u32::from(self.height));
    }
}
/// One linked pair, or one local half of an externally managed connection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Service {
    /// Address of each endpoint.
    pub route: Route,
    /// Local writer parameters, absent for an external producer.
    pub writer: Option<Rate>,
    /// Local reader parameters, absent for an external consumer.
    pub reader: Option<Sink>,
}

impl Service {
    /// Default Linux camera link with one line per token, maximum credits
    /// and automatic connection recovery.
    #[must_use]
    pub const fn lines(route: Route, height: u16) -> Self {
        let rate = Rate::lines(1, 255);
        Self {
            route,
            writer: Some(rate),
            reader: Some(Sink::new(rate, height)),
        }
    }
    /// Only the local writer belongs to this controller.
    #[must_use]
    pub const fn output(route: Route, rate: Rate) -> Self {
        Self {
            route,
            writer: Some(rate),
            reader: None,
        }
    }
    /// Only the local reader belongs to this controller.
    #[must_use]
    pub const fn input(route: Route, sink: Sink) -> Self {
        Self {
            route,
            writer: None,
            reader: Some(sink),
        }
    }
    /// Check endpoints, local ownership and all token fields without MMIO.
    pub fn validate<const N: usize>(&self, cfg: &Config<N>) -> Result<()> {
        cfg.validate()?;
        self.prepare(cfg).map(|_| ())
    }
    pub(crate) fn prepare<const N: usize>(&self, cfg: &Config<N>) -> Result<Prepared> {
        let Route {
            source,
            destination,
        } = self.route;
        source.check()?;
        destination.check()?;
        let local = cfg.channels(self.route)?;
        let writer = match (local.writer, self.writer) {
            (Some(channel), Some(rate)) => {
                let node = cfg.nodes[channel.index];
                node.addressing.check(destination.ip)?;
                Some((channel, rate, rate.token(node.module)?))
            }
            (None, None) => None,
            _ => return Err(Invalid::Route.into()),
        };
        let reader = match (local.reader, self.reader) {
            (Some(channel), Some(sink)) => {
                let node = cfg.nodes[channel.index];
                node.addressing.check(source.ip)?;
                Some((channel, sink, sink.sizes(node.module)?))
            }
            (None, None) => None,
            _ => return Err(Invalid::Route.into()),
        };
        Ok(Prepared { writer, reader })
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Channel {
    pub index: usize,
    pub port: Port,
}
pub(crate) struct Channels {
    pub writer: Option<Channel>,
    pub reader: Option<Channel>,
}
pub(crate) struct Prepared {
    pub writer: Option<(Channel, Rate, u32)>,
    pub reader: Option<(Channel, Sink, Sizes)>,
}
impl<const N: usize> Config<N> {
    pub(crate) fn channels(&self, route: Route) -> Result<Channels> {
        let resolve = |e: Endpoint, tx: bool| -> Result<Option<Channel>> {
            let Some(index) = self.locate(e.ip) else {
                return Ok(None);
            };
            let module = self.nodes[index].module;
            let port = if tx {
                module.writer(e.id)
            } else {
                module.reader(e.id)
            }
            .ok_or(Invalid::Channel(e.id))?;
            Ok(Some(Channel { index, port }))
        };
        let writer = resolve(route.source, true)?;
        let reader = resolve(route.destination, false)?;
        if writer.is_none() && reader.is_none() {
            return Err(Invalid::Route.into());
        }
        Ok(Channels { writer, reader })
    }
}
