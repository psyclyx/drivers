//! Unsolicited audio messages and momentary exposure level (MEL) history.
//! linux: aoc-interface-zuma.h NOTIF and CMD_AUDIO_OUTPUT_MEL_*.
use crate::{
    Client, Error, Fault, Invalid, Result, Service,
    command::output as o,
    detector::Engine,
    error::{LENGTH, envelope},
};
use aoc_command::{Container, Kind, Packet};
use binary32::Binary32;
use hw::{Diag, Sleep};

/// Selector for a processing unit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Component {
    /// Firmware block.
    pub block: u8,
    /// Component within the block.
    pub component: u8,
}

impl Component {
    pub(crate) const fn bytes(self) -> [u8; 2] {
        [self.block, self.component]
    }
    const fn from_pair(pair: [u8; 2]) -> Self {
        Self {
            block: pair[0],
            component: pair[1],
        }
    }
}
/// Trigger from one detector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detection {
    /// Recognition engine.
    pub engine: Engine,
    /// Engine-specific payload.
    pub payload: [u8; 32],
}

/// AP microphone record notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Available {
    /// Notification tag.
    pub tag: u32,
    /// Firmware-provided recording details.
    pub payload: [u8; 36],
}

/// Momentary exposure level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Level {
    /// Firmware timestamp.
    pub timestamp: u64,
    /// IEEE single-precision wire value.
    pub value: Binary32,
    /// Reporting unit.
    pub source: Component,
}

/// Asynchronous service message. Unrelated traffic includes replies to
/// old commands, preserved for caller-controlled reconciliation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event<'a> {
    /// Trigger payload from a running detector.
    Detection(Detection),
    /// Data available in the AP microphone record ring.
    Available(Available),
    /// Output exposure level trigger.
    Level(Level),
    /// Other valid container or stale response.
    Other(&'a [u8]),
}

fn finite(bits: [u8; 4]) -> Result<Binary32> {
    let value = Binary32::from_bits(u32::from_le_bytes(bits));
    if !value.is_finite() {
        return Err(Error::Device(Fault::Format));
    }
    Ok(value)
}

impl<'a> Event<'a> {
    /// Decode one entire packet. Use this from a [`Link::listen`](crate::Link::listen)
    /// sink to preserve events that arrive while exchanging commands.
    pub fn parse(service: Service, data: &'a [u8]) -> Result<Self> {
        if let Ok(err) = <[u8; 4]>::try_from(data) {
            return Err(Error::Device(Fault::Short(i32::from_le_bytes(err))));
        }
        let prefix = Container::parse(data).map_err(envelope)?;
        if usize::from(prefix.len) != data.len() {
            return Err(LENGTH);
        }
        match prefix.kind {
            Kind::Notification if service == Service::Input => {
                let fields = data.get(4..12).ok_or(LENGTH)?;
                if fields[..4] == 11_u32.to_le_bytes() {
                    let tag = u32::from_le_bytes(fields[4..].try_into().map_err(|_| LENGTH)?);
                    let payload = data[12..].try_into().map_err(|_| LENGTH)?;
                    return Ok(Self::Available(Available { tag, payload }));
                }
            }
            Kind::Command | Kind::NoAck => {
                let msg = Packet::parse(data).map_err(envelope)?;
                if msg.header.reply < 0 {
                    return Err(Error::Device(Fault::Status(msg.header.reply)));
                }
                match service {
                    Service::Input => {
                        if let Some(engine) = Engine::detected(msg.header.id) {
                            let payload = msg.payload.try_into().map_err(|_| LENGTH)?;
                            return Ok(Self::Detection(Detection { engine, payload }));
                        }
                    }
                    Service::Output if msg.header.id == o::MEL_TRIGGER.id => {
                        let (time, rest) = msg.payload.split_first_chunk::<8>().ok_or(LENGTH)?;
                        let (bits, id) = rest.split_first_chunk::<4>().ok_or(LENGTH)?;
                        return Ok(Self::Level(Level {
                            timestamp: u64::from_le_bytes(*time),
                            value: finite(*bits)?,
                            source: Component::from_pair(id.try_into().map_err(|_| LENGTH)?),
                        }));
                    }
                    Service::Output => {}
                }
            }
            _ => {}
        }
        Ok(Self::Other(data))
    }
}

/// Maximum measurements in a MEL_GET_VALUE reply.
pub const MAX_LEVELS: usize = 120;
/// Validated history borrowed from the control workspace.
#[derive(Clone, Copy, Debug)]
pub struct Levels<'a> {
    /// Timestamp supplied with the block.
    pub timestamp: u64,
    /// Reporting unit.
    pub source: Component,
    words: &'a [[u8; 4]],
}
impl<'a> Levels<'a> {
    /// Decode one packed history payload without copying unused values.
    pub fn parse(payload: &'a [u8]) -> Result<Self> {
        let (ts, rest) = payload.split_first_chunk::<8>().ok_or(LENGTH)?;
        let (values, end) = rest
            .split_first_chunk::<{ MAX_LEVELS * 4 }>()
            .ok_or(LENGTH)?;
        let (n, id) = end.split_first_chunk::<4>().ok_or(LENGTH)?;
        let words = values
            .as_chunks::<4>()
            .0
            .get(..u32::from_le_bytes(*n) as usize)
            .ok_or(LENGTH)?;
        for &word in words {
            finite(word)?;
        }
        Ok(Self {
            timestamp: u64::from_le_bytes(*ts),
            source: Component::from_pair(id.try_into().map_err(|_| LENGTH)?),
            words,
        })
    }
    /// Iterate the reported prefix in firmware order.
    pub fn values(self) -> impl ExactSizeIterator<Item = Binary32> + 'a {
        self.words
            .iter()
            .map(|&v| Binary32::from_bits(u32::from_le_bytes(v)))
    }
}
impl<P: ipc::Packet + ?Sized> Client<'_, P> {
    /// Receive one asynchronous message, returning immediately if empty.
    pub fn event(&mut self) -> Result<Option<Event<'_>>> {
        let service = self.service();
        self.try_message()?
            .map(|data| Event::parse(service, data))
            .transpose()
    }
    /// Enable or disable exposure monitoring.
    pub async fn monitor<H: Sleep + Diag + ?Sized>(&mut self, h: &H, on: bool) -> Result<()> {
        self.set(h, o::MEL_STATE, &[u8::from(on)]).await
    }
    /// Read the firmware RS2 setting.
    pub async fn rs2<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Binary32> {
        finite(self.query(h, o::MEL_GET_RS2, [0; 4]).await?)
    }
    /// Supply a finite RS2 setting chosen by the host.
    pub async fn set_rs2<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        value: Binary32,
    ) -> Result<()> {
        if !value.is_finite() {
            return Err(Error::Invalid(Invalid::Control));
        }
        self.set(h, o::MEL_SET_RS2, &value.to_bits().to_le_bytes())
            .await
    }
    /// Read up to 120 exposure measurements. The caller supplies a
    /// packet workspace of at least 502 bytes and the reporting unit.
    pub async fn levels<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        source: Component,
    ) -> Result<Levels<'_>> {
        let msg = self
            .filled(
                h,
                o::MEL_GET_VALUE,
                |body| {
                    body.fill(0);
                    body[492..].copy_from_slice(&source.bytes());
                },
                |_| {},
            )
            .await?;
        let history = Levels::parse(msg.payload)?;
        if history.source != source {
            return Err(Error::Device(Fault::Identity));
        }
        Ok(history)
    }
}
