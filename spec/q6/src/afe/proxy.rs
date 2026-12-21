//! Real-time AFE proxy port operations and watermark notifications.
//! linux: afe_register_get_events, afe_rt_proxy_port_write and
//! afe_rt_proxy_port_read.
use super::{Config, Data, Interface, Kind, Media, Port};
use crate::{
    Command, Direction, Encoded, Error, Layout, Reply, Result, Service,
    memory::External,
    wire::{Writer, get16},
};
/// Subscribe to real-time proxy notifications.
pub const AFE_SERVICE_CMD_REGISTER_RT_PORT_DRIVER: u32 = 0x0001_00e0;
/// Remove a real-time proxy subscription.
pub const AFE_SERVICE_CMD_UNREGISTER_RT_PORT_DRIVER: u32 = 0x0001_00e1;
/// Deliver a full mapped period for playback.
pub const AFE_PORT_DATA_CMD_RT_PROXY_PORT_WRITE_V2: u32 = 0x0001_00ed;
/// Deliver an empty mapped period for capture.
pub const AFE_PORT_DATA_CMD_RT_PROXY_PORT_READ_V2: u32 = 0x0001_00ee;
/// Real-time proxy configuration parameter.
pub const AFE_PARAM_ID_RT_PROXY_CONFIG: u32 = 0x0001_0213;
/// Real-time proxy status notification.
pub const AFE_EVENT_RT_PROXY_PORT_STATUS: u32 = 0x0001_0105;
/// Host-facing AFE proxies from q6afe-v2.h, with virtual DAI identifiers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum ProxyDai {
    /// Capture from AFE RX port 1.
    Capture = 0xf0,
    /// Playback to AFE TX port 1.
    Playback = 0xf1,
    /// Capture from AFE RX port 2.
    Capture2 = 0xf2,
}

impl ProxyDai {
    /// Resolve a Linux host-facing virtual DAI. The complementary
    /// mixer endpoints 0xe0 through 0xe2 do not register host callbacks.
    pub const fn from_linux(id: u16) -> Result<Self> {
        match id {
            0xf0 => Ok(Self::Capture),
            0xf1 => Ok(Self::Playback),
            0xf2 => Ok(Self::Capture2),
            _ => Err(Error::Port),
        }
    }
    /// AFE port used both for timing and proxy commands.
    pub const fn port(self) -> Port {
        Port {
            id: 0x2000 | (self as u16 & 0xf),
            kind: Kind::Proxy,
        }
    }
    /// Direction at the host. AFE RX data is captured, TX is played.
    pub const fn direction(self) -> Direction {
        match self {
            Self::Capture | Self::Capture2 => Direction::Capture,
            Self::Playback => Direction::Playback,
        }
    }
    /// Host stream parameters accepted by both the AFE and Linux PCM
    /// hardware tables. The wire format has a fixed 16-bit sample width
    /// and the v1 configuration supports at most eight channels.
    pub fn linux(self, rate: u32, channels: u16, period: u16) -> Result<ProxyMedia> {
        let (limit, maximum) = match self {
            Self::Playback => (8, 3072),
            Self::Capture | Self::Capture2 => (6, 12_288),
        };
        if channels == 0 || channels > limit {
            return Err(Error::Channel);
        }
        if !(256..=maximum).contains(&period) {
            return Err(Error::Length);
        }
        let media = Media {
            rate,
            channels,
            bits: 16,
            data: Data::Pcm,
        };
        let jitter = period / 2;
        check(media, period, jitter)?;
        Ok(ProxyMedia {
            dai: self,
            media,
            period,
            jitter,
            low: 0,
            high: 0,
            interleaved: true,
        })
    }
}

pub(super) fn check(m: Media, frame: u16, jitter: u16) -> Result<()> {
    if !(1..=8).contains(&m.channels) {
        return Err(Error::Channel);
    }
    if m.bits != 16 || m.data != Data::Pcm || !matches!(m.rate, 8000 | 16_000 | 48_000) {
        return Err(Error::Format);
    }
    if frame == 0 || jitter == 0 || !frame.is_multiple_of(2 * m.channels) {
        return Err(Error::Length);
    }
    Ok(())
}

/// Timing of one host-facing real-time port. Use [`ProxyDai::linux`]
/// to establish the direction, period size and sample format. Watermarks
/// are independent byte counts measured from opposite ends of the FIFO.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProxyMedia {
    dai: ProxyDai,
    media: Media,
    period: u16,
    /// Nonzero jitter allowance in bytes.
    pub jitter: u16,
    /// Raise low watermark below this fill level, zero disables.
    pub low: u16,
    /// Raise high watermark below this free space, zero disables.
    pub high: u16,
    /// Interleave samples from all channels.
    pub interleaved: bool,
}
impl ProxyMedia {
    /// Host direction and physical port.
    pub const fn dai(self) -> ProxyDai {
        self.dai
    }
    /// PCM sample rate, channel count and width.
    pub const fn media(self) -> Media {
        self.media
    }
    /// Exact byte count for every read or write.
    pub const fn period(self) -> u16 {
        self.period
    }
    /// PCM sample frames per period, including every channel.
    pub const fn frames(self) -> u16 {
        self.period / (self.media.channels * 2)
    }
    /// Downstream AFE configuration. Encoding validates the modified
    /// jitter allowance before publishing the message.
    pub const fn config(self, layout: Layout) -> Config<'static> {
        Config::linux(
            self.dai.port(),
            layout,
            self.media,
            Interface::Proxy(
                self.period,
                self.jitter,
                self.low,
                self.high,
                self.interleaved,
            ),
        )
    }
}
/// Real-time AFE proxy operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProxyOp {
    /// Register for watermark and lifecycle events.
    Register,
    /// Stop receiving events.
    Unregister,
    /// Send a mapped host buffer to a transmit port.
    Write(External),
    /// Receive from an RX port into a mapped host buffer.
    Read(External),
}

/// Real-time AFE proxy command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Proxy {
    /// Real-time proxy endpoint.
    pub port: Port,
    /// Control or data operation.
    pub op: ProxyOp,
}

impl Command for Proxy {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        if self.port.kind() != Kind::Proxy {
            return Err(Error::Port);
        }
        let mut w = Writer::new(dst);
        w.u16(self.port.id())?;
        w.u16(0)?;
        let (op, source, dest) = match self.op {
            ProxyOp::Register => (AFE_SERVICE_CMD_REGISTER_RT_PORT_DRIVER, 1, 1),
            ProxyOp::Unregister => (AFE_SERVICE_CMD_UNREGISTER_RT_PORT_DRIVER, 0, 0),
            ProxyOp::Read(buf) | ProxyOp::Write(buf) => {
                buf.write(Service::Afe, &mut w)?;
                w.u32(buf.data.bytes)?;
                match self.op {
                    ProxyOp::Write(_) if self.port.direction() == Direction::Capture => {
                        (AFE_PORT_DATA_CMD_RT_PROXY_PORT_WRITE_V2, 0, 0)
                    }
                    ProxyOp::Read(_) if self.port.direction() == Direction::Playback => {
                        (AFE_PORT_DATA_CMD_RT_PROXY_PORT_READ_V2, 0, self.port.id())
                    }
                    _ => return Err(Error::Port),
                }
            }
        };
        Ok(Encoded::new(Service::Afe, op, Reply::Basic, w.len()).ports(source, dest))
    }
}
/// Real-time proxy notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProxyEvent {
    /// Started.
    Start,
    /// Stopped.
    Stop,
    /// Low watermark.
    Low,
    /// High watermark.
    High,
}

/// Real-time proxy status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProxyStatus {
    /// Real-time proxy endpoint.
    pub port: Port,
    /// Notification.
    pub event: ProxyEvent,
}

impl ProxyStatus {
    /// Parse the status event payload.
    pub fn parse(payload: &[u8]) -> Result<Self> {
        if payload.len() != 4 {
            return Err(Error::Length);
        }
        let port = Port::new(get16(payload, 0)?)?;
        if port.kind() != Kind::Proxy {
            return Err(Error::Port);
        }
        let event = match get16(payload, 2)? {
            0 => ProxyEvent::Start,
            1 => ProxyEvent::Stop,
            2 => ProxyEvent::Low,
            3 => ProxyEvent::High,
            _ => return Err(Error::Field),
        };
        Ok(Self { port, event })
    }
}

#[cfg(kani)]
#[kani::proof]
fn proxy_names_and_geometry() {
    let id: u16 = kani::any();
    let Ok(dai) = ProxyDai::from_linux(id) else {
        return;
    };
    let port = dai.port();
    assert_eq!(Port::new(port.id()), Ok(port));
    assert_ne!(port.direction(), dai.direction());
    let period: u16 = kani::any();
    let channels: u16 = kani::any();
    if let Ok(m) = dai.linux(48_000, channels, period) {
        assert_eq!(m.frames() * channels * 2, period);
        assert!((256..=12_288).contains(&period));
    }
}
