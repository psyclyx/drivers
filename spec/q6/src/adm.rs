//! Audio device manager and COPP routing.
//! linux: q6adm.c adm_open_v2, adm_close, adm_matrix_map,
//! route_set_opcode_matrix_id and adm_connect_afe_port.
use crate::{
    Command, Direction, Encoded, Error, Reply, Result, Service, Target,
    afe::Port,
    asm::Performance,
    pcm::Channels,
    wire::{Writer, get16, get32, length16, length32},
};
mod matrix;
pub use matrix::{Gain, Mute, Ramps};
/// Open COPP v5.
pub const ADM_CMD_DEVICE_OPEN_V5: u32 = 0x0001_0326;
/// Open response v5.
pub const ADM_CMDRSP_DEVICE_OPEN_V5: u32 = 0x0001_0329;
/// Open COPP v6.
pub const ADM_CMD_DEVICE_OPEN_V6: u32 = 0x0001_0356;
/// Open response v6.
pub const ADM_CMDRSP_DEVICE_OPEN_V6: u32 = 0x0001_0357;
/// Open COPP v8.
pub const ADM_CMD_DEVICE_OPEN_V8: u32 = 0x0001_036a;
/// Open response v8.
pub const ADM_CMDRSP_DEVICE_OPEN_V8: u32 = 0x0001_036b;
/// Close COPP.
pub const ADM_CMD_DEVICE_CLOSE_V5: u32 = 0x0001_0327;
/// Route audio sessions to COPPs.
pub const ADM_CMD_MATRIX_MAP_ROUTINGS_V5: u32 = 0x0001_0325;
/// Route compressed or listen sessions to COPPs.
pub const ADM_CMD_STREAM_DEVICE_MAP_ROUTINGS_V5: u32 = 0x0001_033d;
/// Bypass device processing.
pub const TOPOLOGY_NONE: u32 = 0x0001_0312;
/// Default audio device topology.
pub const TOPOLOGY_DEFAULT: u32 = 0x0001_0be3;
/// Device data path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Path {
    /// Matrix to device.
    Playback = 1,
    /// Device to matrix, drop on overrun.
    Live = 2,
    /// Device to matrix, wait on overrun.
    Capture = 3,
    /// Compressed playback.
    CompressedPlayback = 5,
    /// Compressed capture.
    CompressedCapture = 6,
}

impl Path {
    /// Direction relative to the host.
    pub const fn direction(self) -> Direction {
        match self {
            Self::Playback | Self::CompressedPlayback => Direction::Playback,
            _ => Direction::Capture,
        }
    }
    /// Default audio matrix for this device session.
    pub const fn matrix(self) -> Matrix {
        match self {
            Self::Playback => Matrix::Rx,
            Self::Capture | Self::Live => Matrix::Tx,
            Self::CompressedPlayback => Matrix::CompressedRx,
            Self::CompressedCapture => Matrix::CompressedTx,
        }
    }
}
/// Device open wire layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Version {
    /// Fixed primary format.
    V5,
    /// Fixed primary and reference formats.
    V6,
    /// Packed endpoint arrays with native mode flags.
    V8,
}

impl Version {
    /// Select the open command for the reported API and echo reference.
    pub const fn for_api(api: u32, reference: bool) -> Self {
        if api >= 3 {
            Self::V8
        } else if reference {
            Self::V6
        } else {
            Self::V5
        }
    }
}
/// One ADM endpoint format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Endpoint {
    /// Device port.
    pub port: Port,
    /// Sampling rate.
    pub rate: u32,
    /// Processing bit width.
    pub bits: u16,
    /// Ordered speaker positions.
    pub channels: Channels,
}

impl Endpoint {
    fn write(self, w: &mut Writer<'_>, packed: bool) -> Result<()> {
        if !matches!(self.bits, 16 | 24 | 32) || self.rate == 0 {
            return Err(Error::Format);
        }
        let n = self.channels.count();
        w.u16(u16::from(n))?;
        w.u16(self.bits)?;
        w.u32(self.rate)?;
        self.channels.write(
            w,
            if packed {
                usize::from(n).next_multiple_of(4)
            } else {
                8
            },
        )
    }
}
/// Open a common object postprocessor (COPP).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Open {
    /// Wire layout.
    pub version: Version,
    /// Device data path.
    pub path: Path,
    /// Latency and processing.
    pub performance: Performance,
    /// Topology ID.
    pub topology: u32,
    /// Primary physical endpoint.
    pub primary: Endpoint,
    /// Optional echo reference.
    pub reference: Option<Endpoint>,
    /// Third endpoint for v8 sessions.
    pub third: Option<Endpoint>,
    /// Matrix follows device bit depth.
    pub native_bits: bool,
    /// Matrix follows device channel layout.
    pub native_channels: bool,
    /// Native DSD on a compressed path.
    pub dsd: bool,
}

impl Open {
    /// One endpoint without native mode overrides.
    pub const fn single(
        version: Version,
        path: Path,
        performance: Performance,
        topology: u32,
        primary: Endpoint,
    ) -> Self {
        Self {
            version,
            path,
            performance,
            topology,
            primary,
            reference: None,
            third: None,
            native_bits: false,
            native_channels: false,
            dsd: false,
        }
    }
    fn flags(self) -> Result<u16> {
        if self.primary.port.direction() != self.path.direction() {
            return Err(Error::Port);
        }
        if self.reference.is_some_and(|r| {
            r.port.direction() != Direction::Playback || r.port == self.primary.port
        }) {
            return Err(Error::Port);
        }
        if self.version != Version::V8
            && (self.third.is_some() || self.native_bits || self.native_channels || self.dsd)
        {
            return Err(Error::Version);
        }
        if self.dsd
            && !matches!(
                self.path,
                Path::CompressedPlayback | Path::CompressedCapture
            )
        {
            return Err(Error::Format);
        }
        let code = match self.performance {
            Performance::Legacy => 0,
            Performance::LowLatency => 1,
            Performance::Ultra => 2,
            Performance::Direct => 3,
            Performance::Processed => 4,
        };
        Ok((code << 13)
            | (u16::from(self.native_bits) << 11)
            | (u16::from(self.native_channels) << 12))
    }
}
impl Command for Open {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        w.u16(self.flags()?)?;
        w.u16(self.path as u16)?;
        let primary = self.primary.port.id();
        let reference = self.reference.map_or(u16::MAX, |r| r.port.id());
        let (op, response) = match self.version {
            Version::V5 | Version::V6 => {
                w.u16(primary)?;
                w.u16(reference)?;
                w.u32(self.topology)?;
                self.primary.write(&mut w, false)?;
                if self.version == Version::V6 {
                    self.reference.ok_or(Error::Port)?.write(&mut w, false)?;
                    (ADM_CMD_DEVICE_OPEN_V6, ADM_CMDRSP_DEVICE_OPEN_V6)
                } else {
                    if self.reference.is_some_and(|r| {
                        r.channels != self.primary.channels
                            || r.bits != self.primary.bits
                            || r.rate != self.primary.rate
                    }) {
                        return Err(Error::Version);
                    }
                    (ADM_CMD_DEVICE_OPEN_V5, ADM_CMDRSP_DEVICE_OPEN_V5)
                }
            }
            Version::V8 => {
                w.u32(self.topology)?;
                w.u16(primary)?;
                w.u16(reference)?;
                w.u16(self.third.map_or(u16::MAX, |e| e.port.id()))?;
                w.u16(u16::from(self.dsd))?;
                self.primary.write(&mut w, true)?;
                if let Some(ep) = self.reference {
                    ep.write(&mut w, true)?;
                }
                if let Some(ep) = self.third {
                    ep.write(&mut w, true)?;
                }
                (ADM_CMD_DEVICE_OPEN_V8, ADM_CMDRSP_DEVICE_OPEN_V8)
            }
        };
        Ok(
            Encoded::new(Service::Adm, op, Reply::Service(response), w.len())
                .ports(primary, primary),
        )
    }
}
/// ID of a COPP allocated by ADM. Zero is valid, 255 denotes failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Copp(u16);
impl Copp {
    /// Validate a COPP ID.
    pub const fn new(id: u16) -> Result<Self> {
        if id >= 255 {
            Err(Error::Handle)
        } else {
            Ok(Self(id))
        }
    }
    /// Decode a successful open or return the DSP rejection status.
    pub fn parse(payload: &[u8]) -> Result<core::result::Result<Self, u32>> {
        let status = get32(payload, 0)?;
        if status != 0 {
            return Ok(Err(status));
        }
        // SM4350 firmware leaves something in the reserved half. Linux does not look.
        get16(payload, 6)?;
        Ok(Ok(Self::new(get16(payload, 4)?)?))
    }
    /// COPP ID in routing commands.
    pub const fn id(self) -> u16 {
        self.0
    }
    /// Module parameter target addressed from the original AFE endpoint.
    pub const fn target(self, port: Port) -> Target {
        Target::Device {
            port: port.id(),
            copp: self.0,
        }
    }
}
/// Return the COPP handle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Close {
    /// Original primary endpoint.
    pub port: Port,
    /// Allocated COPP.
    pub copp: Copp,
}

impl Command for Close {
    fn encode(&self, _dst: &mut [u8]) -> Result<Encoded> {
        Ok(
            Encoded::new(Service::Adm, ADM_CMD_DEVICE_CLOSE_V5, Reply::Basic, 0)
                .ports(self.port.id(), self.copp.id()),
        )
    }
}
/// ADM matrix or stream router.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Matrix {
    /// PCM playback.
    Rx = 0,
    /// PCM capture.
    Tx = 1,
    /// Compressed playback.
    CompressedRx = 2,
    /// Compressed capture.
    CompressedTx = 3,
    /// Listen capture.
    Listen = 4,
}

/// One session and its complete set of connected processors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Route<'a> {
    /// Session ID.
    pub session: u16,
    /// Ordered COPP list.
    pub devices: &'a [Copp],
}

/// Replace matrix routing for a set of sessions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Map<'a> {
    /// Routing domain.
    pub matrix: Matrix,
    /// Unique session lists.
    pub routes: &'a [Route<'a>],
}

impl Command for Map<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        if self.routes.is_empty() {
            return Err(Error::Length);
        }
        w.u32(self.matrix as u32)?;
        w.u32(length32(self.routes.len())?)?;
        let mut sessions = 0u16;
        for route in self.routes {
            if !(1..=15).contains(&route.session) || sessions & (1 << route.session) != 0 {
                return Err(Error::Port);
            }
            sessions |= 1 << route.session;
            if route.devices.len() > 5 {
                return Err(Error::Length);
            }
            w.u16(route.session)?;
            w.u16(length16(route.devices.len())?)?;
            for (i, device) in route.devices.iter().enumerate() {
                if route.devices[..i].contains(device) {
                    return Err(Error::Handle);
                }
                w.u16(device.id())?;
            }
            w.pad()?;
        }
        let op = match self.matrix {
            Matrix::Rx | Matrix::Tx => ADM_CMD_MATRIX_MAP_ROUTINGS_V5,
            _ => ADM_CMD_STREAM_DEVICE_MAP_ROUTINGS_V5,
        };
        Ok(Encoded::new(Service::Adm, op, Reply::Basic, w.len()))
    }
}
/// Direct stream router to AFE connection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Connect {
    /// Physical endpoint.
    pub port: Port,
    /// ASM session.
    pub session: u8,
    /// Sampling rate.
    pub rate: u32,
    /// Stereo or eight-channel HBR audio.
    pub channels: u32,
}

impl Command for Connect {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        if !(1..=15).contains(&self.session) {
            return Err(Error::Port);
        }
        if !matches!(self.channels, 2 | 8) || self.rate == 0 {
            return Err(Error::Format);
        }
        let mut w = Writer::new(dst);
        w.bytes(&[
            u8::from(self.port.direction() == Direction::Capture),
            self.session,
        ])?;
        w.u16(self.port.id())?;
        w.u32(self.channels)?;
        w.u32(self.rate)?;
        Ok(Encoded::new(Service::Adm, 0x0001_032e, Reply::Basic, w.len()).ports(self.port.id(), 0))
    }
}
