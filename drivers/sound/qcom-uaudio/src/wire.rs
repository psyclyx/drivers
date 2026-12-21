//! UAUDIO v01. linux: sound/usb/usb_audio_qmi_v01.{c,h} and
//! usb_audio_qmi_svc.c map_pcm_format and handle_uaudio_stream_req.
use crate::{Error, Invalid, Result, Speed, Unsupported, error::wire};
use qmi::{Builder, Header, Kind, Message, Status};

/// UAUDIO stream service, version one, instance zero.
pub const SERVICE: qrtr::Service = qrtr::Service {
    id: 0x41d,
    instance: 1,
};
/// Common ID for request, response and indication.
pub const STREAM: u16 = 1;
/// Maximum encoded request including the QMI header.
pub const REQUEST: usize = qmi::HEADER + 46;
/// Maximum encoded response including the QMI header.
pub const RESPONSE: usize = qmi::HEADER + 202;
/// Maximum encoded indication including the QMI header.
pub const INDICATION: usize = qmi::HEADER + 181;

/// PCM direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Direction {
    /// Data endpoint OUT.
    Playback = 0,
    /// Data endpoint IN.
    Capture = 1,
}

/// Stream identity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Token {
    /// Logical sound card.
    pub card: u16,
    /// PCM device on that card.
    pub device: u8,
    /// Stream direction.
    pub direction: Direction,
}

impl Token {
    /// Decode the PCM card, device and stream fields.
    pub const fn decode(raw: u32) -> Result<Self> {
        let [stream, device, lo, hi] = raw.to_le_bytes();
        let direction = match stream {
            0 => Direction::Playback,
            1 => Direction::Capture,
            _ => return Err(Error::Invalid(Invalid::Token)),
        };
        Ok(Self {
            card: u16::from_le_bytes([lo, hi]),
            device,
            direction,
        })
    }
    /// Pack a UAUDIO token.
    pub const fn encode(self) -> u32 {
        (self.card as u32) << 16 | (self.device as u32) << 8 | self.direction as u32
    }
}

/// Service sample formats.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Format {
    /// Signed 8-bit.
    S8 = 0,
    /// Unsigned 8-bit.
    U8 = 1,
    /// Signed 16-bit little-endian.
    S16Le = 2,
    /// Signed 16-bit big-endian.
    S16Be = 3,
    /// Unsigned 16-bit little-endian.
    U16Le = 4,
    /// Unsigned 16-bit big-endian.
    U16Be = 5,
    /// Signed 24-bit little-endian in four bytes.
    S24Le = 6,
    /// Signed 24-bit big-endian in four bytes.
    S24Be = 7,
    /// Unsigned 24-bit little-endian in four bytes.
    U24Le = 8,
    /// Unsigned 24-bit big-endian in four bytes.
    U24Be = 9,
    /// Signed 24-bit little-endian packed.
    S24PackedLe = 10,
    /// Signed 24-bit big-endian packed.
    S24PackedBe = 11,
    /// Unsigned 24-bit little-endian packed.
    U24PackedLe = 12,
    /// Unsigned 24-bit big-endian packed.
    U24PackedBe = 13,
    /// Signed 32-bit little-endian.
    S32Le = 14,
    /// Signed 32-bit big-endian.
    S32Be = 15,
    /// Unsigned 32-bit little-endian.
    U32Le = 16,
    /// Unsigned 32-bit big-endian.
    U32Be = 17,
}

impl Format {
    /// Service selector to sample format.
    pub const fn decode(code: u32) -> Result<Self> {
        match code {
            0 => Ok(Self::S8),
            1 => Ok(Self::U8),
            2 => Ok(Self::S16Le),
            3 => Ok(Self::S16Be),
            4 => Ok(Self::U16Le),
            5 => Ok(Self::U16Be),
            6 => Ok(Self::S24Le),
            7 => Ok(Self::S24Be),
            8 => Ok(Self::U24Le),
            9 => Ok(Self::U24Be),
            10 => Ok(Self::S24PackedLe),
            11 => Ok(Self::S24PackedBe),
            12 => Ok(Self::U24PackedLe),
            13 => Ok(Self::U24PackedBe),
            14 => Ok(Self::S32Le),
            15 => Ok(Self::S32Be),
            16 => Ok(Self::U32Le),
            17 => Ok(Self::U32Be),
            _ => Err(Error::Unsupported(Unsupported::Format)),
        }
    }
    /// Physical USB bytes per channel.
    pub const fn width(self) -> u8 {
        match self as u8 {
            0..=1 => 1,
            2..=5 => 2,
            10..=13 => 3,
            _ => 4,
        }
    }
    /// Maximum valid PCM bits per channel.
    pub const fn bits(self) -> u8 {
        match self as u8 {
            6..=13 => 24,
            _ => self.width() * 8,
        }
    }
    /// Equivalent bit in ALSA's PCM format mask.
    pub const fn pcm_mask(self) -> u64 {
        let code = self as u8;
        let bit = match code {
            0..=9 => code,
            10..=13 => code + 22,
            _ => code - 4,
        };
        1u64 << bit
    }
}

/// Decoded stream request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Acquire or release ownership.
    pub enable: bool,
    /// PCM stream key.
    pub token: Token,
    /// Requested sample representation.
    pub format: Format,
    /// Interleaved channel count.
    pub channels: u32,
    /// Sample rate in hertz.
    pub rate_hz: u32,
    /// Requested coherent buffer size.
    pub buffer_bytes: u32,
    /// Requested service interval in microseconds.
    pub interval_us: Option<u32>,
}

impl Request {
    /// Parse all fields required by handle_uaudio_stream_req. Both
    /// directions require the format, rate, channels and size TLVs.
    pub fn parse(m: Message<'_>) -> Result<Self> {
        if m.header.kind != Kind::Request || m.header.id != STREAM {
            return Err(Error::Invalid(Invalid::Message));
        }
        m.validate(&[1, 2, 0x10, 0x11, 0x12, 0x13], &[0x14])
            .map_err(wire)?;
        let enable = match m.u8(1).map_err(wire)? {
            0 => false,
            1 => true,
            _ => return Err(Error::Invalid(Invalid::Message)),
        };
        let token = Token::decode(m.u32(2).map_err(wire)?)?;
        let format = Format::decode(m.u32(0x10).map_err(wire)?)?;
        let channels = m.u32(0x11).map_err(wire)?;
        let rate_hz = m.u32(0x12).map_err(wire)?;
        let buffer_bytes = m.u32(0x13).map_err(wire)?;
        let interval_us = if m.get(0x14).map_err(wire)?.is_some() {
            Some(m.u32(0x14).map_err(wire)?)
        } else {
            None
        };
        if enable && (rate_hz == 0 || channels == 0 || channels > u32::from(u8::MAX)) {
            return Err(Error::Invalid(Invalid::Pcm));
        }
        Ok(Self {
            enable,
            token,
            format,
            channels,
            rate_hz,
            buffer_bytes,
            interval_us,
        })
    }
    /// Encode a client request.
    pub fn encode(self, dst: &mut [u8], transaction: u16) -> Result<usize> {
        let mut b = Builder::new(dst, Header::request(transaction, STREAM)).map_err(wire)?;
        b.u8(1, u8::from(self.enable)).map_err(wire)?;
        b.u32(2, self.token.encode()).map_err(wire)?;
        b.u32(0x10, self.format as u32).map_err(wire)?;
        b.u32(0x11, self.channels).map_err(wire)?;
        b.u32(0x12, self.rate_hz).map_err(wire)?;
        b.u32(0x13, self.buffer_bytes).map_err(wire)?;
        if let Some(n) = self.interval_us {
            b.u32(0x14, n).map_err(wire)?;
        }
        b.finish().map_err(wire)
    }
    /// Requested zero-based isochronous interval exponent.
    pub fn interval(self, speed: Speed) -> Result<Option<u8>> {
        self.interval_us.map(|us| interval(speed, us)).transpose()
    }
}

/// Decode an exact power-of-two multiple of one frame or microframe.
/// linux: get_data_interval_from_si.
pub const fn interval(speed: Speed, us: u32) -> Result<u8> {
    let unit = match speed {
        Speed::Low => return Err(Error::Unsupported(Unsupported::Speed)),
        Speed::Full => 1000,
        _ => 125,
    };
    let count = us / unit;
    if !us.is_multiple_of(unit) || !count.is_power_of_two() || count > (1 << 15) {
        return Err(Error::Invalid(Invalid::Interval));
    }
    Ok(count.trailing_zeros() as u8)
}
/// Speed as carried in the UAUDIO response.
pub const fn speed_code(speed: Speed) -> u32 {
    match speed {
        Speed::Low => 1,
        Speed::Full => 2,
        Speed::High => 3,
        Speed::Super => 4,
        Speed::SuperPlus => 5,
    }
}

/// UAUDIO request rejection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reject {
    /// Malformed request or unsupported selection.
    Invalid,
    /// Missing USB device or stream.
    NotFound,
    /// Stream or shared resource in use.
    Busy,
    /// Insufficient coherent memory or IOVA mappings.
    Memory,
    /// Hardware request failed.
    Io,
}

impl Reject {
    /// Signed internal_status field of the Linux service ABI.
    pub const fn internal(self) -> i32 {
        match self {
            Self::Invalid => -22,
            Self::NotFound => -19,
            Self::Busy => -16,
            Self::Memory => -12,
            Self::Io => -5,
        }
    }
}

/// Begin a reply. Service errors are encoded in the status and
/// internal_status fields, distinct from generic QMI protocol failures.
pub(crate) fn reply(
    dst: &mut [u8],
    req: Header,
    token: u32,
    reject: Option<Reject>,
    slot: Option<u8>,
) -> Result<Builder<'_>> {
    let mut b = Builder::new(dst, req.response()).map_err(wire)?;
    b.status(Status::OK).map_err(wire)?;
    b.u32(0x10, u32::from(reject.is_some())).map_err(wire)?;
    b.i32(0x11, reject.map_or(0, Reject::internal))
        .map_err(wire)?;
    if let Some(n) = slot {
        b.u32(0x12, u32::from(n)).map_err(wire)?;
    }
    b.u32(0x13, token).map_err(wire)?;
    Ok(b)
}
/// QMI protocol failure before decoding a stream.
pub fn failed(dst: &mut [u8], req: Header, code: u16) -> Result<usize> {
    let mut b = Builder::new(dst, req.response()).map_err(wire)?;
    b.status(Status::failure(code)).map_err(wire)?;
    b.finish().map_err(wire)
}

/// Device indication.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Event {
    /// Attachment.
    Connect = 0,
    /// Request release before removal.
    Disconnect = 1,
    /// Suspend.
    Suspend = 2,
    /// Resume.
    Resume = 3,
}

/// Send an indication about all streams on one device slot.
pub fn indication(
    dst: &mut [u8],
    transaction: u16,
    event: Event,
    slot: u8,
    controller: Option<u8>,
) -> Result<usize> {
    let h = Header {
        kind: Kind::Indication,
        transaction,
        id: STREAM,
    };
    let mut b = Builder::new(dst, h).map_err(wire)?;
    b.u32(1, event as u32).map_err(wire)?;
    b.u32(2, u32::from(slot)).map_err(wire)?;
    if let Some(n) = controller {
        b.u8(0x19, n).map_err(wire)?;
    }
    b.finish().map_err(wire)
}
