//! ST polling-loop observation on supported firmware.
//!
//! AOSP: aidl/hal_st21nfc.cc, hal/hal_fwlog.cc, hal/hal_fd.cc,
//! hal_wrapper.cc. These are native NCI commands and typed ST records.
//! The caller supplies authorized filter data, timing and policy. Keep
//! polling and exit frame contents out of logs.
use crate::{
    Fault, Invalid, Result,
    firmware::{Chip, Router},
};
use nci::{Command, Response, op};

/// Polling-loop report opcode.
pub const REPORT: u16 = 0xf02;
/// Observation suspended after a matching exit frame.
pub const SUSPENDED: u16 = 0xf1b;
/// Observation resumed.
pub const RESUMED: u16 = 0xf1c;
const RF_SET: u16 = 0x116;
const RF_GET: u16 = 0x117;
const EXIT: u16 = 0xf19;
const ANNOTATE: u16 = 0xf1d;

hw::flags! {
    /// Passive observation technologies.
    pub struct Technologies(u8){
        /// NFC-A.
        A = 0, "NCI_ANDROID_PASSIVE_OBSERVE_PARAM_ENABLE_A";
        /// NFC-B.
        B = 1, "NCI_ANDROID_PASSIVE_OBSERVE_PARAM_ENABLE_B";
        /// NFC-F.
        F = 2, "NCI_ANDROID_PASSIVE_OBSERVE_PARAM_ENABLE_F";
        /// NFC-V.
        V = 3, "NCI_ANDROID_PASSIVE_OBSERVE_PARAM_ENABLE_V";
    }
}
/// Observation control available in the ST firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Support {
    /// CORE configuration parameter A3.
    Global,
    /// RF listen observation by technology mask.
    Technologies,
    /// Per-technology control with programmable exit frames.
    ExitFrames,
}
/// Observation selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Observation disabled.
    Off,
    /// Observation enabled globally on older firmware.
    On,
    /// A nonempty technology mask on newer firmware.
    Selected(Technologies),
}
impl Support {
    /// Firmware capability tests from ft_cmd_HwReset. The AOSP HAL
    /// checks the major and minor components separately.
    pub const fn detect(router: Router) -> Self {
        let major = router.firmware >> 24;
        let minor = (router.firmware >> 16) & 0xff;
        if router.chip.0 == Chip::ST54L.0 && major >= 2 && minor >= 5 {
            if minor >= 6 {
                Self::ExitFrames
            } else {
                Self::Technologies
            }
        } else {
            Self::Global
        }
    }
    /// Mode query. Pass the reply to [`Self::mode`].
    pub const fn get(self) -> Command<'static> {
        match self {
            Self::Global => Command {
                opcode: op::GET_CONFIG,
                payload: &[1, 0xa3],
            },
            _ => Command {
                opcode: RF_GET,
                payload: &[],
            },
        }
    }
    /// Prepare a set command in caller storage. Global enable on a
    /// per-technology controller selects A, B and F as in the HAL.
    pub fn set(self, out: &mut [u8; 4], mode: Mode) -> Result<Command<'_>> {
        if self == Self::Global {
            let enable = match mode {
                Mode::Off => 0,
                Mode::On => 1,
                Mode::Selected(_) => return Err(Invalid::Packet.into()),
            };
            *out = [1, 0xa3, 1, enable];
            return Ok(Command {
                opcode: op::SET_CONFIG,
                payload: out,
            });
        }
        out[0] = match mode {
            Mode::Off => 0,
            Mode::On => 7,
            Mode::Selected(Technologies(n @ 1..=15)) => n,
            Mode::Selected(_) => return Err(Invalid::Packet.into()),
        };
        Ok(Command {
            opcode: RF_SET,
            payload: &out[..1],
        })
    }
    /// Parse the successful controller response. Suspension is reported
    /// separately through [`SUSPENDED`] and [`RESUMED`].
    pub fn mode(self, reply: Response<'_>) -> Result<Mode> {
        if reply.status != 0 {
            return Err(Fault::Status(reply.status).into());
        }
        match (self, reply.parameters) {
            (Self::Global, [1, 0xa3, 1, 0]) | (Self::Technologies | Self::ExitFrames, [0]) => {
                Ok(Mode::Off)
            }
            (Self::Global, [1, 0xa3, 1, 1]) => Ok(Mode::On),
            (Self::Technologies | Self::ExitFrames, [n @ 1..=15]) => {
                Ok(Mode::Selected(Technologies(*n)))
            }
            _ => Err(Fault::Response.into()),
        }
    }
}

/// CRC initialization used by the ST command formatter. The controller
/// expects little-endian CRC bytes without final inversion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Technology {
    /// NFC-A.
    A = 0,
    /// NFC-B.
    B = 1,
}
impl Technology {
    /// Append to a complete polling frame or annotation.
    pub fn checksum(self, data: &[u8]) -> [u8; 2] {
        let seed = match self {
            Self::A => 0x6363,
            Self::B => 0xffff,
        };
        hw::crc16::extend(seed, data).to_le_bytes()
    }
}
/// One approved exit-frame filter.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Filter<'a> {
    /// Frame type.
    pub technology: Technology,
    /// Permit a longer frame with the same prefix.
    pub prefix: bool,
    /// Controller power-state byte.
    pub power: u8,
    /// Frame bytes, excluding CRC.
    pub bytes: &'a [u8],
    /// One comparison mask per frame byte.
    pub mask: &'a [u8],
}
impl Filter<'_> {
    fn size(self) -> Result<usize> {
        if self.bytes.is_empty() || self.bytes.len() != self.mask.len() || self.bytes.len() > 126 {
            return Err(Invalid::Packet.into());
        }
        let n = 3 + 2 * self.bytes.len() + if self.prefix { 0 } else { 4 };
        if n > 251 {
            return Err(Invalid::Packet.into());
        }
        Ok(n)
    }
    fn write(self, out: &mut [u8]) {
        let len = self.bytes.len();
        out[0] = self.technology as u8 | (u8::from(self.prefix) << 4);
        out[1] = (out.len() - 2) as u8;
        out[2] = self.power;
        let (pattern, mask) = out[3..].split_at_mut(len + if self.prefix { 0 } else { 2 });
        pattern[..len].copy_from_slice(self.bytes);
        mask[..len].copy_from_slice(self.mask);
        if !self.prefix {
            if self.mask.iter().all(|&v| v == 0xff) {
                pattern[len..].copy_from_slice(&self.technology.checksum(self.bytes));
                mask[len..].fill(0xff);
            } else {
                pattern[len..].fill(0);
                mask[len..].fill(0);
            }
        }
    }
}
/// Replace a complete exit-frame table in a single command. Supply the
/// timeout in wire order and keep the result within CORE_INIT limits.
/// An empty table clears previous entries.
pub fn filters<'a>(
    out: &'a mut [u8],
    timeout: [u8; 2],
    items: &[Filter<'_>],
) -> Result<Command<'a>> {
    let mut n = 4;
    for item in items {
        n += item.size()?;
        if n > 255 {
            return Err(Invalid::Packet.into());
        }
    }
    let bytes = out.get_mut(..n).ok_or(Invalid::Packet)?;
    bytes[..4].copy_from_slice(&[0, timeout[0], timeout[1], items.len() as u8]);
    let mut start = 4;
    for item in items {
        let end = start + item.size()?;
        item.write(&mut bytes[start..end]);
        start = end;
    }
    Ok(Command {
        opcode: EXIT,
        payload: bytes,
    })
}
/// An NFC-A polling annotation. The host supplies the complete on-air
/// bytes, including any protocol-specific suffix, without the CRC.
#[derive(Clone, Copy)]
pub struct Annotation<'a> {
    /// Position and frame type.
    pub position: u8,
    /// Per-frame wait parameter.
    pub wait: u8,
    /// Approved frame bytes.
    pub bytes: &'a [u8],
}
/// Program one annotation or clear all entries.
pub fn annotate<'a>(out: &'a mut [u8], entry: Option<Annotation<'_>>) -> Result<Command<'a>> {
    let Some(a) = entry else {
        return Ok(Command {
            opcode: ANNOTATE,
            payload: &[0],
        });
    };
    if a.bytes.is_empty() || a.bytes.len() > 249 {
        return Err(Invalid::Packet.into());
    }
    let n = 6 + a.bytes.len();
    let b = out.get_mut(..n).ok_or(Invalid::Packet)?;
    b[..4].copy_from_slice(&[1, a.position, (n - 3) as u8, a.wait]);
    b[4..n - 2].copy_from_slice(a.bytes);
    b[n - 2..].copy_from_slice(&Technology::A.checksum(a.bytes));
    Ok(Command {
        opcode: ANNOTATE,
        payload: b,
    })
}

/// Exit frame causing a suspension.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Exit<'a> {
    /// Raw controller selector.
    pub selector: u8,
    /// Frame without the CRC.
    pub bytes: &'a [u8],
    /// CRC in wire order.
    pub crc: [u8; 2],
}
impl<'a> Exit<'a> {
    /// Parse PROP_RF_OBSERVE_MODE_SUSPENDED_NTF.
    pub fn parse(payload: &'a [u8]) -> Result<Self> {
        let (&[selector, n], data) = payload.split_first_chunk().ok_or(Fault::Response)?;
        if usize::from(n) != data.len() {
            return Err(Fault::Response.into());
        }
        let (bytes, &crc) = data.split_last_chunk().ok_or(Fault::Response)?;
        Ok(Self {
            selector,
            bytes,
            crc,
        })
    }
}
/// Observed polling event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Remote field asserted or removed.
    Field(bool),
    /// NFC-A.
    A,
    /// NFC-B.
    B,
    /// NFC-F.
    F,
    /// NFC-V.
    V,
    /// Unknown modulation, malformed polling request or RF error.
    Unknown,
}
/// One record with no copy of the payload.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Frame<'a> {
    /// Classified event.
    pub kind: Kind,
    /// Raw device timestamp, wrapping at 32 bits.
    pub ticks: u32,
    /// Timestamp converted to nearest microsecond before wrap.
    pub micros: u64,
    /// Receiver gain code, absent on field transitions.
    pub gain: Option<u8>,
    /// Type-A short frame.
    pub short: bool,
    /// Raw firmware error byte.
    pub error: u8,
    /// Frame contents, with controller trailer and timestamp excluded.
    pub bytes: &'a [u8],
}
/// Iterator over a complete ST polling-loop report. Other diagnostic
/// TLVs are skipped. A malformed length terminates the iterator.
pub struct Frames<'a> {
    chip: Chip,
    format: u8,
    rest: &'a [u8],
}
impl<'a> Frames<'a> {
    /// Parse the ST notification payload after the NCI header.
    pub fn parse(chip: Chip, payload: &'a [u8]) -> Result<Self> {
        let (&[format, _, _], rest) = payload.split_first_chunk().ok_or(Fault::Response)?;
        Ok(Self { chip, format, rest })
    }
}
fn time(format: u8, ticks: u32) -> u64 {
    let (num, den) = if format & 0x30 == 0x30 {
        (1024, 259)
    } else {
        (128, 28)
    };
    (u64::from(ticks) * num + den / 2) / den
}
fn classify(code: u8, error: u8, data: &[u8]) -> Kind {
    if error != 0 {
        return Kind::Unknown;
    }
    match code {
        1..=6 | 11 | 13 if matches!(data.first(), Some(0x26 | 0x52)) => Kind::A,
        7 | 12 if data.len() != 3 || data[0] == 5 => Kind::B,
        8 | 9 => Kind::F,
        10 => Kind::V,
        _ => Kind::Unknown,
    }
}
fn frame(chip: Chip, format: u8, tag: u8, body: &[u8]) -> Result<Frame<'_>> {
    let (data, raw) = body.split_last_chunk().ok_or(Fault::Response)?;
    let ticks = u32::from_be_bytes(*raw);
    let mut f = Frame {
        kind: Kind::Field(tag == 0x10),
        ticks,
        micros: time(format, ticks),
        gain: None,
        short: false,
        error: 0,
        bytes: &[],
    };
    if matches!(tag, 0x09 | 0x19) {
        let (&[flags, gain, _, error, size, _], mut bytes) =
            data.split_first_chunk().ok_or(Fault::Response)?;
        let code = flags & 15;
        f.short = code == 1;
        // AOSP: ST54J firmware misreports some short frames as 15.
        if chip == Chip::ST54J && f.short && error == 0 && size == 15 {
            bytes = bytes.get(..1).ok_or(Fault::Response)?;
        }
        f.kind = if tag == 0x19 {
            Kind::Unknown
        } else {
            classify(code, error, bytes)
        };
        f.error = error;
        f.gain = Some(gain >> 4);
        f.bytes = bytes;
    }
    Ok(f)
}
impl<'a> Iterator for Frames<'a> {
    type Item = Result<Frame<'a>>;
    fn next(&mut self) -> Option<Self::Item> {
        while !self.rest.is_empty() {
            let data = core::mem::take(&mut self.rest);
            let Some((&[tag, n], tail)) = data.split_first_chunk() else {
                return Some(Err(Fault::Response.into()));
            };
            let Some((body, tail)) = tail.split_at_checked(n.into()) else {
                return Some(Err(Fault::Response.into()));
            };
            if matches!(tag, 0x09 | 0x10 | 0x11 | 0x19) {
                let result = frame(self.chip, self.format, tag, body);
                if result.is_ok() {
                    self.rest = tail;
                }
                return Some(result);
            }
            self.rest = tail;
        }
        None
    }
}
impl core::iter::FusedIterator for Frames<'_> {}

#[cfg(kani)]
#[kani::proof]
fn timestamp_range() {
    let fmt = kani::any();
    let ticks = kani::any();
    let micros = time(fmt, ticks);
    assert!(micros >= u64::from(ticks) * 3);
    assert!(micros <= u64::from(ticks) * 5);
}
#[cfg(kani)]
#[kani::proof]
fn filter_extent() {
    let bytes = [0; 128];
    let n = usize::from(kani::any::<u8>());
    kani::assume(n <= bytes.len());
    let filter = Filter {
        technology: Technology::A,
        prefix: kani::any(),
        power: kani::any(),
        bytes: &bytes[..n],
        mask: &bytes[..n],
    };
    if let Ok(size) = filter.size() {
        assert!(n > 0);
        assert!(4 + size <= 255);
        let fields = (size - 3) / 2;
        assert_eq!(size, 3 + 2 * fields);
        assert_eq!(fields, if filter.prefix { n } else { n + 2 });
    }
}
