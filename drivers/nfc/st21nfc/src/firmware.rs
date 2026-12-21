//! ST21 and ST54 firmware metadata and update inputs.
//!
//! AOSP: hardware/st/nfc/st21nfc/hal/hal_fd.cc, hal_fd_init,
//! ft_cmd_HwReset, UpdateHandler and UpdateHandlerST54L. Older ST
//! loaders place an authentication command before the image records.
//! The ST54L v3 file starts with a transfer record.
//!
//! Supply externally authenticated images and vendor-approved transition
//! APDUs for the actual loader and production variant. These parsers
//! validate structure and target. Signature verification, key custody
//! and rollback policy belong to the host and the controller's loader.
//! Keep firmware, authorization and response bytes out of diagnostics.
mod update;
use crate::{Invalid, Result, wire};
use nci::{Packet, Tag};
pub use update::{Maintenance, Parameters, Progress, Stage};

/// ST proprietary configuration and mode control.
pub const PROPERTY: u16 = 0xf02;
/// Loader command transport.
pub const APDU: u16 = 0xf04;
/// ST hardware ID in CORE_RESET_NTF.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chip(pub u8);
impl Chip {
    /// Earlier ST21NFCD.
    pub const NFCD_3: Self = Self(3);
    /// ST21NFCD.
    pub const NFCD_4: Self = Self(4);
    /// ST54J.
    pub const ST54J: Self = Self(5);
    /// ST54L.
    pub const ST54L: Self = Self(6);

    /// Update transport known for this hardware.
    pub const fn format(self) -> Option<Format> {
        match self {
            Self::NFCD_3 | Self::NFCD_4 | Self::ST54J => Some(Format::Legacy),
            Self::ST54L => Some(Format::V3),
            _ => None,
        }
    }
}
/// Loader generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    /// Legacy loader with image-supplied authentication record.
    Legacy,
    /// ST54L.
    V3,
}
/// Running firmware after a hardware reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Router {
    /// Chip ID.
    pub chip: Chip,
    /// NCI version.
    pub nci: u8,
    /// Manufacturer identifier.
    pub manufacturer: u8,
    /// Firmware version, most significant component first.
    pub firmware: u32,
    /// Loader revision.
    pub loader: u32,
    /// Customer field revision.
    pub customer: u16,
    /// UWB parameter revision.
    pub uwb: u16,
}
/// Loader after a hardware reset. Credentials are never retained here.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Loader {
    /// Chip ID.
    pub chip: Chip,
    /// Command format.
    pub format: Format,
    /// Active legacy loader revision, if present.
    pub revision: Option<u32>,
}
/// Mode observed in the physical-reset notification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Boot {
    /// Normal operation.
    Router(Router),
    /// Secure boot loader.
    Loader(Loader),
}
impl Boot {
    /// Chip identity, independent of boot mode.
    pub const fn chip(self) -> Chip {
        match self {
            Self::Router(r) => r.chip,
            Self::Loader(l) => l.chip,
        }
    }
    /// Decode a complete, unfragmented CORE_RESET_NTF payload following
    /// hardware reset. Exclude the three-byte NCI header.
    pub fn parse(payload: &[u8]) -> Option<Self> {
        match (payload.first().copied()?, payload.len()) {
            (1, 30..) => {
                let (nci, manufacturer) = wire::reset(payload)?;
                Some(Self::Router(Router {
                    chip: Chip(payload[5]),
                    nci,
                    manufacturer,
                    firmware: u32::from_be_bytes(payload[7..11].try_into().ok()?),
                    loader: u32::from_be_bytes([0, payload[11], payload[12], payload[13]]),
                    uwb: u16::from_be_bytes([payload[26], payload[27]]),
                    customer: u16::from_be_bytes([payload[28], payload[29]]),
                }))
            }
            (0xa1, 57) => {
                let chip = match payload[13] {
                    1 => Chip::ST54J,
                    2 => Chip::NFCD_4,
                    _ => Chip::NFCD_3,
                };
                let mut revision = None;
                for &[a, b, c, marker] in payload[5..17].as_chunks::<4>().0 {
                    if marker == 0xa0 {
                        if revision.is_some() {
                            return None;
                        }
                        revision = Some(u32::from_be_bytes([0, a, b, c]));
                    }
                }
                Some(Self::Loader(Loader {
                    chip,
                    format: Format::Legacy,
                    revision,
                }))
            }
            (0xa2, 65) => Some(Self::Loader(Loader {
                chip: Chip::ST54L,
                format: Format::V3,
                revision: None,
            })),
            _ => None,
        }
    }
}

fn record(bytes: &[u8], code: u16) -> Option<(&[u8], &[u8])> {
    let n = 3 + usize::from(*bytes.get(2)?);
    let (one, rest) = bytes.split_at_checked(n)?;
    let packet = Packet::parse(one).ok()?;
    if packet.more || packet.tag != Tag::Command(code) {
        return None;
    }
    Some((packet.payload, rest))
}
fn command(data: &[u8]) -> bool {
    data.len() <= 255 && iso7816::Command::parse(data).is_ok()
}
fn image(chip: Chip, auth: &[u8]) -> bool {
    // hal_fd_init uses the final byte of the 24-byte legacy envelope
    // as a target discriminator. The host validates the entire record.
    match chip {
        Chip::ST54L => auth.get(1) == Some(&0x35),
        Chip::ST54J => auth.len() == 21 && auth.last() == Some(&0xe9),
        Chip::NFCD_3 | Chip::NFCD_4 => auth.len() == 21 && matches!(auth.last(), Some(0x43 | 0xc7)),
        _ => false,
    }
}
#[derive(Clone, Copy)]
pub(super) struct Records<'a> {
    data: &'a [u8],
    opcode: u16,
    count: usize,
}
impl<'a> Records<'a> {
    fn new(data: &'a [u8], opcode: u16) -> Result<Self> {
        let mut rest = data;
        let mut count = 0;
        while !rest.is_empty() {
            let (bytes, tail) = record(rest, opcode).ok_or(Invalid::Image)?;
            let valid = match opcode {
                APDU => command(bytes),
                PROPERTY => {
                    matches!(bytes,[4,_,_,_,_,n,field @ ..] if usize::from(*n)==field.len())
                }
                _ => false,
            };
            if !valid {
                return Err(Invalid::Image.into());
            }
            rest = tail;
            count += 1;
        }
        if count == 0 {
            return Err(Invalid::Image.into());
        }
        Ok(Self {
            data,
            opcode,
            count,
        })
    }
    pub(super) fn first(self) -> Result<&'a [u8]> {
        record(self.data, self.opcode)
            .map(|v| v.0)
            .ok_or_else(|| Invalid::Image.into())
    }
    pub(super) fn consume(&mut self) -> Result<&'a [u8]> {
        let (data, tail) = record(self.data, self.opcode).ok_or(Invalid::Image)?;
        self.data = tail;
        self.count -= 1;
        Ok(data)
    }
    pub(super) const fn len(self) -> usize {
        self.count
    }
}

/// Preflighted vendor firmware stream. All declared records are
/// checked before the first command can be submitted.
#[derive(Clone, Copy)]
pub struct Image<'a> {
    chip: Chip,
    version: u32,
    auth: Option<&'a [u8]>,
    records: Records<'a>,
}
impl<'a> Image<'a> {
    /// Validate an authenticated file against the intended hardware ID.
    pub fn parse(chip: Chip, bytes: &'a [u8]) -> Result<Self> {
        let (version, tail) = bytes.split_first_chunk::<4>().ok_or(Invalid::Image)?;
        let version = u32::from_be_bytes(*version);
        let mut records = Records::new(tail, APDU)?;
        if !image(chip, records.first()?) {
            return Err(Invalid::Target.into());
        }
        let auth = if chip.format() == Some(Format::Legacy) {
            let auth = records.consume()?;
            if records.len() == 0 {
                return Err(Invalid::Image.into());
            }
            Some(auth)
        } else {
            None
        };
        Ok(Self {
            chip,
            version,
            auth,
            records,
        })
    }
    /// Intended chip.
    pub const fn chip(self) -> Chip {
        self.chip
    }
    /// File version.
    pub const fn version(self) -> u32 {
        self.version
    }
    /// Number of transfer records, excluding authorization.
    pub const fn count(self) -> usize {
        self.records.len()
    }
    /// Compare metadata only. The host decides whether the transition
    /// is permitted, including any rollback protection.
    pub const fn current(self, router: Router) -> bool {
        self.chip.0 == router.chip.0 && self.version == router.firmware
    }
}
/// Vendor transition commands supplied by an authorized provisioning
/// service. Each member is one APDU, excluding NCI framing.
#[derive(Clone, Copy)]
pub enum Transitions<'a> {
    /// Legacy loader. The image itself contains the authentication record.
    Legacy {
        /// Approved application-preserving preparation.
        prepare: &'a [u8],
        /// Approved return to normal mode.
        activate: &'a [u8],
    },
    /// ST54L loader. The provider selects the authorized production
    /// variant, including its external authorization record.
    V3 {
        /// Device-specific authorization.
        authorize: &'a [u8],
        /// Start, prepare the approved region and finish preparation.
        prepare: [&'a [u8]; 3],
        /// Post-image configuration.
        configure: &'a [u8],
        /// Switch to the approved application.
        activate: &'a [u8],
    },
}
/// One preflighted image and its required transition records.
#[derive(Clone, Copy)]
pub struct Patch<'a> {
    pub(super) image: Image<'a>,
    pub(super) steps: Transitions<'a>,
}
impl<'a> Patch<'a> {
    /// Bind the externally verified transition set to the correct
    /// loader generation and validate every APDU before doing I/O.
    pub fn new(image: Image<'a>, steps: Transitions<'a>) -> Result<Self> {
        let good = match steps {
            Transitions::Legacy { prepare, activate }
                if image.chip.format() == Some(Format::Legacy) =>
            {
                command(prepare) && command(activate)
            }
            Transitions::V3 {
                authorize,
                prepare,
                configure,
                activate,
            } if image.chip.format() == Some(Format::V3) => {
                command(authorize)
                    && prepare.into_iter().all(command)
                    && command(configure)
                    && command(activate)
            }
            _ => return Err(Invalid::Target.into()),
        };
        if !good {
            return Err(Invalid::Image.into());
        }
        Ok(Self { image, steps })
    }
}
/// A binary customer parameter file. It starts with a big-endian
/// version followed by complete proprietary configuration packets.
#[derive(Clone, Copy)]
pub struct Customer<'a> {
    version: u16,
    records: Records<'a>,
}
impl<'a> Customer<'a> {
    /// Parse and validate every record.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let (version, rest) = bytes.split_first_chunk::<2>().ok_or(Invalid::Image)?;
        let version = u16::from_be_bytes(*version);
        if version == 0 {
            return Err(Invalid::Image.into());
        }
        Ok(Self {
            version,
            records: Records::new(rest, PROPERTY)?,
        })
    }
    /// Expected revision after a verified reset.
    pub const fn version(self) -> u16 {
        self.version
    }
    /// Number of configuration commands.
    pub const fn count(self) -> usize {
        self.records.len()
    }
}
/// Calibration emitted by the platform's authorized UWB provider.
/// AOSP: ft_CheckUWBConf uses a 100-byte output buffer.
#[derive(Clone, Copy)]
pub struct Uwb<'a>(&'a [u8]);
impl<'a> Uwb<'a> {
    /// Require the leading version field and a transfer-sized body.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        if !(2..=100).contains(&bytes.len()) || bytes.starts_with(&[0, 0]) {
            return Err(Invalid::Image.into());
        }
        Ok(Self(bytes))
    }
    /// Expected UWB revision.
    pub const fn version(self) -> u16 {
        u16::from_be_bytes([self.0[0], self.0[1]])
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(5)]
fn reset_shape() {
    let mut bytes = [0; 65];
    bytes[0] = kani::any();
    bytes[4] = kani::any();
    bytes[5] = kani::any();
    bytes[8] = kani::any();
    bytes[12] = kani::any();
    bytes[13] = kani::any();
    bytes[16] = kani::any();
    let n = usize::from(kani::any::<u8>());
    kani::assume(n <= 65);
    match Boot::parse(&bytes[..n]) {
        Some(Boot::Router(r)) => {
            assert_eq!(bytes[0], 1);
            assert!(n >= 30);
            assert_eq!(n, usize::from(bytes[4]) + 5);
            assert_eq!(r.chip.0, bytes[5]);
        }
        Some(Boot::Loader(l)) if l.format == Format::Legacy => {
            assert_eq!(bytes[0], 0xa1);
            assert_eq!(n, 57);
            let marked = u8::from(bytes[8] == 0xa0)
                + u8::from(bytes[12] == 0xa0)
                + u8::from(bytes[16] == 0xa0);
            assert_eq!(marked, u8::from(l.revision.is_some()));
        }
        Some(Boot::Loader(l)) => {
            assert_eq!(bytes[0], 0xa2);
            assert_eq!(n, 65);
            assert_eq!(l.chip, Chip::ST54L);
        }
        None => {}
    }
}
#[cfg(kani)]
#[kani::proof]
fn transfer_extent() {
    let bytes: [u8; 20] = kani::any();
    if let Some((data, rest)) = record(&bytes, APDU) {
        assert_eq!(bytes[0], 0x2f);
        assert_eq!(bytes[1], 4);
        assert_eq!(data.len(), usize::from(bytes[2]));
        assert_eq!(3 + data.len() + rest.len(), bytes.len());
    }
}
