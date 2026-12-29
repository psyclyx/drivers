//! Qualcomm EDL version, patch and NVM formats of WCN3990 and WCN7850.
//!
//! linux: btqca.h, btqca.c, qca_read_soc_version, qca_tlv_check_data,
//! qca_download_firmware and qca_uart_setup. The caller authenticates
//! files before parsing and owns any writable NVM copy.
use crate::{Fault, Invalid, Result, Unsupported};
use bt_hci::BdAddr;

/// MAX_SIZE_PER_TLV_SEGMENT.
pub const SEGMENT: usize = 243;
/// Speed encoding table in firmware order, through QCA_BAUDRATE_3200000.
const SPEEDS: [u32; 18] = [
    115_200, 57_600, 38_400, 19_200, 9_600, 230_400, 250_000, 460_800, 500_000, 720_000, 921_600,
    1_000_000, 1_250_000, 2_000_000, 3_000_000, 4_000_000, 1_600_000, 3_200_000,
];
/// A rate supported by the EDL baud command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Baud(u8);
impl Baud {
    /// Power-on HCI line speed.
    pub const BOOT: Self = Self(0);
    /// Select the wire code for an exact rate.
    #[must_use]
    pub fn new(rate: u32) -> Option<Self> {
        SPEEDS
            .iter()
            .position(|&s| s == rate)
            .map(|i| Self(i as u8))
    }
    /// Decode a wire speed.
    #[must_use]
    pub const fn parse(code: u8) -> Option<Self> {
        if code <= 17 { Some(Self(code)) } else { None }
    }
    /// EDL baud parameter.
    #[must_use]
    pub const fn code(self) -> u8 {
        self.0
    }
    /// Symbols per second.
    #[must_use]
    pub const fn rate(self) -> u32 {
        SPEEDS[self.0 as usize]
    }
}
fn half(data: &[u8], offset: usize) -> u16 {
    u16::from_le_bytes([data[offset], data[offset + 1]])
}
fn word(data: &[u8], offset: usize) -> u32 {
    u32::from(half(data, offset)) | (u32::from(half(data, offset + 2)) << 16)
}

/// EDL_APP_VER_RES_EVT.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Version {
    /// Product ID.
    pub product: u32,
    /// Current patch revision.
    pub patch: u16,
    /// ROM build.
    pub rom: u16,
    /// SOC ID.
    pub soc: u32,
}
impl Version {
    /// Decode a WCN3990 vendor event's fourteen-byte parameter block.
    pub fn parse(params: &[u8]) -> Result<Self> {
        let [0, 2, data @ ..] = params else {
            return Err(Fault::Reply.into());
        };
        Self::decode(data)
    }
    /// Decode the return parameters of a WCN7850 command completion. The
    /// version follows the status, the echoed request and one more byte.
    pub fn parse_complete(params: &[u8]) -> Result<Self> {
        let [0, 0x19, _, data @ ..] = params else {
            return Err(Fault::Reply.into());
        };
        Self::decode(data)
    }
    fn decode(data: &[u8]) -> Result<Self> {
        if data.len() != 12 {
            return Err(Fault::Reply.into());
        }
        let id = Self {
            product: word(data, 0),
            patch: half(data, 4),
            rom: half(data, 6),
            soc: word(data, 8),
        };
        if id.soc == 0 || id.rom == 0 {
            return Err(Fault::Reply.into());
        }
        Ok(id)
    }
    /// ROM suffix of `crbtfw%02x.tlv` and `crnv%02x.bin`, on WCN7850 of
    /// `hmtbtfw%02x.tlv` and `hmtnv%02x`.
    #[must_use]
    pub const fn suffix(self) -> u8 {
        (((self.rom >> 4) & 0xf0) | (self.rom & 15)) as u8
    }
}

/// Board ID out of a WCN7850 command completion.
/// linux: qca_read_fw_board_id.
#[must_use]
pub const fn board(params: &[u8]) -> Option<u16> {
    match params {
        [0, 0x23, _, high, low, ..] => Some(u16::from_be_bytes([*high, *low])),
        _ => None,
    }
}
/// Firmware label out of a WCN7850 command completion.
/// linux: qca_read_fw_build_info.
#[must_use]
pub fn label(params: &[u8]) -> Option<&[u8]> {
    let [0, 0x20, n, text @ ..] = params else {
        return None;
    };
    text.get(..usize::from(*n))
}

/// Segment response policy carried by the patch header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// Vendor event and command complete.
    Both = 0,
    /// Command complete only.
    SkipVendor = 1,
    /// Vendor event only.
    SkipComplete = 2,
    /// Stream segments up to the last one.
    Stream = 3,
}
impl Mode {
    /// Parse download_mode.
    pub fn parse(code: u8) -> Result<Self> {
        match code {
            0 => Ok(Self::Both),
            1 => Ok(Self::SkipVendor),
            2 => Ok(Self::SkipComplete),
            3 => Ok(Self::Stream),
            _ => Err(Unsupported::Mode(code).into()),
        }
    }
    /// The final chunk always needs the vendor reply, including when
    /// the file ends on a full 243-byte segment.
    #[must_use]
    pub const fn vendor(self, last: bool) -> bool {
        last || matches!(self, Self::Both | Self::SkipComplete)
    }
}

fn take_tlv(bytes: &[u8]) -> Result<(u8, &[u8], &[u8])> {
    let prefix = bytes.get(..4).ok_or(Invalid::Firmware)?;
    let len = (word(prefix, 0) >> 8) as usize;
    let (data, rest) = bytes[4..].split_at_checked(len).ok_or(Invalid::Firmware)?;
    Ok((prefix[0], data, rest))
}
fn whole(bytes: &[u8]) -> Result<(u8, &[u8])> {
    let (kind, data, rest) = take_tlv(bytes)?;
    if !rest.is_empty() || data.is_empty() {
        return Err(Invalid::Firmware.into());
    }
    Ok((kind, data))
}

/// A validated Patch TLV.
#[derive(Debug, Clone, Copy)]
pub struct Patch<'a> {
    bytes: &'a [u8],
    mode: Mode,
    product: u16,
    rom: u16,
    revision: u16,
}
impl<'a> Patch<'a> {
    /// Validate outer extent, inner header and data bounds. Signature
    /// bytes may follow the declared patch data inside the TLV.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let (kind, d) = whole(bytes)?;
        if kind != 1 {
            return Err(Unsupported::Image(kind).into());
        }
        if d.len() < 24 || word(d, 4) == 0 || word(d, 4) as usize > d.len() - 24 {
            return Err(Invalid::Firmware.into());
        }
        Ok(Self {
            bytes,
            mode: Mode::parse(d[10])?,
            product: half(d, 12),
            rom: half(d, 14),
            revision: half(d, 16),
        })
    }
    /// Header product ID.
    #[must_use]
    pub const fn product(self) -> u16 {
        self.product
    }
    /// Header ROM build.
    #[must_use]
    pub const fn rom(self) -> u16 {
        self.rom
    }
    /// Patch revision.
    #[must_use]
    pub const fn revision(self) -> u16 {
        self.revision
    }
    /// Response policy.
    #[must_use]
    pub const fn mode(self) -> Mode {
        self.mode
    }
    /// Full transfer, including the type and length header.
    #[must_use]
    pub const fn bytes(self) -> &'a [u8] {
        self.bytes
    }
    /// Check nonzero target selectors against the current silicon.
    pub fn matches(self, target: Version) -> bool {
        (self.product == 0 || self.product == target.product as u16)
            && (self.rom == 0 || self.rom == target.rom)
    }
}

/// Locations of the editable tags in a Bluetooth NVM TLV.
#[derive(Debug, Default)]
struct Tags {
    address: Option<usize>,
    hci: Option<usize>,
    sleep: Option<usize>,
}
impl Tags {
    fn parse(bytes: &[u8]) -> Result<Self> {
        let (kind, outer) = whole(bytes)?;
        let (data, base) = match kind {
            2 => (outer, 4),
            4 => {
                // Combined Bluetooth and FM image. Validate every section
                // while leaving all non-Bluetooth contents byte-for-byte.
                let (id, bt, mut rest) = take_tlv(outer)?;
                if id != 2 || bt.is_empty() {
                    return Err(Invalid::Firmware.into());
                }
                while !rest.is_empty() {
                    let (id, _, remaining) = take_tlv(rest)?;
                    if id == 2 {
                        return Err(Invalid::Firmware.into());
                    }
                    rest = remaining;
                }
                (bt, 8)
            }
            tag => return Err(Unsupported::Image(tag).into()),
        };
        let mut tags = Self::default();
        let mut p = 0;
        while p < data.len() {
            let header = data.get(p..p + 12).ok_or(Invalid::Firmware)?;
            let id = half(header, 0);
            let n = usize::from(half(header, 2));
            p += 12;
            if n > data.len() - p {
                return Err(Invalid::Firmware.into());
            }
            let location = base + p;
            match id {
                2 if n == 6 && tags.address.is_none() => tags.address = Some(location),
                17 if n >= 3 && tags.hci.is_none() => tags.hci = Some(location),
                27 if n >= 1 && tags.sleep.is_none() => tags.sleep = Some(location),
                2 | 17 | 27 => return Err(Invalid::Firmware.into()),
                _ => {}
            }
            p += n;
        }
        Ok(tags)
    }
}
/// Place of the line speed in the HCI tag.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum Layout {
    Wcn7850 = 1,
    Wcn3990 = 2,
}
/// Validated NVM for one specific line configuration.
#[derive(Clone, Copy, Debug)]
pub struct Nvm<'a> {
    bytes: &'a [u8],
    factory: Option<BdAddr>,
    baud: Baud,
    ibs: bool,
    layout: Layout,
}
impl<'a> Nvm<'a> {
    /// Validate the entire file before modifying any byte. WCN3990
    /// stores baud in HCI tag byte two. Set sleep flags in both tags.
    pub fn prepare(bytes: &'a mut [u8], baud: Baud, ibs: bool) -> Result<Self> {
        Self::edit(bytes, baud, ibs, Layout::Wcn3990)
    }
    /// The same for WCN7850, which stores baud in HCI tag byte one.
    pub fn prepare_wcn7850(bytes: &'a mut [u8], baud: Baud, ibs: bool) -> Result<Self> {
        Self::edit(bytes, baud, ibs, Layout::Wcn7850)
    }
    fn edit(bytes: &'a mut [u8], baud: Baud, ibs: bool, layout: Layout) -> Result<Self> {
        let tags = Tags::parse(bytes)?;
        let factory = tags.address.and_then(|i| BdAddr::from_wire(&bytes[i..]));
        if let Some(i) = tags.hci {
            bytes[i] = (bytes[i] & 0x7f) | (u8::from(ibs) << 7);
            bytes[i + layout as usize] = baud.code();
        }
        if let Some(i) = tags.sleep {
            bytes[i] = (bytes[i] & !1) | u8::from(ibs);
        }
        Ok(Self {
            bytes,
            factory,
            baud,
            ibs,
            layout,
        })
    }
    pub(crate) const fn layout(self) -> Layout {
        self.layout
    }
    /// NVM default to check against the public controller address.
    #[must_use]
    pub const fn factory(self) -> Option<BdAddr> {
        self.factory
    }
    /// Full transfer including any companion sections.
    #[must_use]
    pub const fn bytes(self) -> &'a [u8] {
        self.bytes
    }
    /// Requested operational speed.
    #[must_use]
    pub const fn baud(self) -> Baud {
        self.baud
    }
    /// In-band sleep policy written to the image.
    #[must_use]
    pub const fn ibs(self) -> bool {
        self.ibs
    }
}
