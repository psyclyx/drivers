//! Checked, allocation-free WMFW and WMDR parsers.
//!
//! linux: wmfw.h, wm_adsp.c (wm_coeff_parse_alg, wm_coeff_parse_coeff,
//! wm_adsp_load, wm_adsp_load_coeff) and cl_dsp.c (cl_dsp_firmware_parse,
//! cl_dsp_coeff_file_parse). Headers use little-endian fields. Payload
//! words stay in their original bus order.

/// Structural or semantic image failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Image ended inside a header, payload or padded string.
    Short,
    /// Wrong image signature or header length.
    Header,
    /// Unsupported target, API revision or format version.
    Version,
    /// Unknown or non-RAM data block.
    Region(u16),
    /// Empty, unaligned, overflowing or out-of-RAM transfer.
    Range,
    /// Coefficient file and algorithm major versions disagree.
    Revision,
    /// Algorithm list is missing its terminator, invalid or ambiguous.
    Directory,
    /// Supplied algorithm storage is too small.
    Capacity,
    /// Algorithm is not loaded.
    Algorithm(u32),
    /// Named control is absent.
    Control,
}
/// Pure image operation.
pub type Result<T> = core::result::Result<T, Error>;

/// WMFW memory space. Packed X and Y have three bytes per DSP word.
/// The unpacked views use four. A program word occupies five bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Space {
    /// Unpacked 24-bit X data.
    X = 5,
    /// Unpacked 24-bit Y data.
    Y = 6,
    /// Packed instructions.
    Program = 16,
    /// Packed X data.
    PackedX = 17,
    /// Packed Y data.
    PackedY = 18,
}
impl Space {
    /// Compare one register word. The top byte of an unpacked X or Y
    /// register may be sign-extended on a read. Packed views have no
    /// padding between adjacent words.
    pub const fn matches(self, got: [u8; 4], want: [u8; 4]) -> bool {
        let mask = match self {
            Self::X | Self::Y => 0x00ff_ffff,
            Self::PackedX | Self::PackedY | Self::Program => u32::MAX,
        };
        (u32::from_be_bytes(got) ^ u32::from_be_bytes(want)) & mask == 0
    }
    /// Decode only known RAM spaces. Absolute blocks cannot touch device registers.
    pub const fn parse(code: u16) -> Result<Self> {
        match code {
            5 => Ok(Self::X),
            6 => Ok(Self::Y),
            16 => Ok(Self::Program),
            17 => Ok(Self::PackedX),
            18 => Ok(Self::PackedY),
            _ => Err(Error::Region(code)),
        }
    }
}

#[derive(Clone, Copy)]
struct Cursor<'a>(&'a [u8]);
impl<'a> Cursor<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let (bytes, rest) = self.0.split_at_checked(n).ok_or(Error::Short)?;
        self.0 = rest;
        Ok(bytes)
    }
    fn le16(&mut self) -> Result<u16> {
        Ok(u16::from_le_bytes(
            self.take(2)?.try_into().map_err(|_| Error::Short)?,
        ))
    }
    fn le32(&mut self) -> Result<u32> {
        Ok(u32::from_le_bytes(
            self.take(4)?.try_into().map_err(|_| Error::Short)?,
        ))
    }
    fn padded(&mut self, n: usize) -> Result<&'a [u8]> {
        let data = self.take(n)?;
        self.take(n.wrapping_neg() & 3)?;
        Ok(data)
    }
    // A metadata string includes its length field when rounded to a word.
    fn string(&mut self, wide: bool) -> Result<&'a [u8]> {
        let n = if wide {
            self.le16()? as usize
        } else {
            self.take(1)?[0] as usize
        };
        let text = self.take(n)?;
        self.take((n + if wide { 2 } else { 1 }).wrapping_neg() & 3)?;
        Ok(text)
    }
}

/// A control described by an algorithm metadata record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Control<'a> {
    /// Parent algorithm.
    pub id: u32,
    /// Qualified DSP memory space.
    pub space: Space,
    /// Offset in DSP words relative to the algorithm.
    pub offset: u16,
    /// Symbol name, borrowed from WMFW.
    pub name: &'a [u8],
    /// Control type, including acknowledged and event controls.
    pub kind: u16,
    /// WMFW_CTL_FLAG bits.
    pub flags: u16,
    /// Size in bytes.
    pub len: u32,
}
impl<'a> Control<'a> {
    /// WMFW_CTL_TYPE_ACKED. A nonzero 24-bit value is cleared by the DSP.
    pub const ACKNOWLEDGED: u16 = 0x1000;
    /// WMFW_CTL_TYPE_HOSTEVENT. Reserved for firmware lifecycle events.
    pub const HOST_EVENT: u16 = 0x1001;

    /// A complete readable value in the register representation.
    pub const fn readable(self, len: usize) -> bool {
        self.flags & 1 != 0 && len == self.len as usize
    }
    /// A readable, nonvolatile value suitable for ordinary readback.
    pub const fn stable(self) -> bool {
        self.flags & 5 == 1
    }
    /// A complete writable value with no event protocol.
    pub const fn writable(self, len: usize) -> bool {
        self.kind < Self::ACKNOWLEDGED && self.flags & 2 != 0 && len == self.len as usize
    }
    /// A volatile, readable and writable control occupying one unpacked
    /// 24-bit data word. linux: wm_adsp_check_coeff_flags in wm_adsp.c.
    const fn event_word(self) -> bool {
        self.len == 4 && matches!(self.space, Space::X | Space::Y) && self.flags & 7 == 7
    }
    /// User event with explicit acknowledgement. The SYS flag reserves
    /// the control for firmware and disallows ordinary user events.
    pub const fn acknowledged(self) -> bool {
        self.kind == Self::ACKNOWLEDGED && self.event_word() && self.flags & 0x8000 == 0
    }
    /// Firmware lifecycle event with explicit acknowledgement.
    pub const fn host_event(self) -> bool {
        self.kind == Self::HOST_EVENT && self.event_word() && self.flags & 0x8000 != 0
    }

    fn parse(id: u32, r: &mut Cursor<'a>) -> Result<Self> {
        let offset = r.le16()?;
        let space = Space::parse(r.le16()?)?;
        let len = r.le32()? as usize;
        let mut body = Cursor(r.take(len)?);
        let name = body.string(false)?;
        body.string(false)?;
        body.string(true)?;
        let kind = body.le16()?;
        let flags = body.le16()?;
        let len = body.le32()?;
        Ok(Self {
            id,
            space,
            offset,
            name,
            kind,
            flags,
            len,
        })
    }
}

/// Descriptor block and its controls.
#[derive(Clone, Copy, Debug)]
pub struct Metadata<'a> {
    /// Algorithm identifier.
    pub id: u32,
    /// Algorithm name.
    pub name: &'a [u8],
    count: u32,
    records: &'a [u8],
}
impl<'a> Metadata<'a> {
    fn parse(mut r: Cursor<'a>) -> Result<Self> {
        let id = r.le32()?;
        let name = r.string(false)?;
        r.string(true)?;
        let count = r.le32()?;
        // At least a fixed eight-byte record header per descriptor.
        if count as usize > r.0.len() / 8 {
            return Err(Error::Short);
        }
        Ok(Self {
            id,
            name,
            count,
            records: r.0,
        })
    }
    /// Visit descriptors in file order. An error ends the walk.
    pub fn controls(self) -> impl Iterator<Item = Result<Control<'a>>> {
        let mut r = Cursor(self.records);
        let mut count = self.count;
        core::iter::from_fn(move || {
            count = count.checked_sub(1)?;
            let control = Control::parse(self.id, &mut r);
            if control.is_err() {
                count = 0;
            }
            Some(control)
        })
    }
}
/// One WMFW record.
#[derive(Clone, Copy, Debug)]
pub enum Region<'a> {
    /// Memory payload in bus order.
    Ram {
        /// Destination memory.
        space: Space,
        /// Offset from start of memory in DSP words.
        offset: u32,
        /// Complete register words.
        bytes: &'a [u8],
    },
    /// Algorithm descriptors.
    Algorithm(Metadata<'a>),
    /// Informational name, text or metadata.
    Info(&'a [u8]),
}
impl<'a> Region<'a> {
    fn parse(r: &mut Cursor<'a>) -> Result<Self> {
        let header = r.le32()?;
        let len = r.le32()? as usize;
        let bytes = r.padded(len)?;
        let offset = header & 0xff_ffff;
        Ok(match (header >> 24) as u16 {
            0xfc | 0xfe | 0xff => Self::Info(bytes),
            0xf2 => Self::Algorithm(Metadata::parse(Cursor(bytes))?),
            kind => Self::Ram {
                space: Space::parse(kind)?,
                offset,
                bytes,
            },
        })
    }
}

/// Borrowed HALO WMFW image.
#[derive(Clone, Copy, Debug)]
pub struct Firmware<'a> {
    /// HALO API revision.
    pub api: u16,
    body: &'a [u8],
}
impl<'a> Firmware<'a> {
    /// Validate the complete file, including all nested descriptor lengths,
    /// before a load can start. File authentication belongs to the host.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let mut r = Cursor(bytes);
        if r.take(4)? != b"WMFW" || r.le32()? != 40 {
            return Err(Error::Header);
        }
        let api = r.le16()?;
        if r.take(2)? != [4, 3] {
            return Err(Error::Version);
        }
        r.take(28)?;
        let image = Self { api, body: r.0 };
        let mut ram = false;
        for region in image.regions() {
            match region? {
                Region::Algorithm(a) => {
                    for c in a.controls() {
                        c?;
                    }
                }
                Region::Ram { bytes, .. } => {
                    if bytes.is_empty() || !bytes.len().is_multiple_of(4) {
                        return Err(Error::Range);
                    }
                    ram = true;
                }
                Region::Info(_) => {}
            }
        }
        if !ram {
            return Err(Error::Short);
        }
        Ok(image)
    }
    /// Visit the memory and metadata blocks without copying payloads.
    pub fn regions(self) -> impl Iterator<Item = Result<Region<'a>>> {
        let mut r = Cursor(self.body);
        core::iter::from_fn(move || {
            if r.0.is_empty() {
                return None;
            }
            let region = Region::parse(&mut r);
            if region.is_err() {
                r.0 = &[];
            }
            Some(region)
        })
    }
    /// Resolve a named control, using the device's algorithm-ID mask.
    pub fn control(self, id: u32, mask: u32, space: Space, name: &[u8]) -> Result<Control<'a>> {
        for region in self.regions() {
            if let Region::Algorithm(a) = region?
                && (a.id ^ id) & mask == 0
            {
                for c in a.controls() {
                    let c = c?;
                    if c.space == space && c.name == name {
                        return Ok(c);
                    }
                }
            }
        }
        Err(Error::Control)
    }
}

/// A WMDR coefficient payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Block<'a> {
    /// Memory space.
    pub space: Space,
    /// Byte offset from the algorithm's start.
    pub offset: u16,
    /// Parent algorithm ID.
    pub id: u32,
    /// 24-bit algorithm version after removing the low reserved byte.
    pub version: u32,
    /// Declared sample rate.
    pub rate: u32,
    /// Complete register words.
    pub bytes: &'a [u8],
}
impl<'a> Block<'a> {
    fn parse(r: &mut Cursor<'a>) -> Result<Option<Self>> {
        let offset = r.le16()?;
        let kind = r.le16()?;
        let id = r.le32()?;
        let version = r.le32()? >> 8;
        let rate = r.le32()?;
        let len = r.le32()? as usize;
        let bytes = r.padded(len)?;
        if matches!(kind, 0xfc00 | 0xfe00 | 0xff00) {
            return Ok(None);
        }
        let space = Space::parse(kind)?;
        if space == Space::Program || len == 0 || !len.is_multiple_of(4) {
            return Err(Error::Range);
        }
        Ok(Some(Self {
            space,
            offset,
            id,
            version,
            rate,
            bytes,
        }))
    }
}

/// Borrowed WMDR tuning file.
#[derive(Clone, Copy, Debug)]
pub struct Coefficients<'a> {
    /// Associated firmware revision. Linux allows a version mismatch
    /// here and checks the individual target algorithms.
    pub firmware: u32,
    /// Core API revision.
    pub api: u32,
    /// Target core ID.
    pub core: u8,
    body: &'a [u8],
}
impl<'a> Coefficients<'a> {
    /// Validate v1 framing and all block lengths.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let mut r = Cursor(bytes);
        if r.take(4)? != b"WMDR" || r.le32()? != 16 {
            return Err(Error::Header);
        }
        let revision = r.le32()?;
        if revision >> 24 != 1 {
            return Err(Error::Version);
        }
        let core = r.le32()?;
        let file = Self {
            firmware: revision & 0xff_ffff,
            api: core & 0xff_ffff,
            core: (core >> 24) as u8,
            body: r.0,
        };
        let mut data = false;
        for item in file.blocks() {
            item?;
            data = true;
        }
        if !data {
            return Err(Error::Short);
        }
        Ok(file)
    }
    /// Visit data blocks, skipping informational text.
    pub fn blocks(self) -> impl Iterator<Item = Result<Block<'a>>> {
        let mut r = Cursor(self.body);
        core::iter::from_fn(move || {
            while !r.0.is_empty() {
                match Block::parse(&mut r) {
                    Ok(None) => {}
                    Ok(Some(block)) => return Some(Ok(block)),
                    Err(e) => {
                        r.0 = &[];
                        return Some(Err(e));
                    }
                }
            }
            None
        })
    }
}
