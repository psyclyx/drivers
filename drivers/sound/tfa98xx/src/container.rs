//! The tuning file (`tfa98xx.cnt`).
//!
//! A container lists the amplifiers of a board. Each has initial settings
//! and named profiles with register settings and messages for the DSP
//! that runs the speaker protection. A profile's items after its
//! [`Item::Default`] marker undo it when another profile takes over.
//!
//! [`Container::parse`] decodes the whole file once, so a container that
//! parses has no malformed list, file or volume step left in it.
//!
//! linux: tfa98xx_parameters.h, tfa_container_v6.c.
use crate::{Error, Field, Invalid, Result, regs};

/// Largest container. linux: TFA_MAX_CNT_LENGTH.
pub const MAX: usize = 256 * 1024;
const HEADER: usize = 46;
const FILE_HEADER: usize = 36;
/// linux: sizeof(struct nxpTfaSpkHeader) + sizeof(struct nxpTfaFWVer).
const SPEAKER_HEADER: usize = FILE_HEADER + 37 + 3;

/// What does not decode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Malformed {
    /// Longer than [`MAX`], or shorter than its own size field.
    Length,
    /// Not a container.
    Magic,
    /// The checksum does not match.
    Checksum,
    /// A sub-version Linux refuses.
    Version,
    /// A list or item runs past the end.
    Bounds,
    /// A message is not a whole number of words.
    Message,
}
const fn bad<T>(m: Malformed) -> Result<T> {
    Err(Error::Invalid(Invalid::Container(m)))
}
const BOUNDS: Error = Error::Invalid(Invalid::Container(Malformed::Bounds));

fn part(b: &[u8], at: usize, n: usize) -> Result<&[u8]> {
    at.checked_add(n)
        .and_then(|end| b.get(at..end))
        .ok_or(BOUNDS)
}
fn le16(b: &[u8], at: usize) -> Result<u16> {
    match part(b, at, 2)? {
        &[a, b] => Ok(u16::from_le_bytes([a, b])),
        _ => Err(BOUNDS),
    }
}
fn le32(b: &[u8], at: usize) -> Result<u32> {
    match part(b, at, 4)? {
        &[a, b, c, d] => Ok(u32::from_le_bytes([a, b, c, d])),
        _ => Err(BOUNDS),
    }
}
fn byte(b: &[u8], at: usize) -> Result<u8> {
    b.get(at).copied().ok_or(BOUNDS)
}

/// A descriptor: a type and the place of its data.
#[derive(Clone, Copy, Debug)]
struct Link {
    kind: u8,
    at: usize,
}
impl Link {
    fn read(b: &[u8], at: usize) -> Result<Self> {
        let v = le32(b, at)?;
        Ok(Self {
            kind: (v >> 24) as u8,
            at: (v & 0xff_ffff) as usize,
        })
    }
}

/// linux: enum nxpTfaDescriptorType.
mod kind {
    pub(super) const DEVICE: u8 = 0;
    pub(super) const PROFILE: u8 = 1;
    pub(super) const REGISTER: u8 = 2;
    pub(super) const FILE: u8 = 4;
    pub(super) const PATCH: u8 = 5;
    pub(super) const INPUT_SELECT: u8 = 8;
    pub(super) const SENSES_DELAY: u8 = 15;
    pub(super) const BITFIELD: u8 = 16;
    pub(super) const DEFAULT: u8 = 17;
    pub(super) const COMMAND: u8 = 21;
    pub(super) const MBDRC: u8 = 22;
    pub(super) const FILTER: u8 = 23;
    pub(super) const NO_INIT: u8 = 24;
    pub(super) const FWK_USE_CASE: u8 = 27;
    pub(super) const VDDP_CONFIG: u8 = 28;
}

/// A message for the host's audio DSP: 24-bit big-endian words, the first
/// of them the command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Message<'a> {
    /// Command word: channel, module and parameter.
    pub command: [u8; 3],
    body: Body<'a>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Body<'a> {
    /// 24-bit big-endian words.
    Packed(&'a [u8]),
    /// 32-bit little-endian words.
    Wide(&'a [u8]),
}
impl<'a> Message<'a> {
    fn packed(b: &'a [u8]) -> Result<Self> {
        match b.split_first_chunk() {
            Some((command, rest)) if rest.len().is_multiple_of(3) => Ok(Self {
                command: *command,
                body: Body::Packed(rest),
            }),
            _ => bad(Malformed::Message),
        }
    }
    /// Bytes [`write`](Self::write) produces.
    pub const fn len(&self) -> usize {
        3 + match self.body {
            Body::Packed(b) => b.len(),
            Body::Wide(b) => b.len() / 4 * 3,
        }
    }
    /// Never: there is always a command.
    pub const fn is_empty(&self) -> bool {
        false
    }
    /// Encode into the front of `out`. `None` if it is too short.
    /// linux: create_dsp_buffer_msg.
    pub fn write(&self, out: &mut [u8]) -> Option<usize> {
        let n = self.len();
        let (command, rest) = out.get_mut(..n)?.split_first_chunk_mut()?;
        *command = self.command;
        match self.body {
            Body::Packed(b) => rest.copy_from_slice(b),
            Body::Wide(b) => {
                for (to, from) in rest
                    .as_chunks_mut::<3>()
                    .0
                    .iter_mut()
                    .zip(b.as_chunks::<4>().0)
                {
                    for (t, f) in to.iter_mut().zip(from.iter().take(3).rev()) {
                        *t = *f;
                    }
                }
            }
        }
        Some(n)
    }
}

/// An embedded file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum File<'a> {
    /// One message: a generic message, a speaker model or a DRC table.
    Message(Message<'a>),
    /// Volume steps.
    Volume(Steps<'a>),
    /// Comments of the tuning tool.
    Info,
    /// A file for the parts with an internal DSP. Its identifier.
    Other([u8; 2]),
}
impl<'a> File<'a> {
    /// linux: tfaContWriteFile_v6.
    fn read(b: &'a [u8], at: usize) -> Result<Self> {
        let room = le32(b, at + 4)? as usize;
        let data = part(b, at + 8, room)?;
        let id = [byte(data, 0)?, byte(data, 1)?];
        let size = le16(data, 6)? as usize;
        let data = data.get(..size).ok_or(BOUNDS)?;
        let rest = |n: usize| data.get(n..).ok_or(BOUNDS);
        match &id {
            b"MG" => Ok(Self::Message(Message::packed(rest(FILE_HEADER)?)?)),
            b"SP" => Ok(Self::Message(Message::packed(rest(SPEAKER_HEADER)?)?)),
            b"DR" if byte(data, 2)? == b'3' => {
                let mut m = Message::packed(rest(FILE_HEADER + 3)?)?;
                // These parts never report a configured DSP, so Linux
                // always asks for the variant that resets the filters.
                // linux: tfaContWriteDrcFile_v6.
                m.command[2] = SET_MBDRC;
                Ok(Self::Message(m))
            }
            b"VP" => {
                let steps = Steps {
                    count: byte(data, FILE_HEADER + 3)?,
                    data: rest(FILE_HEADER + 4)?,
                };
                steps.check()?;
                Ok(Self::Volume(steps))
            }
            b"IN" => Ok(Self::Info),
            _ => Ok(Self::Other(id)),
        }
    }
}
/// linux: SB_PARAM_SET_MBDRC.
const SET_MBDRC: u8 = 0x07;

/// The steps of a volume file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Steps<'a> {
    count: u8,
    data: &'a [u8],
}
impl<'a> Steps<'a> {
    /// How many there are.
    pub const fn count(&self) -> u8 {
        self.count
    }
    fn check(&self) -> Result<()> {
        let mut rest = self.data;
        for _ in 0..self.count {
            (_, rest) = Step::read(rest)?;
        }
        Ok(())
    }
    /// One step. linux: tfaContGetRegForVstep.
    pub fn get(&self, index: u8) -> Result<Step<'a>> {
        if index >= self.count {
            return Err(Error::Invalid(Invalid::Step(index)));
        }
        let mut rest = self.data;
        for _ in 0..index {
            (_, rest) = Step::read(rest)?;
        }
        Ok(Step::read(rest)?.0)
    }
}
/// One volume step: messages, then fields.
/// linux: tfaContWriteVstepMax2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step<'a> {
    fields: &'a [u8],
    count: u8,
    messages: &'a [u8],
}
impl<'a> Step<'a> {
    fn read(b: &'a [u8]) -> Result<(Self, &'a [u8])> {
        let fields = part(b, 1, usize::from(byte(b, 0)?) * 4)?;
        let rest = b.get(1 + fields.len()..).ok_or(BOUNDS)?;
        let count = byte(rest, 0)?;
        let messages = rest.get(1..).ok_or(BOUNDS)?;
        let mut left = messages;
        for _ in 0..count {
            (_, left) = Self::message(left)?;
        }
        let used = messages.len() - left.len();
        Ok((
            Self {
                fields,
                count,
                messages: part(messages, 0, used)?,
            },
            left,
        ))
    }
    /// `None` for a comment of the tuning tool, whose length is in bytes.
    fn message(b: &'a [u8]) -> Result<(Option<Message<'a>>, &'a [u8])> {
        let head = part(b, 0, 4)?;
        let words = usize::from(byte(head, 1)?) << 16
            | usize::from(byte(head, 2)?) << 8
            | usize::from(byte(head, 3)?);
        let info = byte(head, 0)? == 3;
        let body = part(b, 4, if info { words } else { words * 3 })?;
        let rest = b.get(4 + body.len()..).ok_or(BOUNDS)?;
        let message = if info {
            None
        } else {
            Some(Message::packed(body)?)
        };
        Ok((message, rest))
    }
    /// Field settings, in write order. Unlike the rest of the file these
    /// are big-endian.
    pub fn fields(&self) -> impl Iterator<Item = (Field, u16)> + use<'a> {
        self.fields
            .as_chunks::<4>()
            .0
            .iter()
            // linux writes the low byte of the value only.
            .map(|&[a, b, _, v]| (Field(u16::from_be_bytes([a, b])), u16::from(v)))
    }
    /// DSP messages.
    pub fn messages(&self) -> impl Iterator<Item = Message<'a>> + use<'a> {
        let mut rest = self.messages;
        (0..self.count).filter_map(move |_| {
            let (m, left) = Self::message(rest).ok()?;
            rest = left;
            m
        })
    }
}

/// An entry of a device or profile list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Item<'a> {
    /// Set a bit field.
    Field(Field, u16),
    /// Replace the masked bits of a register.
    Register {
        /// Address.
        address: u8,
        /// Bits to write.
        value: u16,
        /// Bits to replace.
        mask: u16,
    },
    /// An embedded file.
    File(File<'a>),
    /// A DSP message.
    Message(Message<'a>),
    /// The settings that follow restore what the profile changed.
    Default,
    /// A filter for the DSP, in the tool's own form.
    Filter,
    /// Leave the registers as they are on a cold start.
    NoInit,
    /// A profile of the device.
    Profile,
    /// An entry with no meaning for these parts. Its type.
    Other(u8),
}
impl<'a> Item<'a> {
    fn read(b: &'a [u8], link: Link) -> Result<Self> {
        let at = link.at;
        Ok(match link.kind {
            kind::BITFIELD => Self::Field(Field(le16(b, at + 2)?), le16(b, at)?),
            kind::REGISTER => Self::Register {
                address: byte(b, at)?,
                value: le16(b, at + 1)?,
                mask: le16(b, at + 3)?,
            },
            kind::FILE => Self::File(File::read(b, at)?),
            // A firmware patch for the internal DSP of other parts.
            kind::PATCH => Self::File(File::Other(*b"PA")),
            kind::COMMAND => {
                let n = usize::from(le16(b, at)?);
                Self::Message(Message::packed(part(b, at + 2, n)?)?)
            }
            // linux: nxpTfaMsg_t. The command bytes are reversed.
            kind::INPUT_SELECT..=kind::SENSES_DELAY
            | kind::MBDRC
            | kind::FWK_USE_CASE
            | kind::VDDP_CONFIG => {
                let head = part(b, at, 4)?;
                Self::Message(Message {
                    command: [byte(head, 3)?, byte(head, 2)?, byte(head, 1)?],
                    body: Body::Wide(part(b, at + 4, usize::from(byte(head, 0)?) * 4)?),
                })
            }
            kind::DEFAULT => Self::Default,
            kind::FILTER => Self::Filter,
            kind::NO_INIT => Self::NoInit,
            kind::PROFILE => Self::Profile,
            k => Self::Other(k),
        })
    }
}

/// A run of descriptors.
#[derive(Clone, Copy, Debug)]
struct List<'a> {
    file: &'a [u8],
    at: usize,
    count: usize,
}
impl<'a> List<'a> {
    fn links(self) -> impl Iterator<Item = Result<Link>> + use<'a> {
        (0..self.count).map(move |i| Link::read(self.file, self.at + i * 4))
    }
    fn items(self) -> impl Iterator<Item = Item<'a>> + use<'a> {
        // Checked by `Container::parse`, so nothing is skipped here.
        self.links()
            .filter_map(move |l| Item::read(self.file, l.ok()?).ok())
    }
    fn check(self) -> Result<()> {
        for l in self.links() {
            Item::read(self.file, l?)?;
        }
        Ok(())
    }
}
fn name(b: &[u8], link: Link) -> Result<&[u8]> {
    let s = b.get(link.at..).ok_or(BOUNDS)?;
    let n = s.iter().position(|&c| c == 0).ok_or(BOUNDS)?;
    Ok(&s[..n])
}

/// A checked container.
#[derive(Clone, Copy, Debug)]
pub struct Container<'a> {
    file: &'a [u8],
    devices: usize,
}
impl<'a> Container<'a> {
    /// Check the header, checksum, every list and every item.
    /// linux: tfa_load_cnt_v6, tfaContCrcCheckContainer_v6.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() > MAX {
            return bad(Malformed::Length);
        }
        if part(bytes, 0, 2)? != b"PM" {
            return bad(Malformed::Magic);
        }
        let size = le32(bytes, 6)? as usize;
        let Some(file) = bytes.get(..size).filter(|f| f.len() >= HEADER) else {
            return bad(Malformed::Length);
        };
        if !hw::crc32::le(!0, &file[14..]) != le32(file, 10)? {
            return bad(Malformed::Checksum);
        }
        if file[4] != b'0' && file[5] != b'1' {
            return bad(Malformed::Version);
        }
        let c = Self {
            file,
            devices: usize::from(le16(file, 40)?),
        };
        for i in 0..c.devices {
            if let Some(d) = c.read_device(i)? {
                name(file, d.name)?;
                d.list.check()?;
                for l in d.list.links() {
                    let l = l?;
                    if l.kind == kind::PROFILE {
                        let p = Profile::read(file, l)?;
                        name(file, p.name)?;
                        p.list.check()?;
                    }
                }
            }
        }
        Ok(c)
    }
    fn read_device(&self, index: usize) -> Result<Option<Device<'a>>> {
        let l = Link::read(self.file, HEADER + index * 4)?;
        if l.kind != kind::DEVICE {
            return Ok(None);
        }
        Ok(Some(Device {
            address: byte(self.file, l.at + 2)?,
            name: Link::read(self.file, l.at + 8)?,
            list: List {
                file: self.file,
                at: l.at + 12,
                count: usize::from(byte(self.file, l.at)?),
            },
        }))
    }
    /// The amplifiers.
    pub fn devices(&self) -> impl Iterator<Item = Device<'a>> + use<'a> {
        let c = *self;
        (0..c.devices).filter_map(move |i| c.read_device(i).ok().flatten())
    }
    /// The amplifier at a 7-bit address. linux: tfa_cont_get_idx.
    pub fn device(&self, address: i2c::Addr) -> Option<Device<'a>> {
        self.devices()
            .find(|d| address.seven_bit() == Some(d.address))
    }
    /// The profile index for a use and a rate, for every amplifier. The
    /// first amplifier names the uses. The others hold their part of a use
    /// at the same index, often under another name.
    /// linux: tfa98xx_container_loaded, tfa98xx_set_profile.
    pub fn find(&self, base: &[u8], rate: u32) -> Option<u8> {
        self.devices().next()?.find(base, rate)
    }
}

/// One amplifier's settings.
#[derive(Clone, Copy, Debug)]
pub struct Device<'a> {
    /// I²C address.
    pub address: u8,
    name: Link,
    list: List<'a>,
}
impl<'a> Device<'a> {
    /// Name, without encoding.
    pub fn name(&self) -> &'a [u8] {
        name(self.list.file, self.name).unwrap_or_default()
    }
    /// Entries in write order.
    pub fn items(&self) -> impl Iterator<Item = Item<'a>> + use<'a> {
        self.list.items()
    }
    /// Profiles in index order.
    pub fn profiles(&self) -> impl Iterator<Item = Profile<'a>> + use<'a> {
        let file = self.list.file;
        self.list.links().filter_map(move |l| {
            l.ok()
                .filter(|l| l.kind == kind::PROFILE)
                .and_then(|l| Profile::read(file, l).ok())
        })
    }
    /// A profile by index. linux: tfaContGetDevProfList_v6.
    pub fn profile(&self, index: u8) -> Result<Profile<'a>> {
        self.profiles()
            .nth(usize::from(index))
            .ok_or(Error::Invalid(Invalid::Profile(index)))
    }
    /// The sample rate a profile runs at. linux: tfa98xx_get_profile_sr_v6.
    pub fn rate(&self, profile: &Profile<'a>) -> Option<u32> {
        let code = |i: Item<'a>| match i {
            Item::Field(f, v) if f == regs::AUDFS => Some(v),
            _ => None,
        };
        match profile
            .settings()
            .find_map(code)
            .or_else(|| self.settings().find_map(code))
        {
            Some(v) => RATES.get(usize::from(v)).copied(),
            None => Some(48_000),
        }
    }
    /// The profile for a use and a rate. Profiles of one use share the
    /// name up to the first dot, and the last match counts.
    /// linux: add_sr_to_profile, get_profile_id_for_sr.
    pub fn find(&self, base: &[u8], rate: u32) -> Option<u8> {
        self.profiles()
            .zip(0..=u8::MAX)
            .filter(|(p, _)| p.base() == base && self.rate(p) == Some(rate))
            .last()
            .map(|(_, i)| i)
    }
    /// Entries before the first file or profile. linux:
    /// tfaContWriteRegsDev_v6_v6.
    pub fn settings(&self) -> impl Iterator<Item = Item<'a>> + use<'a> {
        self.items()
            .take_while(|i| !matches!(i, Item::File(_) | Item::Profile))
    }
    /// Give every message a cold start needs to `f`, in order.
    /// linux: tfaContWriteFile_v6s, tfaContWriteFile_v6sProf_v6.
    pub fn messages(&self, profile: &Profile<'a>, step: u8, mut f: impl FnMut(Message<'a>)) {
        for i in self.items() {
            i.messages(0, &mut f);
        }
        for i in profile.items() {
            i.messages(step, &mut f);
        }
    }
}
impl<'a> Item<'a> {
    /// Give the entry's messages to `f`.
    pub fn messages(&self, step: u8, f: &mut impl FnMut(Message<'a>)) {
        match self {
            Self::Message(m) | Self::File(File::Message(m)) => f(*m),
            Self::File(File::Volume(v)) => {
                if let Ok(s) = v.get(step) {
                    s.messages().for_each(f);
                }
            }
            _ => {}
        }
    }
}
/// linux: tfa98xx_sr_from_field.
const RATES: [u32; 9] = [
    8000, 11_025, 12_000, 16_000, 22_050, 24_000, 32_000, 44_100, 48_000,
];

/// One use of an amplifier.
#[derive(Clone, Copy, Debug)]
pub struct Profile<'a> {
    /// Profiles of one nonzero group switch without a power cycle.
    pub group: u8,
    name: Link,
    list: List<'a>,
}
impl<'a> Profile<'a> {
    fn read(file: &'a [u8], l: Link) -> Result<Self> {
        Ok(Self {
            group: byte(file, l.at + 1)?,
            name: Link::read(file, l.at + 4)?,
            list: List {
                file,
                at: l.at + 8,
                // The length counts the name.
                count: usize::from(byte(file, l.at)?).saturating_sub(1),
            },
        })
    }
    /// Name, without encoding.
    pub fn name(&self) -> &'a [u8] {
        name(self.list.file, self.name).unwrap_or_default()
    }
    /// The name up to the first dot. linux: get_profile_basename.
    pub fn base(&self) -> &'a [u8] {
        let n = self.name();
        n.split(|&c| c == b'.').next().unwrap_or(n)
    }
    /// The amplifier stays powered down in this profile.
    /// linux: tfa_dev_start.
    pub fn standby(&self) -> bool {
        self.name().windows(8).any(|w| w == b".standby")
    }
    /// Entries in write order, with the [`Item::Default`] section last.
    pub fn items(&self) -> impl Iterator<Item = Item<'a>> + use<'a> {
        self.list.items()
    }
    /// Entries that establish the profile.
    pub fn settings(&self) -> impl Iterator<Item = Item<'a>> + use<'a> {
        self.items().take_while(|i| *i != Item::Default)
    }
    /// Entries that restore what it changed.
    pub fn defaults(&self) -> impl Iterator<Item = Item<'a>> + use<'a> {
        self.items().skip_while(|i| *i != Item::Default).skip(1)
    }
    /// Volume steps it offers. linux: tfacont_get_max_vstep_v6.
    pub fn steps(&self) -> u8 {
        self.settings()
            .find_map(|i| match i {
                Item::File(File::Volume(v)) => Some(v.count()),
                _ => None,
            })
            .unwrap_or(0)
    }
}
#[cfg(kani)]
#[kani::proof]
fn parts_stay_in_bounds() {
    let b: [u8; 8] = kani::any();
    let (len, at, n): (usize, usize, usize) = (kani::any(), kani::any(), kani::any());
    kani::assume(len <= b.len());
    let b = &b[..len];
    match part(b, at, n) {
        Ok(p) => {
            assert!(p.len() == n && at <= len && n <= len - at);
            assert!(n == 0 || p[0] == b[at]);
        }
        Err(_) => assert!(at > len || n > len - at),
    }
    assert_eq!(byte(b, at).is_ok(), at < len);
    assert_eq!(le32(b, at).is_ok(), at <= len && len - at >= 4);
}
