//! V6 open wavetable entries and composite wave builder.
//! linux: cs40l26_owt_get_section_info, cs40l26_owt_calculate_wlength,
//! cs40l26_composite_upload and cs40l26_rom_wt_init.
use crate::{Error, Invalid, Result};
mod expand;
pub mod pwle;
mod table;
pub use expand::Banks;
pub use table::{Open, Table};

const FULL: Error = Error::Invalid(Invalid::Space);
const BAD: Error = Error::Invalid(Invalid::Wave);
const MAX: u32 = 0x003f_ffff;
const INDEFINITE: u32 = 0x0040_0000;
const CALCULATED: u32 = 0x0080_0000;
/// Number of resident ROM entries.
pub const ROM_COUNT: u8 = 39;
/// Bus bytes occupied by the resident ROM wavetable.
pub const ROM_BYTES: usize = 1549 * 4;
fn word(bytes: &[u8], i: usize) -> Result<u32> {
    let a = i.checked_mul(4).ok_or(BAD)?;
    let value = u32::from_be_bytes(
        bytes
            .get(a..)
            .and_then(|s| s.get(..4))
            .ok_or(BAD)?
            .try_into()
            .map_err(|_| BAD)?,
    );
    if value > 0x00ff_ffff {
        return Err(BAD);
    }
    Ok(value)
}
/// One referenced ROM or tuning wavetable entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry<'a> {
    /// Metadata flags.
    pub flags: u16,
    /// V6 waveform type.
    pub kind: u8,
    /// Entry payload in register byte order.
    pub data: &'a [u8],
}

impl<'a> Entry<'a> {
    /// Look up an uncompressed 3-word header and check its entire payload.
    pub fn at(table: &'a [u8], index: u8) -> Result<Self> {
        let i = usize::from(index) * 3;
        let head = word(table, i)?;
        let offset = word(table, i + 1)? as usize * 4;
        let len = word(table, i + 2)? as usize * 4;
        if len == 0 || offset < (i + 3) * 4 {
            return Err(BAD);
        }
        let data = table.get(offset..offset + len).ok_or(BAD)?;
        Ok(Self {
            flags: (head >> 8) as u16,
            kind: head as u8,
            data,
        })
    }
    /// 8 kHz sample count of a PCM or PWLE entry. An indefinite entry
    /// needs an explicit duration when used in a composite.
    pub fn samples(self) -> Result<Option<u32>> {
        if !matches!(self.kind, 8 | 9 | 12) {
            return Err(BAD);
        }
        let length = word(self.data, 0)?;
        Ok(if length & INDEFINITE == 0 {
            Some(length & MAX)
        } else {
            None
        })
    }
}
/// A composite section referencing one resident waveform.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Section {
    /// ROM bank when set, RAM otherwise.
    pub rom: bool,
    /// Index in the source table, zero for a delay.
    pub index: u8,
    /// Scale in percent.
    pub amplitude: u8,
    /// 255 opens a loop, 1 to 254 close or repeat, 0 continues.
    pub repeat: u8,
    /// Trailing delay in milliseconds.
    pub delay_ms: u16,
    /// Cap playback in quarter milliseconds.
    pub duration: Option<u16>,
    /// Source length in 8 kHz samples, None for indefinite.
    pub samples: Option<u32>,
}

impl Section {
    /// A pure delay. Use zero to initialize the scratch slots passed to [`Banks`].
    pub const fn delay(ms: u16) -> Self {
        Self {
            rom: false,
            index: 0,
            amplitude: 0,
            repeat: 0,
            delay_ms: ms,
            duration: None,
            samples: Some(0),
        }
    }
    fn valid(self) -> bool {
        self.amplitude <= 100 && self.index < if self.rom { ROM_COUNT } else { 128 }
    }
    fn decode(data: &mut &[u8]) -> Result<Self> {
        let a = word(data, 0)?;
        let b = word(data, 1)?;
        let flags = b >> 16;
        let duration = if flags & 0x80 != 0 {
            Some(u16::try_from(word(data, 2)?).map_err(|_| BAD)?)
        } else {
            None
        };
        let section = Self {
            rom: flags & 0x40 != 0,
            index: (a >> 8) as u8,
            amplitude: (a >> 16) as u8,
            repeat: a as u8,
            delay_ms: b as u16,
            duration,
            samples: None,
        };
        if flags & !0xc0 != 0 || !section.valid() {
            return Err(BAD);
        }
        *data = &data[section.size()..];
        Ok(section)
    }
    fn size(self) -> usize {
        if self.duration.is_some() { 12 } else { 8 }
    }
    fn length(self) -> Result<u32> {
        if !self.valid() {
            return Err(BAD);
        }
        let len = if self.index == 0 {
            0
        } else {
            match self.samples {
                Some(v) if v <= MAX => v,
                None if self.duration.is_some() => MAX,
                _ => return Err(BAD),
            }
        };
        let effective = self.duration.map_or(len, |d| len.min(2 * u32::from(d)));
        Ok(effective + 8 * u32::from(self.delay_ms))
    }
    fn encode(self, bytes: &mut [u8]) {
        bytes[..4].copy_from_slice(&[0, self.amplitude, self.index, self.repeat]);
        let flags = (u8::from(self.rom) << 6) | (u8::from(self.duration.is_some()) << 7);
        let [hi, lo] = self.delay_ms.to_be_bytes();
        bytes[4..8].copy_from_slice(&[0, flags, hi, lo]);
        if let Some(duration) = self.duration {
            bytes[8..12].copy_from_slice(&u32::from(duration).to_be_bytes());
        }
    }
}
/// Bound the calculated sample count before filling the caller's output.
/// Detect unmatched and nested loops instead of truncating their lengths.
pub fn length(sections: &[Section], global_repeat: u8) -> Result<u32> {
    if sections.is_empty() || sections.len() > 255 {
        return Err(BAD);
    }
    let mut total = 0u64;
    let mut current = 0u64;
    let mut looping = false;
    for s in sections {
        current += u64::from(s.length()?);
        match s.repeat {
            255 if looping => return Err(BAD),
            255 => looping = true,
            0 if looping => {}
            n => {
                total += current * (u64::from(n) + 1);
                current = 0;
                looping = false;
            }
        }
    }
    total *= u64::from(global_repeat) + 1;
    if looping || total == 0 || total > u64::from(MAX) {
        return Err(BAD);
    }
    Ok(total as u32)
}
/// Build a complete type-10 entry in bus order. Returns the used prefix.
/// To resolve lengths or nested sections from ROM or RAM, use [`Banks::compose`].
pub fn composite<'a>(sections: &[Section], repeat: u8, out: &'a mut [u8]) -> Result<&'a [u8]> {
    let samples = length(sections, repeat)?;
    let data = sections.iter().map(|s| s.size()).sum::<usize>();
    let dst = out
        .get_mut(..20 + data)
        .ok_or(Error::Invalid(Invalid::Space))?;
    let header = [
        10,
        3,
        (data / 4) as u32,
        samples | CALCULATED,
        (sections.len() as u32) << 8 | u32::from(repeat),
    ];
    for (chunk, word) in dst.as_chunks_mut::<4>().0.iter_mut().zip(header) {
        chunk.copy_from_slice(&word.to_be_bytes());
    }
    let mut pos = 20;
    for section in sections {
        section.encode(&mut dst[pos..]);
        pos += section.size();
    }
    Ok(dst)
}
/// Validate a caller-provided type-10 composite or type-12 PWLE entry
/// before using the firmware's open-table cursor. The host owns the
/// waveform data and must validate it for the attached transducer.
pub fn validate(data: &[u8]) -> Result<()> {
    if !data.len().is_multiple_of(4) || data.len() < 16 || word(data, 1)? != 3 {
        return Err(BAD);
    }
    let kind = word(data, 0)? & 255;
    let words = word(data, 2)? as usize;
    if words == 0 || data.as_chunks::<4>().0.iter().any(|w| w[0] != 0) {
        return Err(BAD);
    }
    match kind {
        12 if words * 4 == data.len() - 12 => Ok(()),
        10 if words * 4 + 20 == data.len() => {
            let length = word(data, 3)?;
            if length & !MAX != CALCULATED || length & MAX == 0 {
                return Err(BAD);
            }
            visit(&data[16..], |_| Ok(())).map(|_| ())
        }
        _ => Err(BAD),
    }
}

fn visit(body: &[u8], mut f: impl FnMut(Section) -> Result<()>) -> Result<u8> {
    let control = word(body, 0)?;
    let count = control >> 8;
    if !(1..=255).contains(&count) {
        return Err(BAD);
    }
    let mut data = &body[4..];
    let mut looping = false;
    for _ in 0..count {
        let s = Section::decode(&mut data)?;
        match s.repeat {
            255 if looping => return Err(BAD),
            255 => looping = true,
            0 => {}
            _ => looping = false,
        }
        f(s)?;
    }
    if looping || !data.is_empty() {
        return Err(BAD);
    }
    Ok(control as u8)
}
