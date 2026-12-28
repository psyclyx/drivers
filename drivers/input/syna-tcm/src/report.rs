//! Touch report programs and Google-specific entities. One non-nested
//! object loop with a header and trailer, as in syna_tcm_parse_touch_report.
use crate::{Error, Fault, Result, Unsupported, gesture::Custom, heatmap::Heatmap, wire};
use touch::{Contact, Frame, Tool};

const BAD: Error = Error::Device(Fault::Report);
const LAYOUT: Error = Error::Unsupported(Unsupported::Format);

/// Touch and gesture data from one firmware frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Touch {
    /// Current contacts.
    pub frame: Frame,
    /// Device-specific timestamp when present.
    pub timestamp: u32,
    /// Frame rate if reported.
    pub rate: u16,
    /// Gesture ID, zero for normal frames.
    pub gesture: u8,
    /// Optional location, ellipse and angle of a wake gesture.
    pub location: Option<Contact>,
    /// Gesture entities of the S3910. Decode them with [`Custom::gesture`].
    pub custom: Option<Custom>,
}

/// Complete result of reading attention.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event<'a> {
    /// No report pending.
    Idle,
    /// Touch with optional combined heatmap.
    Touch(Touch, Option<Heatmap<'a>>),
    /// Heatmap only.
    Heatmap(Heatmap<'a>),
    /// Firmware-specific report, including status.
    Other(u8, &'a [u8]),
}

/// Object report layout, borrowed from CMD_GET_TOUCH_REPORT_CONFIG.
#[derive(Clone, Copy, Debug)]
pub struct Layout<'a> {
    head: &'a [u8],
    body: &'a [u8],
    tail: &'a [u8],
    all: bool,
    min_bits: usize,
}
fn field(code: &mut &[u8]) -> Result<(u8, u8)> {
    let (&tag, rest) = code.split_first().ok_or(LAYOUT)?;
    *code = rest;
    if tag <= 4 {
        return Ok((tag, 0));
    }
    let (&width, rest) = code.split_first().ok_or(LAYOUT)?;
    if width == 0 {
        return Err(LAYOUT);
    }
    *code = rest;
    Ok((tag, width))
}
impl<'a> Layout<'a> {
    /// Validate control flow, field lengths and progress before a report
    /// can select object indices. Bytes after END are firmware padding.
    pub fn parse(code: &'a [u8]) -> Result<Self> {
        let mut rest = code;
        let mut start = None;
        let mut end = None;
        let mut min_bits = 0;
        let mut has_class = false;
        loop {
            let pos = code.len() - rest.len();
            let (tag, width) = field(&mut rest)?;
            match tag {
                0 => {
                    let (start, end) = (start.ok_or(LAYOUT)?, end.ok_or(LAYOUT)?);
                    if !has_class || min_bits == 0 {
                        return Err(LAYOUT);
                    }
                    return Ok(Self {
                        head: &code[..start],
                        body: &code[start + 1..end],
                        tail: &code[end + 1..pos],
                        all: code[start] == 2,
                        min_bits,
                    });
                }
                1 | 2 if start.is_none() => start = Some(pos),
                3 if start.is_some() && end.is_none() => end = Some(pos),
                1..=3 => return Err(LAYOUT),
                4 => (),
                _ => {
                    let object = start.is_some() && end.is_none();
                    if matches!(tag,6..=14|0xd1..=0xd3) && !object {
                        return Err(LAYOUT);
                    }
                    if tag == 0x18 && start.is_some() {
                        return Err(LAYOUT);
                    }
                    if matches!(tag,6..=12|0x10|0x18|0xd1..=0xd3) && width > 16 {
                        return Err(LAYOUT);
                    }
                    if object {
                        has_class |= tag == 7;
                        min_bits += usize::from(width);
                    }
                }
            }
        }
    }
    /// Decode a checked object layout, including an empty active loop.
    pub fn decode(self, data: &[u8], objects: u8, pixels_per_mm: u8) -> Result<Touch> {
        if !(1..=10).contains(&objects) {
            return Err(LAYOUT);
        }
        let mut input = Input {
            data,
            pos: 0,
            end: data.len().checked_mul(8).ok_or(BAD)?,
            scale: u16::from(pixels_per_mm),
        };
        let mut result = Touch::default();
        let count = input.fields(self.head, &mut result)?;
        if count.is_some_and(|n| n > objects) {
            return Err(BAD);
        }
        let limit = if self.all {
            objects
        } else {
            count.unwrap_or(objects)
        };
        let mut seen = 0u16;
        for i in 0..limit {
            if !self.all && count.is_none() && input.fits_tail(self.tail, self.min_bits)? {
                break;
            }
            let (id, kind, mut c) = input.contact(self.body, i)?;
            if id >= objects || seen & (1 << id) != 0 {
                return Err(BAD);
            }
            seen |= 1 << id;
            if kind == 0 {
                continue;
            }
            c.tool = match kind {
                1 => Tool::Finger,
                2 => Tool::Glove,
                3 => Tool::Pen,
                6 => Tool::Palm,
                9 => Tool::Hover,
                k => Tool::Other(k),
            };
            c.pressure = c.pressure.max(1);
            result.frame.insert(id, c);
        }
        input.fields(self.tail, &mut result)?;
        if input.end - input.pos >= 8 {
            return Err(BAD);
        }
        Ok(result)
    }
}
struct Input<'a> {
    data: &'a [u8],
    pos: usize,
    end: usize,
    scale: u16,
}
impl Input<'_> {
    fn skip(&mut self, n: usize) -> Result<()> {
        if n > self.end - self.pos {
            return Err(BAD);
        }
        self.pos += n;
        Ok(())
    }
    fn take(&mut self, width: u8) -> Result<u32> {
        let value = wire::bits(self.data, self.pos, width).ok_or(BAD)?;
        self.skip(usize::from(width))?;
        Ok(value)
    }
    fn bytes(&mut self, out: &mut [u8]) -> Result<()> {
        for b in out {
            *b = self.take(8)? as u8;
        }
        Ok(())
    }
    fn ignore(&mut self, tag: u8, width: u8) -> Result<()> {
        if tag == 4 {
            self.skip(self.pos.wrapping_neg() % 8)
        } else {
            self.skip(usize::from(width))
        }
    }
    fn fits_tail(&self, mut tail: &[u8], min: usize) -> Result<bool> {
        let mut bits = 0;
        while !tail.is_empty() {
            bits += usize::from(field(&mut tail)?.1);
        }
        Ok(self.end - self.pos < bits + min)
    }
    fn fields(&mut self, mut code: &[u8], touch: &mut Touch) -> Result<Option<u8>> {
        let mut count = None;
        while !code.is_empty() {
            let (tag, w) = field(&mut code)?;
            match tag {
                5 => touch.timestamp = self.take(w)?,
                0x10 => touch.gesture = self.take(w)? as u8,
                0x11 => touch.rate = self.take(w)? as u16,
                0x18 => count = Some(u8::try_from(self.take(w)?).map_err(|_| BAD)?),
                0xc6 if w == 48 => {
                    let custom = touch.custom.get_or_insert_default();
                    self.bytes(&mut custom.info)?;
                }
                0xc7 if w == 192 => {
                    let custom = touch.custom.get_or_insert_default();
                    self.bytes(&mut custom.points)?;
                }
                0x1b if w == 56 => {
                    let x = self.take(16)? as u16;
                    let y = self.take(16)? as u16;
                    let minor = self.take(8)? as u16 * self.scale;
                    let major = self.take(8)? as u16 * self.scale;
                    let orientation = i16::from(self.take(8)? as i8);
                    touch.location = Some(Contact {
                        x,
                        y,
                        minor,
                        major,
                        orientation,
                        ..Contact::default()
                    });
                }
                _ => self.ignore(tag, w)?,
            }
        }
        Ok(count)
    }
    fn contact(&mut self, mut code: &[u8], mut id: u8) -> Result<(u8, u8, Contact)> {
        let mut c = Contact::default();
        let mut kind = 0;
        let mut widths = [0; 2];
        while !code.is_empty() {
            let (tag, w) = field(&mut code)?;
            match tag {
                6 => id = u8::try_from(self.take(w)?).map_err(|_| BAD)?,
                7 => kind = u8::try_from(self.take(w)?).map_err(|_| BAD)?,
                8 => c.x = self.take(w)? as u16,
                9 => c.y = self.take(w)? as u16,
                10 => c.pressure = self.take(w)? as u16,
                11 | 12 => widths[usize::from(tag - 11)] = self.take(w)? as u16,
                0xd1 => {
                    let v = self.take(w)? as u16;
                    c.orientation = (v << (16 - w)).cast_signed() >> (16 - w);
                }
                0xd2 => c.major = (self.take(w)? as u16).saturating_mul(self.scale),
                0xd3 => c.minor = (self.take(w)? as u16).saturating_mul(self.scale),
                _ => self.ignore(tag, w)?,
            }
        }
        if c.major == 0 && c.minor == 0 {
            c.major = widths[0].max(widths[1]).saturating_mul(self.scale);
            c.minor = widths[0].min(widths[1]).saturating_mul(self.scale);
        }
        Ok((id, kind, c))
    }
}

/// Split a combined report. Neither length may exceed the remaining bytes.
pub(crate) fn combined(data: &[u8]) -> Result<(&[u8], &[u8])> {
    fn sized(b: &[u8]) -> Result<(&[u8], &[u8])> {
        let (len, rest) = b.split_first_chunk::<2>().ok_or(BAD)?;
        rest.split_at_checked(usize::from(u16::from_le_bytes(*len)))
            .ok_or(BAD)
    }
    let (touch, rest) = sized(data)?;
    let (heat, extra) = sized(rest)?;
    if !extra.is_empty() {
        return Err(BAD);
    }
    Ok((touch, heat))
}
