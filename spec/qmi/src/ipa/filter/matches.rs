//! Packed IPA v01 classifier equations. Array slots have fixed wire
//! offsets even when the preceding count is zero.
use crate::ipa::{put, word};
use crate::{ServiceError, ServiceResult, packed::Record, service};

/// Transport half-word range.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Range {
    /// Signed offset after the network header.
    pub offset: i8,
    /// Lower inclusive bound.
    pub low: u16,
    /// Upper inclusive bound.
    pub high: u16,
}

/// Masked word.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Masked {
    /// Signed byte offset.
    pub offset: i8,
    /// Bits compared.
    pub mask: u32,
    /// Expected value.
    pub value: u32,
}

/// Masked 128-bit comparison.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Wide {
    /// Signed byte offset.
    pub offset: i8,
    /// Low-order bytes first.
    pub mask: [u8; 16],
    /// Expected value, low-order bytes first.
    pub value: [u8; 16],
}

/// IPA filter match equations.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Matches {
    /// Hardware equation selection bits.
    pub bitmap: u16,
    /// Type of service or pure ACK on IPA 4.5 and later.
    pub tos: Option<u8>,
    /// IP protocol.
    pub protocol: Option<u8>,
    /// Transport half-word ranges.
    pub ranges: [Option<Range>; 2],
    /// Masked network-header words.
    pub absolute: [Option<Masked>; 2],
    /// IPv6 traffic class.
    pub traffic: Option<u8>,
    /// IPv6 flow label.
    pub flow: Option<u32>,
    /// Transport offset and exact half-word.
    pub half: Option<(i8, u16)>,
    /// Transport offset and exact word.
    pub word: Option<(i8, u32)>,
    /// Masked transport words.
    pub transport: [Option<Masked>; 2],
    /// Masked network-header quadruple words.
    pub wide: [Option<Wide>; 2],
    /// Metadata comparison.
    pub metadata: Option<Masked>,
    /// Check for IPv4 fragmentation.
    pub fragment: bool,
}

fn short(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}
fn pair<T: Copy>(n: u8, tag: u8, read: impl Fn(usize) -> T) -> ServiceResult<[Option<T>; 2]> {
    if n > 2 {
        return Err(ServiceError::Value(tag));
    }
    Ok(core::array::from_fn(|i| {
        (i < usize::from(n)).then(|| read(i))
    }))
}
fn write_pair<T>(
    values: &[Option<T>; 2],
    tag: u8,
    mut write: impl FnMut(usize, &T),
) -> ServiceResult<u8> {
    let mut n = 0;
    for (i, v) in values.iter().enumerate() {
        if let Some(v) = v {
            if i != usize::from(n) {
                return Err(ServiceError::Value(tag));
            }
            write(i, v);
            n += 1;
        }
    }
    Ok(n)
}
impl Masked {
    fn read(b: &[u8], i: usize) -> Self {
        Self {
            offset: b[i].cast_signed(),
            mask: word(b, i + 1),
            value: word(b, i + 5),
        }
    }
    fn write(self, b: &mut [u8], i: usize) {
        b[i] = self.offset.cast_unsigned();
        put(b, i + 1, self.mask);
        put(b, i + 5, self.value);
    }
}
impl Record<150> for Matches {
    fn read(b: &[u8; 150], tag: u8) -> ServiceResult<Self> {
        let present = |i: usize| service::boolean(b[i], tag);
        let ranges = pair(b[6], tag, |i| {
            let at = 7 + 5 * i;
            Range {
                offset: b[at].cast_signed(),
                low: short(b, at + 1),
                high: short(b, at + 3),
            }
        })?;
        if ranges.iter().flatten().any(|r| r.low > r.high) {
            return Err(ServiceError::Value(tag));
        }
        let wide = pair(b[72], tag, |i| {
            let at = 73 + 33 * i;
            let mut mask = [0; 16];
            let mut value = [0; 16];
            mask.copy_from_slice(&b[at + 1..at + 17]);
            value.copy_from_slice(&b[at + 17..at + 33]);
            Wide {
                offset: b[at].cast_signed(),
                mask,
                value,
            }
        })?;
        Ok(Self {
            bitmap: short(b, 0),
            tos: present(2)?.then_some(b[3]),
            protocol: present(4)?.then_some(b[5]),
            ranges,
            absolute: pair(b[17], tag, |i| Masked::read(b, 18 + 9 * i))?,
            traffic: present(36)?.then_some(b[37]),
            flow: present(38)?.then(|| word(b, 39)),
            half: present(43)?.then(|| (b[44].cast_signed(), short(b, 45))),
            word: present(47)?.then(|| (b[48].cast_signed(), word(b, 49))),
            transport: pair(b[53], tag, |i| Masked::read(b, 54 + 9 * i))?,
            wide,
            metadata: present(139)?.then(|| Masked::read(b, 140)),
            fragment: present(149)?,
        })
    }
    fn write(&self, b: &mut [u8; 150], tag: u8) -> ServiceResult<()> {
        if self.ranges.iter().flatten().any(|r| r.low > r.high) {
            return Err(ServiceError::Value(tag));
        }
        b.fill(0);
        b[..2].copy_from_slice(&self.bitmap.to_le_bytes());
        if let Some(v) = self.tos {
            b[2] = 1;
            b[3] = v;
        }
        if let Some(v) = self.protocol {
            b[4] = 1;
            b[5] = v;
        }
        b[6] = write_pair(&self.ranges, tag, |i, r| {
            let at = 7 + 5 * i;
            b[at] = r.offset.cast_unsigned();
            b[at + 1..at + 3].copy_from_slice(&r.low.to_le_bytes());
            b[at + 3..at + 5].copy_from_slice(&r.high.to_le_bytes());
        })?;
        b[17] = write_pair(&self.absolute, tag, |i, v| v.write(b, 18 + 9 * i))?;
        if let Some(v) = self.traffic {
            b[36] = 1;
            b[37] = v;
        }
        if let Some(v) = self.flow {
            b[38] = 1;
            put(b, 39, v);
        }
        if let Some((at, v)) = self.half {
            b[43] = 1;
            b[44] = at.cast_unsigned();
            b[45..47].copy_from_slice(&v.to_le_bytes());
        }
        if let Some((at, v)) = self.word {
            b[47] = 1;
            b[48] = at.cast_unsigned();
            put(b, 49, v);
        }
        b[53] = write_pair(&self.transport, tag, |i, v| v.write(b, 54 + 9 * i))?;
        b[72] = write_pair(&self.wide, tag, |i, v| {
            let at = 73 + 33 * i;
            b[at] = v.offset.cast_unsigned();
            b[at + 1..at + 17].copy_from_slice(&v.mask);
            b[at + 17..at + 33].copy_from_slice(&v.value);
        })?;
        if let Some(v) = self.metadata {
            b[139] = 1;
            v.write(b, 140);
        }
        b[149] = u8::from(self.fragment);
        Ok(())
    }
}
