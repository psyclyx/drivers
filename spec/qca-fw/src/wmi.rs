//! Wireless Module Interface TLV framing.
//! linux: ath10k `wmi-tlv.h`, ath11k `wmi.h` and ath12k `wmi.h`.
//! Event-specific tag lengths are checked by the consumer.

/// `sizeof(struct wmi_cmd_hdr)`.
pub const CMD_HDR_LEN: usize = 4;
/// `TLV_HDR_SIZE`.
pub const TLV_HDR_LEN: usize = 4;
/// `WMI_CMD_HDR_CMD_ID` (`GENMASK(23, 0)`).
pub const CMD_ID_MASK: u32 = 0x00ff_ffff;

/// TLV tags (`enum wmi_tlv_tag`).
pub mod tag {
    /// `WMI_TAG_ARRAY_UINT32`.
    pub const ARRAY_UINT32: u16 = 16;
    /// `WMI_TAG_ARRAY_BYTE`.
    pub const ARRAY_BYTE: u16 = 17;
    /// `WMI_TAG_ARRAY_STRUCT`.
    pub const ARRAY_STRUCT: u16 = 18;
    /// `WMI_TAG_ARRAY_FIXED_STRUCT`.
    pub const ARRAY_FIXED_STRUCT: u16 = 19;
}
/// Why a WMI message did not parse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WmiError {
    /// Shorter than the command header.
    NoHeader(usize),
    /// A TLV header cut short ("wmi tlv parse failure at byte").
    ShortTlv {
        /// Byte offset of the TLV in the body.
        at: usize,
    },
    /// A TLV longer than what is left.
    TlvOverrun {
        /// Tag.
        tag: u16,
        /// Byte offset.
        at: usize,
        /// Claimed length.
        len: u16,
    },

    /// Caller-provided TLV length with padding does not fit a wire length.
    TooLong(usize),
    /// A required TLV is missing.
    Missing(u16),
    /// The output buffer is too small.
    NoRoom {
        /// Bytes needed.
        need: usize,
        /// Bytes available.
        have: usize,
    },
}

impl core::fmt::Display for WmiError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match *self {
            Self::NoHeader(n) => write!(f, "wmi message of {n} bytes has no header"),
            Self::ShortTlv { at } => write!(f, "wmi tlv header cut short at byte {at}"),
            Self::TlvOverrun { tag, at, len } => {
                write!(f, "wmi tlv {tag} at byte {at} overruns ({len} bytes)")
            }

            Self::TooLong(n) => write!(f, "WMI TLV value too long ({n} bytes)"),
            Self::Missing(t) => write!(f, "wmi tlv {t} missing"),
            Self::NoRoom { need, have } => {
                write!(f, "wmi message needs {need} bytes, buffer has {have}")
            }
        }
    }
}

/// Split a received message into its id and body.
pub const fn split(msg: &[u8]) -> Result<(u32, &[u8]), WmiError> {
    if msg.len() < CMD_HDR_LEN {
        return Err(WmiError::NoHeader(msg.len()));
    }
    let id = u32::from_le_bytes([msg[0], msg[1], msg[2], msg[3]]) & CMD_ID_MASK;
    let (_, body) = msg.split_at(CMD_HDR_LEN);
    Ok((id, body))
}

/// The command header for `id`.
#[must_use]
pub const fn cmd_header(id: u32) -> [u8; CMD_HDR_LEN] {
    (id & CMD_ID_MASK).to_le_bytes()
}

/// A TLV header for `tag` with `len` value bytes.
#[must_use]
pub const fn tlv_header(tag: u16, len: u16) -> [u8; TLV_HDR_LEN] {
    ((tag as u32) << 16 | len as u32).to_le_bytes()
}

/// One TLV.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tlv<'a> {
    /// Tag.
    pub tag: u16,
    /// Value bytes.
    pub value: &'a [u8],
}

/// `ath11k_wmi_tlv_iter()` as an iterator: each item is a TLV or the
/// error that ends the walk.
#[derive(Debug, Clone)]
pub struct Tlvs<'a> {
    body: &'a [u8],
    at: usize,
    failed: bool,
}

impl<'a> Tlvs<'a> {
    /// Walk `body`.
    #[must_use]
    pub const fn new(body: &'a [u8]) -> Self {
        Self {
            body,
            at: 0,
            failed: false,
        }
    }

    /// Byte offset of the next tag or first error.
    #[must_use]
    pub const fn offset(&self) -> usize {
        self.at
    }
    /// The first TLV with `tag`, or the first walk error.
    pub fn find(body: &'a [u8], tag: u16) -> Result<&'a [u8], WmiError> {
        for t in Self::new(body) {
            let t = t?;
            if t.tag == tag {
                return Ok(t.value);
            }
        }
        Err(WmiError::Missing(tag))
    }
}

impl<'a> Iterator for Tlvs<'a> {
    type Item = Result<Tlv<'a>, WmiError>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.failed || self.at >= self.body.len() {
            return None;
        }
        let rest = &self.body[self.at..];
        if rest.len() < TLV_HDR_LEN {
            self.failed = true;
            return Some(Err(WmiError::ShortTlv { at: self.at }));
        }
        let h = u32::from_le_bytes([rest[0], rest[1], rest[2], rest[3]]);
        let (tag, len) = ((h >> 16) as u16, h as u16);
        let rest = &rest[TLV_HDR_LEN..];
        if len as usize > rest.len() {
            self.failed = true;
            return Some(Err(WmiError::TlvOverrun {
                tag,
                at: self.at,
                len,
            }));
        }
        self.at += TLV_HDR_LEN + len as usize;
        Some(Ok(Tlv {
            tag,
            value: &rest[..len as usize],
        }))
    }
}

impl core::iter::FusedIterator for Tlvs<'_> {}

/// Length rounded to a whole number of little-endian words.
pub const fn padded(len: usize) -> Result<u16, WmiError> {
    if len > u16::MAX as usize - 3 {
        return Err(WmiError::TooLong(len));
    }
    Ok(len.next_multiple_of(4) as u16)
}

/// Incremental builder. Unused bytes within every value, including alignment
/// padding, start zero. The mutable slice of [`Self::reserve`] excludes padding.
pub struct Writer<'a> {
    bytes: &'a mut [u8],
    at: usize,
}

impl<'a> Writer<'a> {
    /// Start an array of TLVs without a message header.
    pub const fn array(bytes: &'a mut [u8]) -> Self {
        Self { bytes, at: 0 }
    }
    /// Begin a message. The upper octet of the command word is reserved.
    pub fn command(bytes: &'a mut [u8], id: u32) -> Result<Self, WmiError> {
        let have = bytes.len();
        bytes
            .get_mut(..CMD_HDR_LEN)
            .ok_or(WmiError::NoRoom {
                need: CMD_HDR_LEN,
                have,
            })?
            .copy_from_slice(&cmd_header(id));
        Ok(Self {
            bytes,
            at: CMD_HDR_LEN,
        })
    }
    /// Reserve a zeroed byte slice for one value.
    pub fn reserve(&mut self, tag: u16, len: usize) -> Result<&mut [u8], WmiError> {
        let rounded = padded(len)?;
        let start = self.at + TLV_HDR_LEN;
        let end = start + usize::from(rounded);
        if end > self.bytes.len() {
            return Err(WmiError::NoRoom {
                need: end,
                have: self.bytes.len(),
            });
        }
        self.bytes[self.at..start].copy_from_slice(&tlv_header(tag, rounded));
        self.bytes[start..end].fill(0);
        self.at = end;
        Ok(&mut self.bytes[start..start + len])
    }
    /// Append a value and pad it to a whole number of words.
    pub fn push(&mut self, tag: u16, data: &[u8]) -> Result<(), WmiError> {
        self.reserve(tag, data.len())?.copy_from_slice(data);
        Ok(())
    }
    /// Append a little-endian word sequence.
    pub fn words(&mut self, tag: u16, data: &[u32]) -> Result<(), WmiError> {
        let words = self
            .reserve(tag, core::mem::size_of_val(data))?
            .as_chunks_mut::<4>()
            .0;
        for (word, value) in words.iter_mut().zip(data) {
            *word = value.to_le_bytes();
        }
        Ok(())
    }
    /// Return the number of initialized bytes.
    #[must_use]
    pub const fn finish(self) -> usize {
        self.at
    }
}

/// Lay out a complete command into `out`. Reject an oversized value
/// or insufficient caller storage before changing the first byte.
pub fn build(out: &mut [u8], id: u32, tlvs: &[(u16, &[u8])]) -> Result<usize, WmiError> {
    let mut need = CMD_HDR_LEN;
    for &(_, v) in tlvs {
        need = need.saturating_add(TLV_HDR_LEN + usize::from(padded(v.len())?));
    }
    if need > out.len() {
        return Err(WmiError::NoRoom {
            need,
            have: out.len(),
        });
    }
    let mut w = Writer::command(out, id)?;
    for &(tag, v) in tlvs {
        w.push(tag, v)?;
    }
    Ok(w.finish())
}
