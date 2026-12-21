//! IEEE 802.11 information elements and contiguous fragment chains.
//! linux: `include/linux/ieee80211.h` WLAN_EID_* and
//! `net/wireless/scan.c` cfg80211_defragment_element.
use crate::{Error, Result};

/// Element ID, including the optional extension selector.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Id {
    /// Ordinary information element.
    Basic(u8),
    /// First octet of the extension body.
    Extended(u8),
}
impl Id {
    /// Network name.
    pub const SSID: Self = Self::Basic(0);
    /// Supported rates.
    pub const RATES: Self = Self::Basic(1);
    /// Direct sequence channel parameters.
    pub const DS: Self = Self::Basic(3);
    /// Traffic indication map.
    pub const TIM: Self = Self::Basic(5);
    /// Country.
    pub const COUNTRY: Self = Self::Basic(7);
    /// HT capabilities.
    pub const HT: Self = Self::Basic(45);
    /// Robust security network.
    pub const RSN: Self = Self::Basic(48);
    /// HT operation.
    pub const HT_OPERATION: Self = Self::Basic(61);
    /// Multiple BSSIDs.
    pub const MULTIPLE_BSSID: Self = Self::Basic(71);
    /// VHT capabilities.
    pub const VHT: Self = Self::Basic(191);
    /// VHT operation.
    pub const VHT_OPERATION: Self = Self::Basic(192);
    /// Vendor-specific.
    pub const VENDOR: Self = Self::Basic(221);
    /// RSN extension.
    pub const RSNX: Self = Self::Basic(244);
    /// HE capabilities.
    pub const HE: Self = Self::Extended(35);
    /// HE operation.
    pub const HE_OPERATION: Self = Self::Extended(36);
    /// EHT operation.
    pub const EHT_OPERATION: Self = Self::Extended(106);
    /// Multi-link.
    pub const MULTI_LINK: Self = Self::Extended(107);
    /// EHT capabilities.
    pub const EHT: Self = Self::Extended(108);
}
const FRAGMENT: u8 = 242;
const EXTENSION: u8 = 255;

/// A complete logical information element. Fragment headers remain
/// outside the payload returned by [`Self::parts`] and [`Self::copy`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Element<'a> {
    id: Id,
    first: &'a [u8],
    fragments: &'a [u8],
    raw: &'a [u8],
    len: usize,
}
impl<'a> Element<'a> {
    /// Element selector.
    pub const fn id(self) -> Id {
        self.id
    }
    /// Logical payload length.
    pub const fn len(self) -> usize {
        self.len
    }
    /// No payload.
    pub const fn is_empty(self) -> bool {
        self.len == 0
    }
    /// Full encoded bytes, including element and fragment headers.
    pub const fn raw(self) -> &'a [u8] {
        self.raw
    }
    /// Borrow the body directly when no continuation is present.
    pub const fn body(self) -> Option<&'a [u8]> {
        if self.fragments.is_empty() {
            Some(self.first)
        } else {
            None
        }
    }
    /// Iterate payload pieces without allocation.
    pub fn parts(self) -> impl Iterator<Item = &'a [u8]> {
        let mut tail = self.fragments;
        core::iter::once(self.first).chain(core::iter::from_fn(move || {
            if tail.is_empty() {
                return None;
            }
            let (part, rest) = tail[2..].split_at(usize::from(tail[1]));
            tail = rest;
            Some(part)
        }))
    }
    /// Reassemble the body, leaving `out` unchanged on failure.
    pub fn copy(self, out: &mut [u8]) -> Result<usize> {
        if out.len() < self.len {
            return Err(Error::Space);
        }
        let mut offset = 0;
        for part in self.parts() {
            out[offset..offset + part.len()].copy_from_slice(part);
            offset += part.len();
        }
        Ok(offset)
    }
}

/// A checked stream of elements. Terminates after the first error.
#[derive(Debug, Clone)]
pub struct Elements<'a>(&'a [u8]);
impl<'a> Elements<'a> {
    /// Walk an IE blob without a fixed header.
    pub const fn new(bytes: &'a [u8]) -> Self {
        Self(bytes)
    }
    /// Find the first matching selector. Propagate malformed entries
    /// encountered before it.
    pub fn first(self, id: Id) -> Result<Option<Element<'a>>> {
        for entry in self {
            let element = entry?;
            if element.id == id {
                return Ok(Some(element));
            }
        }
        Ok(None)
    }
    /// Check the complete stream, including trailing headers.
    pub fn validate(mut self) -> Result<()> {
        self.try_for_each(|e| e.map(|_| ()))
    }
}
impl<'a> Iterator for Elements<'a> {
    type Item = Result<Element<'a>>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.0.is_empty() {
            return None;
        }
        let bytes = core::mem::take(&mut self.0);
        let result = parse(bytes);
        if let Ok(element) = result {
            self.0 = &bytes[element.raw.len()..];
        }
        Some(result)
    }
}
impl core::iter::FusedIterator for Elements<'_> {}

fn parse(bytes: &[u8]) -> Result<Element<'_>> {
    let (&[kind, size], body) = bytes.split_first_chunk().ok_or(Error::Short)?;
    let (mut first, mut rest) = body
        .split_at_checked(usize::from(size))
        .ok_or(Error::Short)?;
    let id = match kind {
        FRAGMENT => return Err(Error::Malformed),
        EXTENSION => {
            let (&ext, payload) = first.split_first().ok_or(Error::Malformed)?;
            first = payload;
            Id::Extended(ext)
        }
        _ => Id::Basic(kind),
    };
    let start = rest;
    let mut len = first.len();
    let mut full = size == 255;
    while full && rest.first() == Some(&FRAGMENT) {
        let &next = rest.get(1).ok_or(Error::Short)?;
        if next == 0 {
            return Err(Error::Malformed);
        }
        rest = rest.get(2 + usize::from(next)..).ok_or(Error::Short)?;
        len += usize::from(next);
        full = next == 255;
    }
    Ok(Element {
        id,
        first,
        fragments: &start[..start.len() - rest.len()],
        len,
        raw: &bytes[..bytes.len() - rest.len()],
    })
}

/// Encode a single IE and any fragments needed to keep all length
/// octets within one byte. Basic 242 and 255 are reserved.
pub fn write(id: Id, mut body: &[u8], out: &mut [u8]) -> Result<usize> {
    let ext = match id {
        Id::Basic(FRAGMENT | EXTENSION) => return Err(Error::Malformed),
        Id::Basic(_) => 0,
        Id::Extended(_) => 1,
    };
    let first = body.len().min(255 - ext);
    let required = body.len() + ext + 2 + 2 * (body.len() - first).div_ceil(255);
    if out.len() < required {
        return Err(Error::Space);
    }
    match id {
        Id::Basic(kind) => out[0] = kind,
        Id::Extended(kind) => {
            out[0] = EXTENSION;
            out[2] = kind;
        }
    }
    out[1] = (first + ext) as u8;
    out[2 + ext..2 + ext + first].copy_from_slice(&body[..first]);
    body = &body[first..];
    let mut at = 2 + ext + first;
    for fragment in body.chunks(255) {
        out[at] = FRAGMENT;
        out[at + 1] = fragment.len() as u8;
        out[at + 2..at + 2 + fragment.len()].copy_from_slice(fragment);
        at += fragment.len() + 2;
    }
    Ok(required)
}
