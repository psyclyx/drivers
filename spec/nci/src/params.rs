//! NCI counted parameter lists. Standard configuration parameters have
//! a one-byte tag. Use a vendor-specific command for compound identifiers.
//! AOSP: nci_hmsgs.cc, nci_snd_core_set_config and nci_snd_core_get_config.
use crate::{Command, Error, op};
use core::fmt;

/// One borrowed TLV.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Tlv<'a> {
    /// Parameter identifier.
    pub tag: u8,
    /// Value without length.
    pub value: &'a [u8],
}
impl fmt::Debug for Tlv<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Tlv")
            .field("tag", &self.tag)
            .field("length", &self.value.len())
            .finish_non_exhaustive()
    }
}
/// Validated list of one-byte tag, one-byte length records.
#[derive(Clone, PartialEq, Eq)]
pub struct List<'a> {
    count: u8,
    bytes: &'a [u8],
}
impl fmt::Debug for List<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("List")
            .field("count", &self.count)
            .field("length", &self.bytes.len())
            .finish_non_exhaustive()
    }
}
pub(crate) fn field(bytes: &[u8]) -> Result<(&[u8], &[u8]), Error> {
    let (&n, data) = bytes.split_first().ok_or(Error::Length)?;
    data.split_at_checked(n.into()).ok_or(Error::Length)
}
fn record(bytes: &[u8]) -> Result<(Tlv<'_>, &[u8]), Error> {
    let (&tag, rest) = bytes.split_first().ok_or(Error::Length)?;
    let (value, tail) = field(rest)?;
    Ok((Tlv { tag, value }, tail))
}
impl<'a> List<'a> {
    /// Require exactly count TLVs with no trailing bytes.
    pub fn parse(count: u8, bytes: &'a [u8]) -> Result<Self, Error> {
        let mut tail = bytes;
        for _ in 0..count {
            tail = record(tail)?.1;
        }
        if !tail.is_empty() {
            return Err(Error::Length);
        }
        Ok(Self { count, bytes })
    }
    /// Decode a list with a leading one-byte record count.
    pub fn counted(bytes: &'a [u8]) -> Result<Self, Error> {
        let (&count, tail) = bytes.split_first().ok_or(Error::Length)?;
        Self::parse(count, tail)
    }
    /// Find the first matching tag.
    pub fn lookup(mut self, tag: u8) -> Option<&'a [u8]> {
        self.find(|tlv| tlv.tag == tag).map(|tlv| tlv.value)
    }
    /// Size including the one-byte count.
    pub fn size(values: &[Tlv<'_>]) -> Result<usize, Error> {
        if values.len() > 255 {
            return Err(Error::Length);
        }
        let mut n = 1;
        for value in values {
            if value.value.len() > 255 {
                return Err(Error::Length);
            }
            n += 2 + value.value.len();
        }
        Ok(n)
    }
    /// Encode the count and all parameters. Validation precedes writes.
    pub fn encode(out: &'a mut [u8], values: &[Tlv<'_>]) -> Result<&'a [u8], Error> {
        let n = Self::size(values)?;
        let b = out.get_mut(..n).ok_or(Error::Space)?;
        b[0] = values.len() as u8;
        let mut offset = 1;
        for Tlv { tag, value } in values {
            let end = offset + 2 + value.len();
            b[offset] = *tag;
            b[offset + 1] = value.len() as u8;
            b[offset + 2..end].copy_from_slice(value);
            offset = end;
        }
        Ok(b)
    }
}
impl<'a> Iterator for List<'a> {
    type Item = Tlv<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        let (item, tail) = record(self.bytes).ok()?;
        self.bytes = tail;
        self.count -= 1;
        Some(item)
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let count = usize::from(self.count);
        (count, Some(count))
    }
}
impl ExactSizeIterator for List<'_> {}
impl core::iter::FusedIterator for List<'_> {}
/// Set parameters. Encoding does not imply support for the selected IDs.
pub fn set<'a>(out: &'a mut [u8], values: &[Tlv<'_>]) -> Result<Command<'a>, Error> {
    Command::new(op::SET_CONFIG, List::encode(out, values)?)
}
/// Read standard parameter identifiers. On success pass the fields
/// after the response status to [`List::counted`].
pub fn get<'a>(out: &'a mut [u8], ids: &[u8]) -> Result<Command<'a>, Error> {
    let count = u8::try_from(ids.len()).map_err(|_| Error::Length)?;
    let payload = out.get_mut(..1 + ids.len()).ok_or(Error::Space)?;
    payload[0] = count;
    payload[1..].copy_from_slice(ids);
    Command::new(op::GET_CONFIG, payload)
}
