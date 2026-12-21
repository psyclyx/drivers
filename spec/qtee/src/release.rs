//! Asynchronous release lists, linux: qcomtee_fetch_async_reqs,
//! process_piggyback_data.
use crate::{Error, Object, Operation, Result};
use hw::ByteSource;
/// Protocol version 1.2.
pub const ASYNC_VERSION: u32 = 0x0001_0002;
/// Iterator over the unused outbound buffer tail.
pub struct Releases<'a, S: ?Sized> {
    src: &'a S,
    offset: usize,
}
/// A checked span of non-secure object identifiers. Validate each handle
/// against the local registry before committing a reference change.
pub struct Release<'a, S: ?Sized> {
    src: &'a S,
    offset: usize,
    count: usize,
    version: u32,
}
fn valid(id: Object) -> Result<Object> {
    if !id.local() || id == Object::KERNEL {
        Err(Error::Object)
    } else {
        Ok(id)
    }
}
pub(crate) fn span(count: u32) -> Result<usize> {
    (count as usize)
        .checked_mul(4)
        .and_then(|n| n.checked_add(12))
        .and_then(|n| n.checked_next_multiple_of(8))
        .ok_or(Error::Length)
}
/// Write a padded version 1 release list into the asynchronous tail.
pub fn encode_release(dst: &mut [u8], version: u32, ids: &[Object]) -> Result<usize> {
    if version >> 16 != 1 {
        return Err(Error::Version);
    }
    let count = u32::try_from(ids.len()).map_err(|_| Error::Length)?;
    let n = span(count)?;
    if n > dst.len() {
        return Err(Error::Length);
    }
    for &id in ids {
        valid(id)?;
    }
    dst[..n].fill(0);
    dst[..4].copy_from_slice(&version.to_le_bytes());
    dst[4..8].copy_from_slice(&u32::from(Operation::RELEASE.0).to_le_bytes());
    dst[8..12].copy_from_slice(&count.to_le_bytes());
    for (i, id) in ids.iter().enumerate() {
        dst[12 + i * 4..16 + i * 4].copy_from_slice(&id.0.to_le_bytes());
    }
    Ok(n)
}
impl<'a, S: ByteSource + ?Sized> Releases<'a, S> {
    /// At final completion pass offset zero. During a callback pass
    /// the request's aligned [`crate::Message::used`] length.
    pub fn new(src: &'a S, offset: usize) -> Result<Self> {
        if !offset.is_multiple_of(8) || offset > src.len() {
            return Err(Error::Offset);
        }
        Ok(Self { src, offset })
    }
    fn read(&mut self) -> Result<Option<Release<'a, S>>> {
        let offset = self.offset;
        let available = self.src.len() - offset;
        if available == 0 {
            return Ok(None);
        }
        if available < 4 {
            return Err(Error::Length);
        }
        let version = self.src.u32_at(offset);
        if version == 0 {
            return Ok(None);
        }
        if version >> 16 != 1 {
            return Err(Error::Version);
        }
        if available < 12 {
            return Err(Error::Length);
        }
        if self.src.u32_at(offset + 4) != u32::from(Operation::RELEASE.0) {
            return Err(Error::Operation);
        }
        let count = self.src.u32_at(offset + 8);
        let len = span(count)?;
        if len > available {
            return Err(Error::Length);
        }
        self.offset += len;
        Ok(Some(Release {
            src: self.src,
            offset: offset + 12,
            count: count as usize,
            version,
        }))
    }
}
impl<'a, S: ByteSource + ?Sized> Iterator for Releases<'a, S> {
    type Item = Result<Release<'a, S>>;
    fn next(&mut self) -> Option<Self::Item> {
        match self.read() {
            Ok(Some(record)) => Some(Ok(record)),
            other => {
                self.offset = self.src.len();
                other.transpose()
            }
        }
    }
}
impl<S: ByteSource + ?Sized> Release<'_, S> {
    /// Protocol version in major/minor order.
    pub const fn version(&self) -> u32 {
        self.version
    }
    /// Read each identifier only when needed. No handle is valid until
    /// the recipient confirms its live reference count.
    pub fn objects(&self) -> impl ExactSizeIterator<Item = Result<Object>> + '_ {
        (0..self.count).map(|i| valid(Object(self.src.u32_at(self.offset + 4 * i))))
    }
}
