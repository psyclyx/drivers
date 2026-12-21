//! Four-byte aligned option lists used by NAN and PROXD.
//! linux: bcmxtlv.c bcm_pack_xtlv_entry and bcm_unpack_xtlv_buf.
use crate::{Invalid, Result};
use hw::ByteSource;

// The dry run and the encoder use the same lengths. At most u16::MAX
// bytes are ever counted, including nested XTLVs and alignment.
pub(super) struct Writer<'a> {
    pub(super) out: Option<&'a mut [u8]>,
    pub(super) at: usize,
}
impl Writer<'_> {
    pub(super) fn reserve(&mut self, n: usize) -> Result<Option<&mut [u8]>> {
        if n > usize::from(u16::MAX) - self.at
            || self.out.as_ref().is_some_and(|b| self.at + n > b.len())
        {
            return Err(Invalid::Command.into());
        }
        let start = self.at;
        self.at += n;
        Ok(self.out.as_deref_mut().map(|b| &mut b[start..self.at]))
    }
    pub(super) fn put(&mut self, v: &[u8]) -> Result<()> {
        if let Some(dst) = self.reserve(v.len())? {
            dst.copy_from_slice(v);
        }
        Ok(())
    }
    pub(super) fn zeros(&mut self, n: usize) -> Result<()> {
        if let Some(dst) = self.reserve(n)? {
            dst.fill(0);
        }
        Ok(())
    }
    pub(super) fn align(&mut self, n: usize) -> Result<()> {
        self.zeros((4 - (n & 3)) & 3)
    }
    pub(super) fn option(&mut self, id: u16, data: &[u8]) -> Result<()> {
        if !data.is_empty() {
            self.put(&id.to_le_bytes())?;
            self.put(
                &u16::try_from(data.len())
                    .map_err(|_| Invalid::Command)?
                    .to_le_bytes(),
            )?;
            self.put(data)?;
            // Alignment is relative to this list. Some lists start two
            // bytes past a dword in the containing packed structure.
            self.align(data.len())?;
        }
        Ok(())
    }
}

// Return one XTLV and the remainder, accepting a final unpadded
// element when the firmware reports only the used length.
pub(super) fn xtlv(bytes: &[u8], padded: bool) -> Option<(u16, &[u8], &[u8])> {
    let head = bytes.get(..4)?;
    let end = 4 + usize::from(head.u16_at(2));
    let data = bytes.get(4..end)?;
    let next = if padded && end < bytes.len() {
        end.next_multiple_of(4)
    } else {
        end
    };
    Some((head.u16_at(0), data, bytes.get(next..)?))
}
