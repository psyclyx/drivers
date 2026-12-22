//! Module identifiers for firmware and calibration selection.
//!
//! linux: `dhd_custom_cis.c` dhd_parse_board_information_bcm,
//! `dhd.h` MAX_VID_LEN and `include/sbpcmcia.h` HNBU_BOARDTYPE.
use crate::{Fault, Result};

const HNBU: u8 = 0x80;
const VENDOR: u8 = 0x81;
const BOARD: u8 = 0x1b;

/// Read-only card information structure (CIS) identity. No module
/// naming policy or filename is inferred from these fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Module {
    vendor: [u8; 8],
    len: u8,
    /// HNBU board type. The Linux filename selector uses its low byte.
    pub board_type: u16,
}
impl Module {
    /// Vendor identifier as programmed, including embedded zeros.
    pub fn vendor(&self) -> &[u8] {
        &self.vendor[..usize::from(self.len)]
    }
    /// Read the first complete vendor and type pair from a sequence
    /// of CIS tuples. An unprogrammed or incomplete pair gives None.
    /// A declared length crossing the aperture or inconsistent metadata
    /// is a device error. Bytes following the pair are ignored.
    pub fn parse(mut raw: &[u8]) -> Result<Option<Self>> {
        if raw.first() != Some(&HNBU) {
            return Ok(None);
        }
        let mut out = Self {
            vendor: [0; 8],
            len: 0,
            board_type: 0,
        };
        while !raw.is_empty() {
            raw = out.take_tuple(raw)?;
            if out.is_complete() {
                return Ok(Some(out));
            }
        }
        Ok(None)
    }
    pub(crate) const fn is_complete(&self) -> bool {
        self.len != 0 && self.board_type != 0
    }
    /// Take in the first tuple of `raw` and return what follows it:
    /// nothing after the end marker.
    pub(crate) fn take_tuple<'a>(&mut self, raw: &'a [u8]) -> Result<&'a [u8]> {
        let (&id, tail) = raw.split_first().ok_or(Fault::Cis)?;
        match id {
            0 => return Ok(tail),
            0xff => return Ok(&[]),
            _ => {}
        }
        let (&len, rest) = tail.split_first().ok_or(Fault::Cis)?;
        let (body, next) = rest.split_at_checked(usize::from(len)).ok_or(Fault::Cis)?;
        if id != HNBU {
            return Ok(next);
        }
        let (&tag, data) = body.split_first().ok_or(Fault::Cis)?;
        match tag {
            VENDOR => {
                if data.is_empty() || data.len() > self.vendor.len() || self.len != 0 {
                    return Err(Fault::Cis.into());
                }
                self.vendor[..data.len()].copy_from_slice(data);
                self.len = data.len() as u8;
            }
            BOARD => {
                let value = match data {
                    [low] => u16::from(*low),
                    [low, high] => u16::from_le_bytes([*low, *high]),
                    _ => return Err(Fault::Cis.into()),
                };
                if self.board_type != 0 {
                    return Err(Fault::Cis.into());
                }
                self.board_type = value;
            }
            _ => {}
        }
        Ok(next)
    }
    /// What any number of tuples can have left, complete or not.
    #[cfg(kani)]
    pub(crate) fn any() -> Self {
        let out = Self {
            vendor: kani::any(),
            len: kani::any(),
            board_type: kani::any(),
        };
        kani::assume(usize::from(out.len) <= out.vendor.len());
        out
    }
}
