//! TREX trace point and packet filter packing.
use crate::{Error, Invalid, Result};
use coresight::TraceId;

/// Largest address or mask field.
pub const ADDRESS: u64 = (1 << 36) - 1;
/// TREX input format.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Format {
    /// Format zero with a split bus address.
    Address {
        /// Match value.
        value: u64,
        /// Address bits excluded from comparison.
        ignore: u64,
    },
    /// Format one carries no address comparison.
    Path,
}
/// TREX trigger fields. A mask bit of one excludes that bit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Filter {
    /// Trace point data format.
    pub format: Format,
    /// ARPATH match.
    pub path: u8,
    /// ARPATH ignore mask.
    pub ignore_path: u8,
    /// Match the raw RDWR bit or ignore it.
    pub rdwr: Option<bool>,
}

/// Upstream TREX connection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Selector {
    /// Aligned byte offset within the supplied system bank.
    pub offset: usize,
    /// Initial debug trace value.
    pub base: u16,
    /// One-based trace point, one through six.
    pub point: u8,
    /// BDU mux control word.
    pub mux: u32,
}

/// One bus monitor route.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Input connection.
    pub selector: Selector,
    /// Trigger criteria.
    pub filter: Filter,
    /// Trace ID reserved on the downstream path.
    pub id: TraceId,
}

/// Hardware programming image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Image {
    /// Match words.
    pub matches: [u32; 2],
    /// Ignore masks.
    pub masks: [u32; 2],
    /// TREX register value.
    pub control: u32,
}

impl Config {
    /// linux: trex_bus_store and bdu_setup. An inactive TREX point is
    /// represented by stop, never by a live configuration with point zero.
    pub const fn image(self) -> Result<Image> {
        let sel = self.selector;
        if !sel.offset.is_multiple_of(4) {
            return Err(Error::Invalid(Invalid::Register));
        }
        if sel.point == 0 || sel.point > 6 {
            return Err(Error::Invalid(Invalid::Point(sel.point)));
        }
        let Some(index) = sel.base.checked_add(sel.point as u16) else {
            return Err(Error::Invalid(Invalid::Index));
        };
        let base = ((index as u32) << 16) | 1;
        let f = self.filter;
        let rw = matches!(f.rdwr, Some(true)) as u32;
        let skip = f.rdwr.is_none() as u32;
        let path = f.path as u32;
        let mask = f.ignore_path as u32;
        match f.format {
            Format::Address { value, ignore } => {
                if (value | ignore) > ADDRESS {
                    return Err(Error::Invalid(Invalid::Address));
                }
                Ok(Image {
                    matches: [
                        (rw << 30) | ((value >> 6) as u32),
                        (path << 17) | (value as u32 & 63),
                    ],
                    masks: [
                        0x8000_0000 | (skip << 30) | ((ignore >> 6) as u32),
                        0xfe01_ffc0 | (mask << 17) | (ignore as u32 & 63),
                    ],
                    control: base,
                })
            }
            Format::Path => Ok(Image {
                matches: [(path << 8) | (rw << 24), 0],
                masks: [0xfeff_00ff | (mask << 8) | (skip << 24), u32::MAX],
                control: base | 0x100,
            }),
        }
    }
}
