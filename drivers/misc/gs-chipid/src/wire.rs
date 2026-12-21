//! Linux variant fields and reversed-bit wafer lot encoding.
use crate::{Error, Result, Unsupported};
/// Product class, masked as in gs_chipid_get_chipid_info.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Product {
    /// First generation.
    Gs101 = 0x0984_5000,
    /// Second generation.
    Gs201 = 0x0985_5000,
    /// Zuma.
    Zuma = 0x0986_5000,
    /// Zuma Pro, using the Zuma layout.
    ZumaPro = 0x0987_5000,
}
impl Product {
    /// Decode the product independently of the low stepping bits.
    pub const fn decode(word: u32) -> Result<Self> {
        if word == u32::MAX {
            return Err(Error::Gone);
        }
        match word & 0xffff_f000 {
            0x0984_5000 => Ok(Self::Gs101),
            0x0985_5000 => Ok(Self::Gs201),
            0x0986_5000 => Ok(Self::Zuma),
            0x0987_5000 => Ok(Self::ZumaPro),
            id => Err(Error::Unsupported(Unsupported::Product(id))),
        }
    }
    /// HPM bytes used in gs_chipid_get_raw_str.
    pub const fn hpm_len(self) -> usize {
        match self {
            Self::Gs101 => 36,
            Self::Gs201 => 44,
            Self::Zuma => 64,
            Self::ZumaPro => 60,
        }
    }
    /// Exact length of the packed identity, HPM and ASV fields.
    pub const fn raw_len(self) -> usize {
        6 + self.hpm_len() + 16
    }
}
/// Public stepping and calibration version. Unique data is opt-in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Identity {
    /// Silicon family.
    pub product: Product,
    /// SOC_TYPE, including GS201's extra bits.
    pub soc_type: u8,
    /// Major revision.
    pub major: u8,
    /// Minor revision.
    pub minor: u8,
    /// Package revision.
    pub package: u8,
    /// Firmware DVFS table version.
    pub dvfs: u8,
}
impl Identity {
    /// Decode only the product and revision control words.
    pub fn decode(product: u32, rev: u32, dvfs: u8) -> Result<Self> {
        let chip = Product::decode(product)?;
        let high = (rev >> 20) as u8 & 15;
        let (major, extra) = if chip == Product::Gs201 {
            (high, high)
        } else {
            (product as u8 & 15, 0)
        };
        let package = if chip == Product::Gs101 {
            product >> 8
        } else {
            rev >> 24
        };
        Ok(Self {
            product: chip,
            soc_type: product as u8 | extra,
            major,
            minor: (rev >> 16) as u8 & 15,
            package: package as u8 & 3,
            dvfs,
        })
    }
    /// Major and minor revision nibbles.
    pub const fn revision(self) -> u8 {
        self.major << 4 | self.minor
    }
}
/// The low 21 bits of UNIQUE_ID0.
pub const fn lot_id(unique: u64) -> u32 {
    unique as u32 & 0x1f_ffff
}
/// Five ASCII bytes, chipid_dec_to_36. Reserved fab code three has
/// no printable lot prefix. The suffix retains the low four base-36 digits.
pub fn lot_code(unique: u64) -> Option<[u8; 5]> {
    let mut code = [0; 5];
    code[0] = match unique >> 42 & 3 {
        0 => b'N',
        1 => b'S',
        2 => b'A',
        _ => return None,
    };
    let mut n = (unique as u32).reverse_bits() >> 11;
    for b in code[1..].iter_mut().rev() {
        let digit = (n % 36) as u8;
        *b = if digit < 10 {
            b'0' + digit
        } else {
            b'A' + digit - 10
        };
        n /= 36;
    }
    Some(code)
}
/// A read must fit in a single documented region and in the actual
/// mapping. Unpopulated offsets between tables are never touched.
pub fn readable(span: u32, offset: u32, len: usize) -> bool {
    let Ok(len) = u32::try_from(len) else {
        return false;
    };
    let Some(end) = offset.checked_add(len) else {
        return false;
    };
    end <= span
        && (len == 0
            || matches!(
                (offset, end),
                (0..=11, 0..=12)
                    | (16..=19, 0..=20)
                    | (0x9000..=0x903f, 0..=0x9040)
                    | (0xa000..=0xa03f, 0..=0xa040)
                    | (0xc300..=0xc31f, 0..=0xc320)
            ))
}
