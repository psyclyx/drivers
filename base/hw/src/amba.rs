//! AMBA PrimeCell identification (Linux `drivers/amba/bus.c`,
//! `include/linux/amba/bus.h`).
//!
//! Every PrimeCell (PL011 UART, PL031 RTC, PL061 GPIO, ...) ends its 4 KiB
//! register page with eight identification bytes: `PeriphID0..3` at
//! `0xfe0..0xfec` form the 32-bit peripheral id Linux matches
//! `struct amba_id` tables against, and `PCellID0..3` at `0xff0..0xffc`
//! must read as `0xb105f00d`. The drivers here key their vendor tables on
//! the same `(id, mask)` pairs their Linux counterparts do.

use crate::error::{Error, Vocabulary};
use crate::mmio::Mmio;

/// Offset of `PeriphID0`; `PeriphID1..3` follow at 4-byte strides.
pub const PERIPH_ID: usize = 0xfe0;
/// Offset of `PCellID0`; `PCellID1..3` follow at 4-byte strides.
pub const PCELL_ID: usize = 0xff0;
/// The PrimeCell id every AMBA peripheral reports (`AMBA_CID`).
pub const AMBA_CID: u32 = 0xb105_f00d;
/// `CORESIGHT_CID`: the other id `amba_device_add` accepts.
pub const CORESIGHT_CID: u32 = 0xb105_900d;

/// A PrimeCell peripheral id (`amba_device.periphid`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct AmbaId(pub u32);

impl AmbaId {
    /// Read `PeriphID0..3` from a PrimeCell's register page and check
    /// `PCellID`; `None` if the cell id is neither AMBA nor CoreSight (the
    /// page is not a PrimeCell, or nothing is there).
    /// [`identify`](Self::identify) tells those two apart.
    pub fn read_from<M: Mmio + ?Sized>(regs: &M) -> Option<Self> {
        Self::identify(regs).ok()
    }

    /// [`read_from`](Self::read_from), saying why there is no id: an
    /// identification register read all ones (each holds one byte, so a
    /// live cell never does: the device is gone), or the cell id is wrong
    /// (not a PrimeCell).
    ///
    /// ```
    /// use hw::{ArrayMmio, amba::{AmbaId, NotAmba}};
    ///
    /// let page = ArrayMmio::<1024>::new();
    /// assert_eq!(AmbaId::identify(&page), Err(NotAmba::NotPrimeCell { cid: 0 }));
    /// page.set_word(0xff0, u32::MAX);
    /// assert_eq!(AmbaId::identify(&page), Err(NotAmba::Gone));
    /// ```
    pub fn identify<M: Mmio + ?Sized>(regs: &M) -> Result<Self, NotAmba> {
        let mut pid = 0u32;
        let mut cid = 0u32;
        let mut ones = false;
        for i in 0..4 {
            let p = regs.read32(PERIPH_ID + 4 * i);
            let c = regs.read32(PCELL_ID + 4 * i);
            ones |= p == u32::MAX || c == u32::MAX;
            pid |= (p & 0xff) << (i * 8);
            cid |= (c & 0xff) << (i * 8);
        }
        if ones {
            Err(NotAmba::Gone)
        } else if cid == AMBA_CID || cid == CORESIGHT_CID {
            Ok(Self(pid))
        } else {
            Err(NotAmba::NotPrimeCell { cid })
        }
    }
    /// `amba_part`: bits 11:0, the part number (`0x011` for a PL011).
    #[must_use]
    pub const fn part(self) -> u32 {
        self.0 & 0xfff
    }
    /// `amba_manf` / `amba_vendor`: bits 19:12, the designer (`0x41` ARM).
    #[must_use]
    pub const fn designer(self) -> u32 {
        (self.0 >> 12) & 0xff
    }
    /// `amba_rev`: bits 23:20.
    #[must_use]
    pub const fn revision(self) -> u32 {
        (self.0 >> 20) & 0xf
    }
    /// `amba_config`: bits 31:24.
    #[must_use]
    pub const fn config(self) -> u32 {
        self.0 >> 24
    }
    /// Does this id match a `struct amba_id { id, mask }` row
    /// (`amba_lookup`: `(id & mask) == table.id`)?
    #[must_use]
    pub const fn matches(self, id: u32, mask: u32) -> bool {
        self.0 & mask == id
    }
}

/// Why [`AmbaId::identify`] found no PrimeCell id.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NotAmba {
    /// An identification register read all ones: nothing answers there
    /// (surprise removal, or an unmapped page).
    Gone,
    /// The page answers but its `PCellID` is neither [`AMBA_CID`] nor
    /// [`CORESIGHT_CID`].
    NotPrimeCell {
        /// The cell id read.
        cid: u32,
    },
}

/// A crate vocabulary that names "this page is not a PrimeCell" with one
/// of its own `Unsupported` rows, so [`NotAmba`] converts into the crate's
/// error with `?`: an id register reading all ones is `Error::Gone`, any
/// other non-PrimeCell page is [`NOT_PRIME_CELL`](Self::NOT_PRIME_CELL).
/// One line beside the crate's `errors!` table (the orphan rule keeps the
/// `From` impl here, in `hw`):
///
/// ```
/// pub const DEVICE: &str = "pl031";
/// hw::errors! {
///     pub enum Unsupported { NotPl031 => "peripheral id is not a PL031" }
/// }
/// impl hw::amba::AmbaVocab for Vocab {
///     const NOT_PRIME_CELL: Unsupported = Unsupported::NotPl031;
/// }
///
/// fn identify(page: &impl hw::Mmio) -> Result<hw::AmbaId> {
///     Ok(hw::AmbaId::identify(page)?)
/// }
///
/// fn main() {
///     let page = hw::ArrayMmio::<1024>::new();
///     assert_eq!(identify(&page), Err(Error::Unsupported(Unsupported::NotPl031)));
///     page.set_word(hw::amba::PERIPH_ID, u32::MAX);
///     assert_eq!(identify(&page), Err(Error::Gone));
/// }
/// ```
pub trait AmbaVocab: Vocabulary {
    /// The crate's "not this cell" row, for a page whose `PCellID` is
    /// wrong.
    const NOT_PRIME_CELL: Self::Unsupported;
}

impl<V: AmbaVocab> From<NotAmba> for Error<V> {
    /// `Gone` stays `Gone`; a page that is not a PrimeCell is the crate's
    /// [`AmbaVocab::NOT_PRIME_CELL`].
    #[inline]
    fn from(n: NotAmba) -> Self {
        match n {
            NotAmba::Gone => Self::Gone,
            NotAmba::NotPrimeCell { .. } => Self::Unsupported(V::NOT_PRIME_CELL),
        }
    }
}

/// `AMBA_VENDOR_ARM`.
pub const VENDOR_ARM: u32 = 0x41;
/// `AMBA_VENDOR_ST`.
pub const VENDOR_ST: u32 = 0x80;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::array_mmio::ArrayMmio;

    fn cell(pid: [u8; 4], cid: u32) -> ArrayMmio<1024> {
        let m = ArrayMmio::<1024>::new();
        for (i, b) in pid.iter().enumerate() {
            m.set_word(PERIPH_ID + 4 * i, u32::from(*b));
        }
        for i in 0..4 {
            m.set_word(PCELL_ID + 4 * i, (cid >> (8 * i)) & 0xff);
        }
        m
    }

    #[test]
    fn qemu_pl011_and_pl031() {
        // QEMU hw/char/pl011.c pl011_id_arm and hw/rtc/pl031.c pl031_id.
        let uart = cell([0x11, 0x10, 0x14, 0x00], AMBA_CID);
        let id = AmbaId::read_from(&uart).unwrap();
        assert_eq!(id, AmbaId(0x0014_1011));
        assert_eq!(id.part(), 0x011);
        assert_eq!(id.designer(), VENDOR_ARM);
        assert_eq!(id.revision(), 1);
        assert_eq!(id.config(), 0);
        assert!(id.matches(0x0004_1011, 0x000f_ffff), "pl011_ids[0]");
        assert!(!id.matches(0x0038_0802, 0x00ff_ffff), "not the ST variant");
        let rtc = cell([0x31, 0x10, 0x04, 0x00], AMBA_CID);
        let id = AmbaId::read_from(&rtc).unwrap();
        assert!(id.matches(0x0004_1031, 0x000f_ffff), "pl031_ids[0]");
        assert_eq!(id.revision(), 0);
        let cs = cell([0x31, 0x10, 0x04, 0x00], CORESIGHT_CID);
        assert!(AmbaId::read_from(&cs).is_some());
        let junk = cell([0x31, 0x10, 0x04, 0x00], 0);
        assert!(AmbaId::read_from(&junk).is_none());
        let ones = ArrayMmio::<1024>::new();
        for i in 0..8 {
            ones.set_word(PERIPH_ID + 4 * i, u32::MAX);
        }
        assert!(AmbaId::read_from(&ones).is_none(), "bus returning all ones");
        assert_eq!(AmbaId::identify(&ones), Err(NotAmba::Gone));
        assert_eq!(
            AmbaId::identify(&junk),
            Err(NotAmba::NotPrimeCell { cid: 0 })
        );
        // One byte register going all ones mid-read is enough.
        uart.set_word(PCELL_ID + 12, u32::MAX);
        assert_eq!(AmbaId::identify(&uart), Err(NotAmba::Gone));
        assert_eq!(AmbaId::default(), AmbaId(0));
        assert_eq!(VENDOR_ST, 0x80);
    }
}
