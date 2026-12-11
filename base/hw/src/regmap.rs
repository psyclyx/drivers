//! Register maps as data: names, offsets, widths and fields that tooling
//! can read.
//!
//! A driver's `regs.rs` declares its registers once with
//! [`regs!`](crate::regs). That emits the `Reg` constants the driver uses
//! (unchanged API) and a [`RegMap`] describing them, which a tracer uses
//! to print `wr32 CC <- {EN=1 CSS=0 MPS=0}` instead of `wr32 0x14 <- 0x1`,
//! a fence auditor uses to tell a doorbell from a configuration write, and
//! a device model uses as its one source of offsets.
//!
//! ```
//! hw::bitfield! {
//!     /// Controller Configuration.
//!     pub struct Cc(u32) {
//!         EN: [0],
//!         MPS: [7..11],
//!     }
//! }
//!
//! hw::regs! {
//!     /// NVMe controller registers (`include/linux/nvme.h`).
//!     pub map NVME {
//!         /// Controller Capabilities.
//!         NVME_REG_CAP: u64 = 0x00;
//!         /// Controller Configuration.
//!         NVME_REG_CC: Cc = 0x14;
//!         /// Interrupt Mask Set: never publishes memory.
//!         NVME_REG_INTMS: u32 = 0x0c, unordered;
//!         /// The doorbells; the stride is `CAP.DSTRD`, known at run time.
//!         NVME_REG_DBS: u32 = 0x1000, region;
//!     }
//! }
//!
//! use hw::regmap::{Shape, Width, lookup};
//! // The constants are ordinary `Reg`s.
//! assert_eq!(NVME_REG_CC.offset, 0x14);
//! // The map names them.
//! let hit = lookup(NVME, 0x14).unwrap();
//! assert_eq!((hit.reg.name, hit.reg.width), ("NVME_REG_CC", Width::W32));
//! assert_eq!(hit.reg.fields[1].name, "MPS");
//! assert_eq!(lookup(NVME, 0x04).unwrap().reg.name, "NVME_REG_CAP"); // upper half
//! assert_eq!(lookup(NVME, 0x100c).unwrap().byte, 0xc);
//! assert!(!lookup(NVME, 0x0c).unwrap().reg.ordered);
//! assert_eq!(NVME[3].shape, Shape::Region);
//! ```

/// Width of a register access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Width {
    /// 8 bits.
    W8,
    /// 16 bits.
    W16,
    /// 32 bits.
    W32,
    /// 64 bits.
    W64,
}

impl Width {
    /// The width of a register of type `T` (a primitive or a
    /// [`bitfield!`](crate::bitfield) over one). A type of any other size
    /// is a compile-time error where this is evaluated in a `const`.
    #[must_use]
    pub const fn of<T>() -> Self {
        match core::mem::size_of::<T>() {
            1 => Self::W8,
            2 => Self::W16,
            4 => Self::W32,
            8 => Self::W64,
            _ => panic!("a register is 1, 2, 4 or 8 bytes wide"),
        }
    }
    /// Width in bytes.
    #[must_use]
    pub const fn bytes(self) -> usize {
        match self {
            Self::W8 => 1,
            Self::W16 => 2,
            Self::W32 => 4,
            Self::W64 => 8,
        }
    }
}

/// One named field of a register, width-erased for tooling.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct FieldInfo {
    /// The field's name (`"EN"`).
    pub name: &'static str,
    /// Index of its least significant bit.
    pub shift: u32,
    /// Width in bits.
    pub width: u32,
}

impl FieldInfo {
    /// The field's value in `raw`, right-aligned.
    #[must_use]
    pub const fn get(&self, raw: u64) -> u64 {
        (raw >> self.shift) & crate::bits::mask_u64(0, self.width)
    }
}

/// A register value type's fields, for [`RegInfo::fields`].
///
/// [`bitfield!`](crate::bitfield) implements it; the primitive integers
/// have no fields. A hand-written register type implements it with
/// `const INFO: &'static [FieldInfo] = &[];` or its own list.
pub trait Fields {
    /// The fields, in declaration order.
    const INFO: &'static [FieldInfo];
}

impl Fields for u8 {
    const INFO: &'static [FieldInfo] = &[];
}
impl Fields for u16 {
    const INFO: &'static [FieldInfo] = &[];
}
impl Fields for u32 {
    const INFO: &'static [FieldInfo] = &[];
}
impl Fields for u64 {
    const INFO: &'static [FieldInfo] = &[];
}

/// How much address space one row of a map covers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Shape {
    /// One register.
    One,
    /// `count` registers `stride` bytes apart (per-port blocks, interrupt
    /// vectors). The constant names element 0; the driver reaches element
    /// `n` with [`Reg::at`](crate::mmio::Reg::at)`(n, stride)`.
    Array {
        /// Number of elements.
        count: usize,
        /// Bytes between elements.
        stride: usize,
    },
    /// An open-ended area from the offset onwards whose layout is known
    /// only at run time (NVMe doorbells at `0x1000 + (2y + q) << (2 +
    /// CAP.DSTRD)`). Matches every offset at or above it up to the next
    /// row.
    Region,
}

/// One row of a [`RegMap`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct RegInfo {
    /// The register's name, as in the spec and the Linux `#define`.
    pub name: &'static str,
    /// Byte offset of (the first element of) the register.
    pub offset: usize,
    /// Access width.
    pub width: Width,
    /// Named fields, if the value type has any.
    pub fields: &'static [FieldInfo],
    /// One register, an array, or a run-time region.
    pub shape: Shape,
    /// Can a write here publish memory to the device (a doorbell, a
    /// queue-enable, a mode change)? `false` (row attribute `unordered`)
    /// for registers that never do, such as interrupt masks; the fence
    /// auditor does not require a `Fence::DmaWrite` before them.
    pub ordered: bool,
}

impl RegInfo {
    /// One ordered register. The `regs!` row attributes are the builder
    /// methods below, applied in order.
    #[must_use]
    pub const fn new(
        name: &'static str,
        offset: usize,
        width: Width,
        fields: &'static [FieldInfo],
    ) -> Self {
        Self {
            name,
            offset,
            width,
            fields,
            shape: Shape::One,
            ordered: true,
        }
    }
    /// Row attribute `array(count, stride)`.
    #[must_use]
    pub const fn array(self, count: usize, stride: usize) -> Self {
        Self {
            shape: Shape::Array { count, stride },
            ..self
        }
    }
    /// Row attribute `region`.
    #[must_use]
    pub const fn region(self) -> Self {
        Self {
            shape: Shape::Region,
            ..self
        }
    }
    /// Row attribute `unordered`.
    #[must_use]
    pub const fn unordered(self) -> Self {
        Self {
            ordered: false,
            ..self
        }
    }

    /// If `offset` falls inside this row: the element index and the byte
    /// within the element (within the region, for a region). A region's
    /// upper end is decided by [`lookup`], not here.
    #[must_use]
    pub const fn locate(&self, offset: usize) -> Option<(usize, usize)> {
        let Some(rel) = offset.checked_sub(self.offset) else {
            return None;
        };
        match self.shape {
            Shape::One => {
                if rel < self.width.bytes() {
                    Some((0, rel))
                } else {
                    None
                }
            }
            Shape::Array { count, stride } => {
                if stride == 0 {
                    return if rel < self.width.bytes() {
                        Some((0, rel))
                    } else {
                        None
                    };
                }
                let (index, byte) = (rel / stride, rel % stride);
                if index < count && byte < self.width.bytes() {
                    Some((index, byte))
                } else {
                    None
                }
            }
            Shape::Region => Some((0, rel)),
        }
    }
}

/// A device's register map: the rows of one [`regs!`](crate::regs) block.
pub type RegMap = &'static [RegInfo];

/// Where an access landed in a map.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Hit {
    /// The row.
    pub reg: &'static RegInfo,
    /// The array element (0 for a single register or a region).
    pub index: usize,
    /// The byte within the element (within the region, for a region), so
    /// the upper half of a 64-bit register reads as `CAP+4`.
    pub byte: usize,
}

/// The row of `map` an access at `offset` touches.
///
/// Fixed rows win over regions; among regions the one with the highest
/// base at or below `offset` wins, so a region ends where the next row
/// begins. Two rows at one offset (a register with two meanings, such as
/// the 8254's mode and read-back commands) resolve to the first.
#[must_use]
pub fn lookup(map: RegMap, offset: usize) -> Option<Hit> {
    let mut region: Option<&'static RegInfo> = None;
    for reg in map {
        if reg.shape == Shape::Region {
            if reg.offset <= offset && region.is_none_or(|r| reg.offset > r.offset) {
                region = Some(reg);
            }
            continue;
        }
        if let Some((index, byte)) = reg.locate(offset) {
            return Some(Hit { reg, index, byte });
        }
    }
    let reg = region?;
    // A fixed row above the region's base and at or below `offset` ends it.
    if map
        .iter()
        .any(|r| r.shape != Shape::Region && r.offset > reg.offset && r.offset <= offset)
    {
        return None;
    }
    Some(Hit {
        reg,
        index: 0,
        byte: offset - reg.offset,
    })
}

/// Declare a device's registers: the `Reg` constants a driver uses and a
/// [`RegMap`] that names them for tooling.
///
/// ```ignore
/// hw::regs! {
///     /// The 8254's four byte ports (`include/linux/i8253.h`).
///     pub map PIT {
///         /// Channel 0's counter (port 0x40): the system tick.
///         PIT_CH0: u8 = 0x0;
///         PIT_CH1: u8 = 0x1;
///         /// The control word register (write-only).
///         PIT_MODE: ControlWord = 0x3;
///         /// Per-channel blocks.
///         CH_CTRL: u32 = 0x100, array(4, 0x20);
///         /// Interrupt mask: never publishes memory.
///         INT_MASK: u32 = 0x10, unordered;
///         /// Doorbells with a run-time stride.
///         DB: u32 = 0x1000, region;
///     }
/// }
/// ```
///
/// Each row is `NAME: Type = offset[, attribute]*;` and expands to exactly
/// the constant one would write by hand,
///
/// ```ignore
/// /// Channel 0's counter (port 0x40): the system tick.
/// pub const PIT_CH0: hw::Reg<u8> = hw::Reg::new(0x0);
/// ```
///
/// plus one entry of the map constant:
///
/// ```ignore
/// /// The 8254's four byte ports (`include/linux/i8253.h`).
/// pub const PIT: hw::regmap::RegMap = &[
///     RegInfo::new("PIT_CH0", 0x0, Width::of::<u8>(), <u8 as Fields>::INFO),
///     // …
///     RegInfo::new("CH_CTRL", 0x100, Width::of::<u32>(), <u32 as Fields>::INFO).array(4, 0x20),
///     RegInfo::new("INT_MASK", 0x10, Width::of::<u32>(), <u32 as Fields>::INFO).unordered(),
///     RegInfo::new("DB", 0x1000, Width::of::<u32>(), <u32 as Fields>::INFO).region(),
/// ];
/// ```
///
/// The attributes are the [`RegInfo`] builder methods of the same name:
/// `array(count, stride)`, `region`, `unordered`. The map's visibility
/// applies to every constant. `Type` must implement [`Fields`] (every
/// primitive and every `bitfield!` does).
#[macro_export]
macro_rules! regs {
    (
        $(#[$m:meta])*
        $vis:vis map $Map:ident {
            $(
                $(#[$rm:meta])*
                $R:ident : $T:ty = $off:expr $(, $attr:ident $( ( $($arg:expr),* $(,)? ) )? )* ;
            )*
        }
    ) => {
        $(
            $(#[$rm])*
            $vis const $R: $crate::mmio::Reg<$T> = $crate::mmio::Reg::new($off);
        )*

        $(#[$m])*
        $vis const $Map: $crate::regmap::RegMap = &[
            $(
                $crate::regmap::RegInfo::new(
                    ::core::stringify!($R),
                    $off,
                    $crate::regmap::Width::of::<$T>(),
                    <$T as $crate::regmap::Fields>::INFO,
                ) $( .$attr( $( $($arg),* )? ) )*,
            )*
        ];
    };
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    crate::bitfield! {
        struct Ctl(u32) {
            EN: [0],
            MODE: [4..8],
        }
    }

    crate::regs! {
        /// A test map.
        map MAP {
            CAP: u64 = 0x00;
            CTL: Ctl = 0x08;
            MASK: u32 = 0x0c, unordered;
            PORT: u32 = 0x100, array(4, 0x80);
            DB: u32 = 0x1000, region;
            MSIX: u32 = 0x2000;
            HI: u32 = 0x3000, region, unordered;
        }
    }

    #[test]
    fn constants_are_regs() {
        assert_eq!(CTL, crate::mmio::Reg::<Ctl>::new(8));
        assert_eq!(PORT.at(2, 0x80).offset, 0x200);
        assert_eq!(MAP.len(), 7);
        let offsets = [CAP.offset, MASK.offset, DB.offset, MSIX.offset, HI.offset];
        assert_eq!(offsets, [0, 0xc, 0x1000, 0x2000, 0x3000]);
    }

    #[test]
    fn fields_are_described() {
        let f = lookup(MAP, 0x08).unwrap().reg.fields;
        assert_eq!(f.len(), 2);
        assert_eq!((f[1].name, f[1].shift, f[1].width), ("MODE", 4, 4));
        assert_eq!(f[1].get(0x50), 5);
        assert_eq!(lookup(MAP, 0x0c).unwrap().reg.fields, &[] as &[FieldInfo]);
    }

    #[test]
    fn lookup_rows() {
        assert_eq!(
            lookup(MAP, 0x04).map(|h| (h.reg.name, h.byte)),
            Some(("CAP", 4))
        );
        assert_eq!(lookup(MAP, 0x10), None);
        let h = lookup(MAP, 0x182).unwrap();
        assert_eq!((h.reg.name, h.index, h.byte), ("PORT", 1, 2));
        assert_eq!(lookup(MAP, 0x184), None, "past the element");
        assert_eq!(lookup(MAP, 0x188), None, "between elements");
        assert_eq!(lookup(MAP, 0x300), None, "past the array");
        let h = lookup(MAP, 0x1abc).unwrap();
        assert_eq!((h.reg.name, h.byte), ("DB", 0xabc));
        assert_eq!(lookup(MAP, 0x2000).unwrap().reg.name, "MSIX");
        assert_eq!(lookup(MAP, 0x2004), None, "a fixed row ends the region");
        let h = lookup(MAP, 0x3008).unwrap();
        assert_eq!((h.reg.name, h.reg.ordered), ("HI", false));
        assert_eq!(lookup(MAP, 0x0fff), None);
    }

    proptest! {
        /// Every offset an array row reports maps back to itself.
        #[test]
        fn array_locate_inverts_at(n in 0usize..4, byte in 0usize..4) {
            let reg = MAP.iter().find(|r| r.name == "PORT").unwrap();
            let off = PORT.at(n, 0x80).offset + byte;
            prop_assert_eq!(reg.locate(off), Some((n, byte)));
            prop_assert_eq!(lookup(MAP, off).map(|h| (h.index, h.byte)), Some((n, byte)));
        }
    }
}
