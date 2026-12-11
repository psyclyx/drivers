//! Bit-level register field manipulation and the [`bitfield!`](crate::bitfield) macro.
//!
//! Hardware registers are integers with named sub-ranges. A [`Field`] names
//! one such range at compile time; [`Bits`] is implemented for the integer
//! widths registers come in. Everything here is `const fn`, branch-free and
//! inlines to a shift and a mask.
//!
//! ```
//! use hw::bits::{Bits, Field};
//!
//! const MPS: Field<u32> = Field::new(7, 4); // bits 7..=10
//! let v: u32 = 0;
//! let v = v.with(MPS, 0b1010);
//! assert_eq!(v, 0b1010 << 7);
//! assert_eq!(v.get(MPS), 0b1010);
//! ```

/// A contiguous range of bits inside a register of type `T`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Field<T> {
    /// Index of the least significant bit of the field.
    pub shift: u32,
    /// Width in bits. Always `1..=T::BITS`.
    pub width: u32,
    _ty: core::marker::PhantomData<fn() -> T>,
}

impl<T: Bits> Field<T> {
    /// A field of `width` bits starting at bit `shift`.
    ///
    /// Panics at compile time (in a `const` context) or run time if the field
    /// does not fit in `T`.
    #[must_use]
    pub const fn new(shift: u32, width: u32) -> Self {
        assert!(width >= 1, "zero-width field");
        assert!(shift + width <= T::BITS, "field does not fit in register");
        Self {
            shift,
            width,
            _ty: core::marker::PhantomData,
        }
    }

    /// A single-bit field at bit `bit`.
    #[must_use]
    pub const fn bit(bit: u32) -> Self {
        Self::new(bit, 1)
    }

    /// The field spanning bits `lo..hi` (exclusive upper bound).
    #[must_use]
    pub const fn range(lo: u32, hi: u32) -> Self {
        assert!(hi > lo, "empty field range");
        Self::new(lo, hi - lo)
    }

    /// Largest value the field can hold.
    #[must_use]
    pub fn max(self) -> T {
        T::low_mask(self.width)
    }

    /// Mask of the field's bits, in place.
    #[must_use]
    pub fn mask(self) -> T {
        T::field_mask(self.shift, self.width)
    }
}

/// Mask of `width` bits starting at `shift`, as a `u64`. `const`-evaluable
/// building block for compile-time register layout checks.
#[must_use]
pub const fn mask_u64(shift: u32, width: u32) -> u64 {
    let low = if width >= 64 {
        u64::MAX
    } else {
        (1u64 << width) - 1
    };
    low << shift
}

/// Format a register value for `Debug`: with the `debug-fields` feature each
/// field is listed by name; without it only the raw hex value is printed.
/// Used by the [`bitfield!`](crate::bitfield) expansion so that the feature
/// check lives in this crate rather than in every user.
pub fn fmt_fields<T: Bits>(
    f: &mut core::fmt::Formatter<'_>,
    name: &str,
    raw: T,
    fields: &[(&str, Field<T>)],
) -> core::fmt::Result {
    if cfg!(feature = "debug-fields") {
        let mut s = f.debug_struct(name);
        s.field("raw", &format_args!("{raw:#x}"));
        for (fname, field) in fields {
            s.field(fname, &raw.get(*field));
        }
        s.finish()
    } else {
        write!(f, "{name}({raw:#x})")
    }
}

/// Integer types that registers come in.
///
/// Every method is a thin `const fn` over the primitive operation; the trait
/// exists only so [`Field`] can be generic over width.
pub trait Bits: Copy + Eq + Sized + core::fmt::Debug + core::fmt::LowerHex + 'static {
    /// Width of the type in bits.
    const BITS: u32;
    /// All-zero value.
    const ZERO: Self;

    /// `width` low bits set. `width == BITS` yields all ones.
    fn low_mask(width: u32) -> Self;
    /// `width` bits set starting at `shift`.
    fn field_mask(shift: u32, width: u32) -> Self;

    /// Extract `field`, right-aligned.
    fn get(self, field: Field<Self>) -> Self;
    /// Return `self` with `field` replaced by the low bits of `value`.
    /// Bits of `value` above the field width are discarded.
    fn with(self, field: Field<Self>, value: Self) -> Self;
    /// Return `self` with every bit of `field` cleared.
    fn without(self, field: Field<Self>) -> Self;
    /// Is `field` (typically single-bit) non-zero?
    fn is_set(self, field: Field<Self>) -> bool;
}

macro_rules! impl_bits {
    ($($t:ty),*) => {$(
        impl Bits for $t {
            const BITS: u32 = <$t>::BITS;
            const ZERO: Self = 0;

            #[inline(always)]
            fn low_mask(width: u32) -> Self {
                if width >= Self::BITS { !0 } else { (1 << width) - 1 }
            }
            #[inline(always)]
            fn field_mask(shift: u32, width: u32) -> Self {
                Self::low_mask(width) << shift
            }
            #[inline(always)]
            fn get(self, f: Field<Self>) -> Self {
                (self >> f.shift) & Self::low_mask(f.width)
            }
            #[inline(always)]
            fn with(self, f: Field<Self>, value: Self) -> Self {
                let m = Self::field_mask(f.shift, f.width);
                (self & !m) | ((value << f.shift) & m)
            }
            #[inline(always)]
            fn without(self, f: Field<Self>) -> Self {
                self & !Self::field_mask(f.shift, f.width)
            }
            #[inline(always)]
            fn is_set(self, f: Field<Self>) -> bool {
                self.get(f) != 0
            }
        }
    )*};
}
impl_bits!(u8, u16, u32, u64);

/// A register value: a primitive or a [`bitfield!`](crate::bitfield) newtype
/// over one.
///
/// Lets code that polls or masks registers be generic over the typed
/// registers a driver declares (`Reg<Csts>`) and the raw ones (`Reg<u32>`)
/// alike; see [`wait::wait_field`](crate::wait::wait_field).
pub trait Register: Copy {
    /// The integer the register is stored as.
    type Raw: Bits;
    /// The raw bits.
    fn raw(self) -> Self::Raw;
    /// From raw bits.
    fn from_raw(raw: Self::Raw) -> Self;
    /// Does the register read as all ones? On PCI that is what a read of a
    /// device that has left the bus returns (Linux `xhci_handshake` and
    /// `nvme_wait_ready` both test for it).
    #[inline(always)]
    fn is_all_ones(self) -> bool {
        self.raw() == Self::Raw::low_mask(Self::Raw::BITS)
    }
}

macro_rules! impl_register {
    ($($t:ty),*) => {$(
        impl Register for $t {
            type Raw = $t;
            #[inline(always)]
            fn raw(self) -> $t { self }
            #[inline(always)]
            fn from_raw(raw: $t) -> Self { raw }
        }
    )*};
}
impl_register!(u8, u16, u32, u64);

/// Define a typed register value with named fields.
///
/// ```
/// use hw::bitfield;
/// use hw::bits::Bits;
///
/// bitfield! {
///     /// NVMe Controller Configuration (CC).
///     pub struct Cc(u32) {
///         /// Enable.
///         EN: [0],
///         /// I/O Command Set Selected.
///         CSS: [4..7],
///         /// Memory Page Size, encoded as 2^(12 + MPS).
///         MPS: [7..11],
///         /// Shutdown Notification.
///         SHN: [14..16],
///     }
/// }
///
/// let cc = Cc(0).with(Cc::EN, 1).with(Cc::MPS, 0);
/// assert!(cc.is_set(Cc::EN));
/// assert_eq!(cc.get(Cc::SHN), 0);
/// assert_eq!(cc.0, 1);
/// ```
///
/// The generated type is a `#[repr(transparent)]` newtype with:
///
/// * one `pub const NAME: Field<T>` per field,
/// * `get`, `with`, `without`, `is_set` forwarding to [`Bits`],
/// * `const FIELDS: &[(&str, Field<T>)]` for diagnostics,
/// * [`Register`] and [`Access`](crate::mmio::Access) impls,
/// * a [`Fields`](crate::regmap::Fields) impl (the same list, width-erased,
///   for a [`regs!`](crate::regs) map),
/// * a compile-time assertion that no two fields overlap.
///
/// Fields are written `NAME: [bit]` for a single bit or `NAME: [lo..hi]`
/// for a half-open range, mirroring how datasheets print them.
#[macro_export]
macro_rules! bitfield {
    (
        $(#[$meta:meta])*
        $vis:vis struct $Name:ident($T:ty) {
            $(
                $(#[$fmeta:meta])*
                $FIELD:ident : [$($spec:tt)*]
            ),* $(,)?
        }
    ) => {
        $(#[$meta])*
        #[derive(Clone, Copy, PartialEq, Eq, Default, Hash)]
        #[repr(transparent)]
        $vis struct $Name(pub $T);

        #[allow(dead_code, missing_docs)]
        impl $Name {
            $(
                $(#[$fmeta])*
                $vis const $FIELD: $crate::bits::Field<$T> = $crate::bitfield!(@field $($spec)*);
            )*

            /// Every field, in declaration order.
            $vis const FIELDS: &'static [(&'static str, $crate::bits::Field<$T>)] = &[
                $( (stringify!($FIELD), Self::$FIELD), )*
            ];

            #[doc(hidden)]
            $vis const _NO_OVERLAP: () = {
                let fields = Self::FIELDS;
                let mut i = 0;
                while i < fields.len() {
                    let mi = $crate::bits::mask_u64(fields[i].1.shift, fields[i].1.width);
                    let mut j = i + 1;
                    while j < fields.len() {
                        let mj = $crate::bits::mask_u64(fields[j].1.shift, fields[j].1.width);
                        assert!(
                            mi & mj == 0,
                            concat!("overlapping fields in ", stringify!($Name)),
                        );
                        j += 1;
                    }
                    i += 1;
                }
            };

            /// Extract `field`, right-aligned.
            #[inline(always)]
            $vis const fn get(self, field: $crate::bits::Field<$T>) -> $T {
                ((self.0 >> field.shift) as u64 & $crate::bits::mask_u64(0, field.width)) as $T
            }
            /// Replace `field` with the low bits of `value`.
            #[inline(always)]
            #[must_use]
            $vis const fn with(self, field: $crate::bits::Field<$T>, value: $T) -> Self {
                let m = $crate::bits::mask_u64(field.shift, field.width) as $T;
                Self((self.0 & !m) | ((value << field.shift) & m))
            }
            /// Clear every bit of `field`.
            #[inline(always)]
            #[must_use]
            $vis const fn without(self, field: $crate::bits::Field<$T>) -> Self {
                Self(self.0 & !($crate::bits::mask_u64(field.shift, field.width) as $T))
            }
            /// Is `field` non-zero?
            #[inline(always)]
            $vis const fn is_set(self, field: $crate::bits::Field<$T>) -> bool {
                self.get(field) != 0
            }
            /// Does the register read as all ones (a device that has left
            /// the bus)? `const` twin of [`Register::is_all_ones`](crate::bits::Register::is_all_ones).
            #[inline(always)]
            $vis const fn is_all_ones(self) -> bool {
                self.0 == !0
            }
            /// The raw register value.
            #[inline(always)]
            $vis const fn raw(self) -> $T {
                self.0
            }
        }

        const _: () = <$Name>::_NO_OVERLAP;

        impl From<$T> for $Name {
            #[inline(always)]
            fn from(v: $T) -> Self { Self(v) }
        }
        impl From<$Name> for $T {
            #[inline(always)]
            fn from(v: $Name) -> Self { v.0 }
        }

        impl $crate::bits::Register for $Name {
            type Raw = $T;
            #[inline(always)]
            fn raw(self) -> $T { self.0 }
            #[inline(always)]
            fn from_raw(raw: $T) -> Self { Self(raw) }
        }

        impl $crate::regmap::Fields for $Name {
            const INFO: &'static [$crate::regmap::FieldInfo] = &[
                $(
                    $crate::regmap::FieldInfo {
                        name: stringify!($FIELD),
                        shift: Self::$FIELD.shift,
                        width: Self::$FIELD.width,
                    },
                )*
            ];
        }

        impl $crate::mmio::Access for $Name {
            #[inline(always)]
            fn read_from<M: $crate::mmio::Mmio + ?Sized>(mmio: &M, offset: usize) -> Self {
                Self(<$T as $crate::mmio::Access>::read_from(mmio, offset))
            }
            #[inline(always)]
            fn write_to<M: $crate::mmio::Mmio + ?Sized>(mmio: &M, offset: usize, value: Self) {
                <$T as $crate::mmio::Access>::write_to(mmio, offset, value.0)
            }
        }

        impl ::core::fmt::Debug for $Name {
            fn fmt(&self, f: &mut ::core::fmt::Formatter<'_>) -> ::core::fmt::Result {
                $crate::bits::fmt_fields(f, stringify!($Name), self.0, Self::FIELDS)
            }
        }
    };

    (@field $bit:literal) => { $crate::bits::Field::bit($bit) };
    (@field $lo:literal .. $hi:literal) => { $crate::bits::Field::range($lo, $hi) };
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    bitfield! {
        struct R(u32) {
            A: [0],
            B: [1..4],
            C: [4..32],
        }
    }

    #[test]
    fn roundtrip() {
        let r = R(0).with(R::B, 0b101).with(R::A, 1);
        assert_eq!(r.get(R::B), 0b101);
        assert!(r.is_set(R::A));
        assert_eq!(r.get(R::C), 0);
        assert_eq!(r.without(R::B).raw(), 1);
    }

    #[test]
    fn full_width_field() {
        let f: Field<u32> = Field::new(0, 32);
        assert_eq!(f.max(), u32::MAX);
        assert_eq!(0xdead_beef_u32.get(f), 0xdead_beef);
        let f: Field<u8> = Field::new(0, 8);
        assert_eq!(f.mask(), 0xff);
    }

    proptest! {
        #[test]
        fn with_then_get_is_identity(v: u32, raw: u32, shift in 0u32..32, width in 1u32..=32) {
            prop_assume!(shift + width <= 32);
            let f: Field<u32> = Field::new(shift, width);
            let out = raw.with(f, v);
            prop_assert_eq!(out.get(f), v & f.max());
            // Bits outside the field are untouched.
            prop_assert_eq!(out & !f.mask(), raw & !f.mask());
        }

        #[test]
        fn without_clears_exactly_the_field(raw: u64, shift in 0u32..64, width in 1u32..=64) {
            prop_assume!(shift + width <= 64);
            let f: Field<u64> = Field::new(shift, width);
            let out = raw.without(f);
            prop_assert_eq!(out & f.mask(), 0);
            prop_assert_eq!(out | (raw & f.mask()), raw);
        }
    }
}
