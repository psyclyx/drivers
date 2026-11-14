//! The [`flags!`](macro@crate::flags) macro: a bit set with named members.
//!
//! Every driver carries a set of quirk flags keyed on the device id, and
//! Linux defines each as a bit in an integer (`enum nvme_quirks`,
//! `xhci->quirks`). The macro generates a `#[repr(transparent)]` newtype
//! whose bit numbers match the Linux ones, with the set operations and a
//! `Debug` that prints member names instead of a number, so a logged value
//! can be read against either tree.

/// Define a bit-set newtype with named members.
///
/// ```
/// use pure_hw::flags;
///
/// flags! {
///     /// Controller quirks, bit-compatible with Linux `enum nvme_quirks`.
///     pub struct Quirks(u32) {
///         /// Prefers I/O aligned to a stripe size.
///         STRIPE_SIZE = 0, "NVME_QUIRK_STRIPE_SIZE";
///         /// Identify CNS values other than 0 and 1 are mishandled.
///         IDENTIFY_CNS = 1, "NVME_QUIRK_IDENTIFY_CNS";
///     }
/// }
///
/// let q = Quirks::STRIPE_SIZE | Quirks::IDENTIFY_CNS;
/// assert!(q.contains(Quirks::IDENTIFY_CNS));
/// assert_eq!(q.without(Quirks::STRIPE_SIZE), Quirks::IDENTIFY_CNS);
/// assert_eq!(Quirks::ALL[1], (Quirks::IDENTIFY_CNS, "IDENTIFY_CNS", "NVME_QUIRK_IDENTIFY_CNS"));
/// assert_eq!(format!("{q:?}"), "{STRIPE_SIZE, IDENTIFY_CNS}");
/// ```
///
/// Each member is `NAME = bit, "linux name";`. The generated type has:
///
/// * one `pub const NAME: Self` per member, equal to `1 << bit`;
/// * `NONE`, and `ALL: &[(Self, &str, &str)]` listing every member with its
///   Rust and Linux names in declaration order;
/// * `const fn` set operations `contains`, `intersects`, `with`, `without`,
///   `is_empty`, plus `BitOr`/`BitOrAssign`;
/// * `Debug` printing the Rust names of the members present.
#[macro_export]
macro_rules! flags {
    (
        $(#[$meta:meta])*
        $vis:vis struct $Name:ident($T:ty) {
            $(
                $(#[$fmeta:meta])*
                $FLAG:ident = $bit:expr, $linux:literal;
            )*
        }
    ) => {
        $(#[$meta])*
        #[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
        #[repr(transparent)]
        $vis struct $Name(pub $T);

        #[allow(dead_code)]
        impl $Name {
            $(
                $(#[$fmeta])*
                $vis const $FLAG: Self = Self(1 << $bit);
            )*

            /// The empty set.
            $vis const NONE: Self = Self(0);

            /// Every member with its Rust name and its Linux name, in
            /// declaration order.
            $vis const ALL: &'static [(Self, &'static str, &'static str)] = &[
                $( (Self::$FLAG, stringify!($FLAG), $linux), )*
            ];

            /// Is every bit of `other` set?
            #[inline(always)]
            #[must_use]
            $vis const fn contains(self, other: Self) -> bool {
                self.0 & other.0 == other.0
            }
            /// Is any bit of `other` set?
            #[inline(always)]
            #[must_use]
            $vis const fn intersects(self, other: Self) -> bool {
                self.0 & other.0 != 0
            }
            /// Union.
            #[inline(always)]
            #[must_use]
            $vis const fn with(self, other: Self) -> Self {
                Self(self.0 | other.0)
            }
            /// Difference.
            #[inline(always)]
            #[must_use]
            $vis const fn without(self, other: Self) -> Self {
                Self(self.0 & !other.0)
            }
            /// Is the set empty?
            #[inline(always)]
            #[must_use]
            $vis const fn is_empty(self) -> bool {
                self.0 == 0
            }
        }

        impl ::core::ops::BitOr for $Name {
            type Output = Self;
            #[inline(always)]
            fn bitor(self, rhs: Self) -> Self {
                self.with(rhs)
            }
        }
        impl ::core::ops::BitOrAssign for $Name {
            #[inline(always)]
            fn bitor_assign(&mut self, rhs: Self) {
                self.0 |= rhs.0;
            }
        }

        impl ::core::fmt::Debug for $Name {
            fn fmt(&self, f: &mut ::core::fmt::Formatter<'_>) -> ::core::fmt::Result {
                let mut set = f.debug_set();
                for (flag, name, _) in Self::ALL {
                    if self.contains(*flag) {
                        set.entry(&format_args!("{name}"));
                    }
                }
                set.finish()
            }
        }
    };
}

#[cfg(test)]
mod tests {
    flags! {
        struct F(u64) {
            A = 0, "LINUX_A";
            B = 1, "LINUX_B";
            HIGH = 63, "LINUX_HIGH";
        }
    }

    #[test]
    fn set_operations() {
        let mut f = F::A | F::HIGH;
        assert!(f.contains(F::A) && f.contains(F::HIGH) && !f.contains(F::B));
        assert!(f.contains(F::A | F::HIGH));
        assert!(!f.contains(F::A | F::B));
        assert!(f.intersects(F::A | F::B));
        assert!(!f.intersects(F::B));
        assert_eq!(f.without(F::A), F::HIGH);
        f |= F::B;
        assert_eq!(f.0, 0b11 | (1 << 63));
        assert!(F::NONE.is_empty() && !f.is_empty());
        assert!(F::NONE.contains(F::NONE));
        assert_eq!(F::ALL.len(), 3);
        assert_eq!(F::ALL[2], (F::HIGH, "HIGH", "LINUX_HIGH"));
    }

    #[test]
    fn debug_lists_names() {
        assert_eq!(std::format!("{:?}", F::A | F::HIGH), "{A, HIGH}");
        assert_eq!(std::format!("{:?}", F::NONE), "{}");
    }
}
