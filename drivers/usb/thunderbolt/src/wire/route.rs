//! Route strings: how a control packet names a router.
//!
//! A route is one byte per level of the tree (Linux `TB_ROUTE_SHIFT`):
//! byte `d` is the downstream adapter number, on the router at depth `d`,
//! that leads one level further down. The host router is route 0 at depth
//! 0; a router's depth is the number of non-zero bytes it needs
//! (`tb_route_length()`). The control packet header carries 54 bits
//! (`route_hi:22`, `route_lo`), so at most six levels fit
//! (`TB_SWITCH_MAX_DEPTH`); USB4 allows five (`USB4_SWITCH_MAX_DEPTH`).

/// Bits per level (`TB_ROUTE_SHIFT`).
pub const SHIFT: u32 = 8;
/// Deepest router a Thunderbolt 1-3 domain may have (`TB_SWITCH_MAX_DEPTH`).
pub const TB_MAX_DEPTH: u8 = 6;
/// Deepest router a USB4 domain may have (`USB4_SWITCH_MAX_DEPTH`).
pub const USB4_MAX_DEPTH: u8 = 5;
/// Bits of route the control packet header carries (`route_hi:22` plus
/// `route_lo`).
pub const HEADER_BITS: u32 = 54;

/// A route string. Always fits the packet header (54 bits).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub struct Route(u64);

impl Route {
    /// The host router.
    pub const ROOT: Self = Self(0);

    /// `raw` as a route, or `None` if it does not fit the 54 bits a
    /// control packet carries (Linux `tb_cfg_make_header()` warns).
    #[inline]
    #[must_use]
    pub const fn new(raw: u64) -> Option<Self> {
        if raw >> HEADER_BITS == 0 {
            Some(Self(raw))
        } else {
            None
        }
    }

    /// The raw value.
    #[inline]
    #[must_use]
    pub const fn raw(self) -> u64 {
        self.0
    }

    /// The upper half as the header's `route_hi` (22 bits).
    #[inline]
    #[must_use]
    pub const fn hi(self) -> u32 {
        (self.0 >> 32) as u32
    }

    /// The lower half (`route_lo`).
    #[inline]
    #[must_use]
    pub const fn lo(self) -> u32 {
        self.0 as u32
    }

    /// Reassemble from the header halves; bits of `hi` above 22 are not
    /// route (`tb_cfg_get_route()` reads the 22-bit field).
    #[inline]
    #[must_use]
    pub const fn from_halves(hi: u32, lo: u32) -> Self {
        Self(((hi & 0x3f_ffff) as u64) << 32 | lo as u64)
    }

    /// The depth of the router this route reaches: the number of bytes up
    /// to the highest non-zero one (`tb_route_length()`).
    #[inline]
    #[must_use]
    pub const fn depth(self) -> u8 {
        let bits = 64 - self.0.leading_zeros();
        bits.div_ceil(SHIFT) as u8
    }

    /// Is this the host router?
    #[inline]
    #[must_use]
    pub const fn is_root(self) -> bool {
        self.0 == 0
    }

    /// The adapter, on the router at depth `depth` of this route, that the
    /// route leaves through (`tb_port_at()`): byte `depth`. Zero past the
    /// end of the route.
    #[inline]
    #[must_use]
    pub const fn port_at(self, depth: u8) -> u8 {
        if depth as u32 >= 8 {
            0
        } else {
            (self.0 >> (depth as u32 * SHIFT)) as u8
        }
    }

    /// The route of the router behind adapter `port` of the router this
    /// route reaches (`tb_downstream_route()`). `None` if `port` is zero
    /// (adapter 0 is the router itself), wider than six bits, or the
    /// result would not fit the header.
    #[inline]
    #[must_use]
    pub const fn downstream(self, port: u8) -> Option<Self> {
        if port == 0 || port >= 64 {
            return None;
        }
        let depth = self.depth() as u32;
        if (depth + 1) * SHIFT > HEADER_BITS {
            return None;
        }
        Self::new(self.0 | (port as u64) << (depth * SHIFT))
    }

    /// The route of the router one level up, or `None` for the host
    /// router.
    #[inline]
    #[must_use]
    pub const fn parent(self) -> Option<Self> {
        let depth = self.depth();
        if depth == 0 {
            return None;
        }
        Some(Self(self.0 & mask((depth - 1) as u32 * SHIFT)))
    }

    /// The adapter on the parent router that leads to this router (the
    /// last byte of the route), or `None` for the host router.
    #[inline]
    #[must_use]
    pub const fn last_port(self) -> Option<u8> {
        let depth = self.depth();
        if depth == 0 {
            None
        } else {
            Some(self.port_at(depth - 1))
        }
    }

    /// Does the router at this route (of depth `self.depth()`) lie on the
    /// way to `other`, or is it `other`? Linux `tb_switch_is_reachable()`:
    /// the first `depth` bytes agree.
    #[inline]
    #[must_use]
    pub const fn reaches(self, other: Self) -> bool {
        let m = mask(self.depth() as u32 * SHIFT);
        self.0 & m == other.0 & m
    }
}

/// The low `bits` bits set.
const fn mask(bits: u32) -> u64 {
    if bits >= 64 { !0 } else { (1u64 << bits) - 1 }
}

impl core::fmt::Display for Route {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:x}", self.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_examples() {
        let r = Route::ROOT.downstream(3).unwrap();
        assert_eq!((r.raw(), r.depth()), (3, 1));
        let r2 = r.downstream(1).unwrap();
        assert_eq!((r2.raw(), r2.depth()), (0x103, 2));
        assert_eq!(r2.port_at(0), 3);
        assert_eq!(r2.port_at(1), 1);
        assert_eq!(r2.parent(), Some(r));
        assert_eq!(r2.last_port(), Some(1));
        assert!(r.reaches(r2) && Route::ROOT.reaches(r2) && !r2.reaches(r));
        assert_eq!(Route::ROOT.downstream(0), None);
        assert_eq!(Route::ROOT.downstream(64), None);
        assert_eq!(Route::new(1 << 54), None);
        assert_eq!(Route::from_halves(0xffc0_0001, 2).raw(), 0x1_0000_0002);
        // Six levels fit; a seventh does not.
        let mut r = Route::ROOT;
        for _ in 0..6 {
            r = r.downstream(1).unwrap();
        }
        assert_eq!(r.depth(), 6);
        assert_eq!(r.downstream(1), None);
    }

    proptest! {
        #[test]
        fn downstream_then_parent_is_identity(ports in proptest::collection::vec(1u8..64, 0..7)) {
            let mut r = Route::ROOT;
            for (d, p) in ports.iter().enumerate() {
                let next = r.downstream(*p).unwrap();
                prop_assert_eq!(next.depth() as usize, d + 1);
                prop_assert_eq!(next.port_at(d as u8), *p);
                prop_assert_eq!(next.parent(), Some(r));
                prop_assert_eq!(next.last_port(), Some(*p));
                prop_assert!(r.reaches(next));
                prop_assert_eq!(Route::from_halves(next.hi(), next.lo()), next);
                r = next;
            }
        }
    }
}
