//! MAC/VLAN filters and promiscuous modes (Linux `i40e_adminq_cmd.h`:
//! `struct i40e_aqc_macvlan`, `i40e_aqc_add_macvlan_element_data`,
//! `i40e_aqc_remove_macvlan_element_data`,
//! `i40e_aqc_add_remove_macvlan_completion`,
//! `i40e_aqc_set_vsi_promiscuous_modes`; `i40e_common.c`:
//! `i40e_prepare_add_macvlan()`, `i40e_aq_add_macvlan()`,
//! `i40e_aq_remove_macvlan()`, `i40e_aq_set_vsi_*_promiscuous()`,
//! `i40e_aq_set_vsi_broadcast()`, `i40e_aq_set_vsi_bc_promisc_on_vlan()`,
//! `i40e_aq_set_default_vsi()`, `i40e_aq_clear_default_vsi()`).
//!
//! ```text
//! add_macvlan (0x0250) / remove_macvlan (0x0251), indirect:
//!   params  0 num_addresses u16   2 seid[0] u16 (| SEID_VALID)   4,6 seid[1..3] = 0
//!   add element (16 bytes)    0 mac[6]  6 vlan_tag u16  8 flags u16  10 queue_number u16
//!                             12 match_method u8 (response)  13 reserved[3]
//!   remove element (16 bytes) 0 mac[6]  6 vlan_tag u16  8 flags u8  9 reserved[3]
//!                             12 error_code u8 (response)  13 reserved[3]
//!   completion params  0 perfect_mac_used 2 perfect_mac_free 4 unicast_hash_free
//!                      6 multicast_hash_free
//! set_vsi_promiscuous_modes (0x0254), direct:
//!   params  0 promiscuous_flags u16  2 valid_flags u16  4 seid u16  6 vlan_tag u16
//! ```

use eth::MacAddr;

use super::aq::opc;
use libie::Desc;

/// Bytes in an add or remove element (both structures are 16 bytes).
pub const ELEM_SIZE: usize = 16;
/// `I40E_AQC_MACVLAN_CMD_SEID_VALID`.
pub const MACVLAN_CMD_SEID_VALID: u16 = 0x8000;
/// `I40E_AQC_MACVLAN_ADD_PERFECT_MATCH`.
pub const MACVLAN_ADD_PERFECT_MATCH: u16 = 0x0001;
/// `I40E_AQC_MACVLAN_ADD_IGNORE_VLAN`.
pub const MACVLAN_ADD_IGNORE_VLAN: u16 = 0x0004;
/// `I40E_AQC_MACVLAN_ADD_USE_SHARED_MAC`: set for multicast addresses
/// (`i40e_prepare_add_macvlan()`).
pub const MACVLAN_ADD_USE_SHARED_MAC: u16 = 0x0010;
/// `I40E_AQC_MM_ERR_NO_RES`: the response's `match_method` when firmware
/// had no room for the filter. The driver pre-sets it (Linux: "set invalid
/// match method for later detection").
pub const MM_ERR_NO_RES: u8 = 0xFF;
/// `I40E_AQC_MACVLAN_DEL_PERFECT_MATCH`.
pub const MACVLAN_DEL_PERFECT_MATCH: u8 = 0x01;
/// `I40E_AQC_MACVLAN_DEL_IGNORE_VLAN`.
pub const MACVLAN_DEL_IGNORE_VLAN: u8 = 0x08;

/// One MAC/VLAN filter (`struct i40e_mac_filter`'s `macaddr` and `vlan`):
/// `vlan: None` is Linux's `I40E_VLAN_ANY` (the filter ignores the tag);
/// `Some(0)` matches untagged frames only.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MacVlan {
    /// The destination address.
    pub addr: MacAddr,
    /// The VLAN, or any.
    pub vlan: Option<u16>,
}

impl MacVlan {
    /// A filter for `addr` on any VLAN.
    #[inline]
    #[must_use]
    pub const fn any_vlan(addr: MacAddr) -> Self {
        Self { addr, vlan: None }
    }
    /// The broadcast filter (`i40e_config_netdev()` adds it on any VLAN);
    /// firmware takes it as a promiscuous-mode bit, not a table entry.
    pub const BROADCAST: Self = Self::any_vlan(MacAddr::BROADCAST);

    /// The 12-bit VLAN id carried in `vlan_tag` (0 for any).
    #[inline]
    #[must_use]
    pub const fn vlan_tag(&self) -> u16 {
        match self.vlan {
            Some(v) => v & 0x0FFF,
            None => 0,
        }
    }
}

/// `struct i40e_aqc_add_macvlan_element_data`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AddElem {
    /// `mac_addr`.
    pub mac_addr: [u8; 6],
    /// `vlan_tag`.
    pub vlan_tag: u16,
    /// `flags` (`MACVLAN_ADD_*`).
    pub flags: u16,
    /// `queue_number`.
    pub queue_number: u16,
    /// `match_method` (written by firmware; [`MM_ERR_NO_RES`] on failure).
    pub match_method: u8,
}

impl AddElem {
    /// The element `i40e_sync_vsi_filters()` builds for `f` (with
    /// `i40e_prepare_add_macvlan()`'s shared-MAC flag for multicast):
    /// perfect match, the tag or `IGNORE_VLAN`, queue 0, `match_method`
    /// pre-set to [`MM_ERR_NO_RES`].
    #[inline]
    #[must_use]
    pub const fn for_filter(f: MacVlan) -> Self {
        let mut flags = MACVLAN_ADD_PERFECT_MATCH;
        if f.vlan.is_none() {
            flags |= MACVLAN_ADD_IGNORE_VLAN;
        }
        if f.addr.is_multicast() {
            flags |= MACVLAN_ADD_USE_SHARED_MAC;
        }
        Self {
            mac_addr: f.addr.0,
            vlan_tag: f.vlan_tag(),
            flags,
            queue_number: 0,
            match_method: MM_ERR_NO_RES,
        }
    }

    /// The filter this element asks for.
    #[inline]
    #[must_use]
    pub const fn filter(&self) -> MacVlan {
        MacVlan {
            addr: MacAddr(self.mac_addr),
            vlan: if self.flags & MACVLAN_ADD_IGNORE_VLAN != 0 {
                None
            } else {
                Some(self.vlan_tag & 0x0FFF)
            },
        }
    }

    /// Did firmware take it (`i40e_update_filter_state()`)?
    #[inline]
    #[must_use]
    pub const fn added(&self) -> bool {
        self.match_method != MM_ERR_NO_RES
    }

    /// Encode to the indirect buffer.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; ELEM_SIZE] {
        let mut b = [0u8; ELEM_SIZE];
        b[0..6].copy_from_slice(&self.mac_addr);
        b[6..8].copy_from_slice(&self.vlan_tag.to_le_bytes());
        b[8..10].copy_from_slice(&self.flags.to_le_bytes());
        b[10..12].copy_from_slice(&self.queue_number.to_le_bytes());
        b[12] = self.match_method;
        b
    }

    /// Decode from the indirect buffer.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; ELEM_SIZE]) -> Self {
        let mut mac_addr = [0u8; 6];
        mac_addr.copy_from_slice(&b[0..6]);
        Self {
            mac_addr,
            vlan_tag: u16::from_le_bytes([b[6], b[7]]),
            flags: u16::from_le_bytes([b[8], b[9]]),
            queue_number: u16::from_le_bytes([b[10], b[11]]),
            match_method: b[12],
        }
    }
}

/// `struct i40e_aqc_remove_macvlan_element_data`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RemoveElem {
    /// `mac_addr`.
    pub mac_addr: [u8; 6],
    /// `vlan_tag`.
    pub vlan_tag: u16,
    /// `flags` (`MACVLAN_DEL_*`).
    pub flags: u8,
    /// `error_code` (written by firmware; non-zero when the entry was not
    /// removed).
    pub error_code: u8,
}

impl RemoveElem {
    /// The element `i40e_sync_vsi_filters()` builds for `f`: perfect
    /// match, the tag or `IGNORE_VLAN`.
    #[inline]
    #[must_use]
    pub const fn for_filter(f: MacVlan) -> Self {
        let mut flags = MACVLAN_DEL_PERFECT_MATCH;
        if f.vlan.is_none() {
            flags |= MACVLAN_DEL_IGNORE_VLAN;
        }
        Self {
            mac_addr: f.addr.0,
            vlan_tag: f.vlan_tag(),
            flags,
            error_code: 0,
        }
    }

    /// The filter this element names.
    #[inline]
    #[must_use]
    pub const fn filter(&self) -> MacVlan {
        MacVlan {
            addr: MacAddr(self.mac_addr),
            vlan: if self.flags & MACVLAN_DEL_IGNORE_VLAN != 0 {
                None
            } else {
                Some(self.vlan_tag & 0x0FFF)
            },
        }
    }

    /// Encode to the indirect buffer.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; ELEM_SIZE] {
        let mut b = [0u8; ELEM_SIZE];
        b[0..6].copy_from_slice(&self.mac_addr);
        b[6..8].copy_from_slice(&self.vlan_tag.to_le_bytes());
        b[8] = self.flags;
        b[12] = self.error_code;
        b
    }

    /// Decode from the indirect buffer.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; ELEM_SIZE]) -> Self {
        let mut mac_addr = [0u8; 6];
        mac_addr.copy_from_slice(&b[0..6]);
        Self {
            mac_addr,
            vlan_tag: u16::from_le_bytes([b[6], b[7]]),
            flags: b[8],
            error_code: b[12],
        }
    }
}

/// The `add_macvlan`/`remove_macvlan` descriptor for `count` elements on
/// VSI `seid` (`i40e_prepare_add_macvlan()`, `i40e_aq_remove_macvlan()`):
/// `BUF | RD`, `LB` past 512 bytes.
#[inline]
#[must_use]
pub const fn macvlan(opcode: u16, seid: u16, count: u16) -> Desc {
    Desc::indirect(opcode, count * ELEM_SIZE as u16, true)
        .with_p16(0, count)
        .with_p16(2, MACVLAN_CMD_SEID_VALID | seid)
}

/// `i40e_aq_add_macvlan()`'s descriptor.
#[inline]
#[must_use]
pub const fn add_macvlan(seid: u16, count: u16) -> Desc {
    macvlan(opc::ADD_MACVLAN, seid, count)
}

/// `i40e_aq_remove_macvlan()`'s descriptor.
#[inline]
#[must_use]
pub const fn remove_macvlan(seid: u16, count: u16) -> Desc {
    macvlan(opc::REMOVE_MACVLAN, seid, count)
}

/// A `macvlan` descriptor's `(num_addresses, seid)`; the seid is `None`
/// without `SEID_VALID`.
#[inline]
#[must_use]
pub const fn macvlan_target(d: &Desc) -> (u16, Option<u16>) {
    let s = d.p16(2);
    (
        d.p16(0),
        if s & MACVLAN_CMD_SEID_VALID != 0 {
            Some(s & !MACVLAN_CMD_SEID_VALID)
        } else {
            None
        },
    )
}

/// `struct i40e_aqc_add_remove_macvlan_completion` (firmware's filter
/// space after the command).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MacvlanCompletion {
    /// `perfect_mac_used`.
    pub perfect_mac_used: u16,
    /// `perfect_mac_free`.
    pub perfect_mac_free: u16,
    /// `unicast_hash_free`.
    pub unicast_hash_free: u16,
    /// `multicast_hash_free`.
    pub multicast_hash_free: u16,
}

impl MacvlanCompletion {
    /// Decode the written-back descriptor.
    #[inline]
    #[must_use]
    pub const fn decode(d: &Desc) -> Self {
        Self {
            perfect_mac_used: d.p16(0),
            perfect_mac_free: d.p16(2),
            unicast_hash_free: d.p16(4),
            multicast_hash_free: d.p16(6),
        }
    }
    /// Encode into `d` (the model's write-back).
    #[inline]
    #[must_use]
    pub const fn encode(&self, d: Desc) -> Desc {
        d.with_p16(0, self.perfect_mac_used)
            .with_p16(2, self.perfect_mac_free)
            .with_p16(4, self.unicast_hash_free)
            .with_p16(6, self.multicast_hash_free)
    }
}

/// `I40E_AQC_SET_VSI_PROMISC_*` and `I40E_AQC_SET_VSI_DEFAULT`, for both
/// `promiscuous_flags` and `valid_flags`.
pub mod promisc {
    /// `I40E_AQC_SET_VSI_PROMISC_UNICAST`.
    pub const UNICAST: u16 = 0x01;
    /// `I40E_AQC_SET_VSI_PROMISC_MULTICAST`.
    pub const MULTICAST: u16 = 0x02;
    /// `I40E_AQC_SET_VSI_PROMISC_BROADCAST`.
    pub const BROADCAST: u16 = 0x04;
    /// `I40E_AQC_SET_VSI_DEFAULT`: the VSI is the port's default (it gets
    /// every frame no other VSI's filter takes).
    pub const DEFAULT: u16 = 0x08;
    /// `I40E_AQC_SET_VSI_PROMISC_VLAN`.
    pub const VLAN: u16 = 0x10;
    /// `I40E_AQC_SET_VSI_PROMISC_RX_ONLY` (API 1.5+): do not mirror the
    /// VSI's own transmits back to it.
    pub const RX_ONLY: u16 = 0x8000;
}

/// `I40E_AQC_SET_VSI_VLAN_VALID`.
pub const SET_VSI_VLAN_VALID: u16 = 0x8000;

/// `struct i40e_aqc_set_vsi_promiscuous_modes`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PromiscModes {
    /// `promiscuous_flags`: the new value of each bit in `valid`.
    pub flags: u16,
    /// `valid_flags`: the bits the command changes.
    pub valid: u16,
    /// `seid`.
    pub seid: u16,
    /// `vlan_tag` with `SET_VSI_VLAN_VALID`: the change applies to this
    /// VLAN only.
    pub vlan: Option<u16>,
}

impl PromiscModes {
    /// The descriptor.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> Desc {
        let tag = match self.vlan {
            Some(v) => (v & 0x0FFF) | SET_VSI_VLAN_VALID,
            None => 0,
        };
        Desc::direct(opc::SET_VSI_PROMISCUOUS_MODES)
            .with_p16(0, self.flags)
            .with_p16(2, self.valid)
            .with_p16(4, self.seid)
            .with_p16(6, tag)
    }

    /// Decode a descriptor.
    #[inline]
    #[must_use]
    pub const fn decode(d: &Desc) -> Self {
        let tag = d.p16(6);
        Self {
            flags: d.p16(0),
            valid: d.p16(2),
            seid: d.p16(4),
            vlan: if tag & SET_VSI_VLAN_VALID != 0 {
                Some(tag & 0x0FFF)
            } else {
                None
            },
        }
    }

    /// The mode word after this command: the `valid` bits replaced by
    /// `flags`, the rest kept (what firmware does with the command).
    #[inline]
    #[must_use]
    pub const fn apply(&self, current: u16) -> u16 {
        (current & !self.valid) | (self.flags & self.valid)
    }
}

/// `i40e_aq_set_vsi_unicast_promiscuous()`: `rx_only` (and the `RX_ONLY`
/// valid bit) only on API 1.5+ (`api_1_5`).
#[inline]
#[must_use]
pub const fn set_vsi_unicast_promiscuous(
    seid: u16,
    set: bool,
    rx_only: bool,
    api_1_5: bool,
) -> Desc {
    let mut flags = 0;
    if set {
        flags |= promisc::UNICAST;
        if rx_only && api_1_5 {
            flags |= promisc::RX_ONLY;
        }
    }
    let mut valid = promisc::UNICAST;
    if api_1_5 {
        valid |= promisc::RX_ONLY;
    }
    PromiscModes {
        flags,
        valid,
        seid,
        vlan: None,
    }
    .encode()
}

/// `i40e_aq_set_vsi_multicast_promiscuous()`.
#[inline]
#[must_use]
pub const fn set_vsi_multicast_promiscuous(seid: u16, set: bool) -> Desc {
    PromiscModes {
        flags: if set { promisc::MULTICAST } else { 0 },
        valid: promisc::MULTICAST,
        seid,
        vlan: None,
    }
    .encode()
}

/// `i40e_aq_set_vsi_broadcast()`.
#[inline]
#[must_use]
pub const fn set_vsi_broadcast(seid: u16, set: bool) -> Desc {
    PromiscModes {
        flags: if set { promisc::BROADCAST } else { 0 },
        valid: promisc::BROADCAST,
        seid,
        vlan: None,
    }
    .encode()
}

/// `i40e_aq_set_vsi_bc_promisc_on_vlan()`.
#[inline]
#[must_use]
pub const fn set_vsi_bc_promisc_on_vlan(seid: u16, set: bool, vid: u16) -> Desc {
    PromiscModes {
        flags: if set { promisc::BROADCAST } else { 0 },
        valid: promisc::BROADCAST,
        seid,
        vlan: Some(vid),
    }
    .encode()
}

/// `i40e_aq_set_default_vsi()` (`set`) / `i40e_aq_clear_default_vsi()`.
#[inline]
#[must_use]
pub const fn set_default_vsi(seid: u16, set: bool) -> Desc {
    PromiscModes {
        flags: if set { promisc::DEFAULT } else { 0 },
        valid: promisc::DEFAULT,
        seid,
        vlan: None,
    }
    .encode()
}

/// Elements of one `add_macvlan`/`remove_macvlan` batch for an indirect
/// buffer of `buf_len` bytes (`i40e_sync_vsi_filters()`:
/// `asq_buf_size / sizeof(element)`).
#[inline]
#[must_use]
pub const fn batch_len(buf_len: u16) -> u16 {
    buf_len / ELEM_SIZE as u16
}

#[cfg(test)]
mod tests {
    use super::*;
    use libie::AqFlags;
    use proptest::prelude::*;

    #[test]
    fn layouts_match_linux() {
        let a = AddElem::for_filter(MacVlan {
            addr: MacAddr([1, 0, 0x5e, 0, 0, 1]),
            vlan: Some(100),
        });
        let b = a.encode();
        assert_eq!(&b[0..6], &[1, 0, 0x5e, 0, 0, 1]);
        assert_eq!(&b[6..8], &100u16.to_le_bytes());
        assert_eq!(
            u16::from_le_bytes([b[8], b[9]]),
            MACVLAN_ADD_PERFECT_MATCH | MACVLAN_ADD_USE_SHARED_MAC
        );
        assert_eq!(b[12], MM_ERR_NO_RES);
        let r = RemoveElem::for_filter(MacVlan::any_vlan(MacAddr([2, 0, 0, 0, 0, 1])));
        assert_eq!(
            r.encode()[8],
            MACVLAN_DEL_PERFECT_MATCH | MACVLAN_DEL_IGNORE_VLAN
        );

        let d = add_macvlan(390, 40);
        assert_eq!(d.opcode, 0x0250);
        assert_eq!(d.datalen, 640);
        assert!(d.flags.is_set(AqFlags::BUF) && d.flags.is_set(AqFlags::RD));
        assert!(d.flags.is_set(AqFlags::LB));
        assert_eq!(macvlan_target(&d), (40, Some(390)));
        assert!(!remove_macvlan(390, 1).flags.is_set(AqFlags::LB));
        assert_eq!(batch_len(4096), 256);
    }

    #[test]
    fn promiscuous_builders_match_linux() {
        let d = set_vsi_unicast_promiscuous(390, true, true, true);
        assert_eq!(d.opcode, 0x0254);
        assert_eq!((d.p16(0), d.p16(2), d.p16(4)), (0x8001, 0x8001, 390));
        let d = set_vsi_unicast_promiscuous(390, true, true, false);
        assert_eq!((d.p16(0), d.p16(2)), (0x01, 0x01));
        let d = set_vsi_unicast_promiscuous(390, false, true, true);
        assert_eq!((d.p16(0), d.p16(2)), (0, 0x8001));
        let d = set_vsi_bc_promisc_on_vlan(390, true, 7);
        assert_eq!((d.p16(0), d.p16(2), d.p16(6)), (0x04, 0x04, 0x8007));
        let d = set_default_vsi(390, false);
        assert_eq!((d.p16(0), d.p16(2)), (0, 0x08));
        assert_eq!(
            PromiscModes::decode(&set_vsi_multicast_promiscuous(5, true)).apply(0x04),
            0x06
        );
    }

    fn mac_vlan() -> impl Strategy<Value = MacVlan> {
        (any::<[u8; 6]>(), prop::option::of(0u16..4096)).prop_map(|(a, v)| MacVlan {
            addr: MacAddr(a),
            vlan: v,
        })
    }

    proptest! {
        #[test]
        fn add_elements_name_their_filter(f in mac_vlan()) {
            let e = AddElem::for_filter(f);
            prop_assert_eq!(e.filter(), f);
            prop_assert!(!e.added());
            prop_assert_eq!(AddElem::decode(&e.encode()), e);
            prop_assert_eq!(e.flags & MACVLAN_ADD_USE_SHARED_MAC != 0, f.addr.0[0] & 1 != 0);
        }

        #[test]
        fn remove_elements_name_their_filter(f in mac_vlan(), err in any::<u8>()) {
            let mut e = RemoveElem::for_filter(f);
            prop_assert_eq!(e.filter(), f);
            e.error_code = err;
            prop_assert_eq!(RemoveElem::decode(&e.encode()), e);
        }

        #[test]
        fn add_elements_round_trip(raw in any::<[u8; 16]>()) {
            let e = AddElem::decode(&raw);
            let mut back = raw;
            back[13..16].fill(0);
            prop_assert_eq!(e.encode(), back);
        }

        #[test]
        fn promisc_round_trips_and_applies(
            flags in any::<u16>(), valid in any::<u16>(), seid in 0u16..0x400,
            vlan in prop::option::of(0u16..4096), cur in any::<u16>(),
        ) {
            let p = PromiscModes { flags, valid, seid, vlan };
            prop_assert_eq!(PromiscModes::decode(&p.encode()), p);
            let n = p.apply(cur);
            prop_assert_eq!(n & !valid, cur & !valid);
            prop_assert_eq!(n & valid, flags & valid);
        }

        #[test]
        fn macvlan_descriptors_carry_count_and_seid(seid in 0u16..0x400, count in 1u16..=256) {
            let d = add_macvlan(seid, count);
            prop_assert_eq!(macvlan_target(&d), (count, Some(seid)));
            prop_assert_eq!(usize::from(d.datalen), usize::from(count) * ELEM_SIZE);
        }
    }
}
