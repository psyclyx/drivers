//! WCN3990 beacon, packet and wake event filters.
//! linux: wmi_unified_pmo_tlv.c, fw-api/fw/wmi_unified.h and wmi_tlv_defs.h.
use super::{Command, PARAM, Result, cmd, single, tag};
use crate::wmi::init::WAKE_FILTERS;
use eth::MacAddr;
use qca_fw::wmi::tag::{ARRAY_FIXED_STRUCT, ARRAY_UINT32};

/// Maximum multicast list per request, PMO_MAX_NUM_MULTICAST_ADDRESS.
pub const MULTICAST_LIMIT: usize = 240;

/// Bulk multicast table operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Change {
    /// Remove all filters. Supply no addresses.
    Clear = 1,
    /// Replace all filters with this list.
    Set = 2,
    /// Remove listed addresses.
    Delete = 3,
    /// Add listed addresses.
    Add = 4,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
/// Multicast filtering, including the original single-address form.
pub enum Multicast<'a> {
    /// One multicast or broadcast address. True inserts it.
    Address(MacAddr, bool),
    /// Apply a bulk operation.
    List(Change, &'a [MacAddr]),
    /// Inspect multicast IP inside unicast Wi-Fi frames.
    Enhanced(bool),
}

impl Multicast<'_> {
    pub(super) fn encode(self, out: &mut [u8], id: u32) -> Result<usize> {
        match self {
            Self::Address(mac, enable) if mac.is_multicast() => {
                let [lo, hi] = super::super::address(mac);
                single(
                    out,
                    cmd::SET_MCASTBCAST_FILTER,
                    tag::SET_MCASTBCAST_FILTER_CMD,
                    &[id, 0, if enable { 1 } else { 2 }, lo, hi],
                )
            }
            Self::List(change, list)
                if list.len() <= MULTICAST_LIMIT
                    && list.is_empty() == (change == Change::Clear) =>
            {
                let mut w = Command::new(out, cmd::SET_MULTIPLE_MCAST_FILTER)?;
                w.words(
                    tag::SET_MULTIPLE_MCAST_FILTER_CMD,
                    &[id, change as u32, list.len() as u32],
                )?;
                let b = w.reserve(ARRAY_FIXED_STRUCT, 8 * list.len())?;
                for (dst, m) in b.as_chunks_mut::<8>().0.iter_mut().zip(list) {
                    if !m.is_multicast() {
                        return Err(PARAM);
                    }
                    dst[..6].copy_from_slice(&m.0);
                }
                Ok(w.finish())
            }
            Self::Enhanced(enable) => single(
                out,
                cmd::CONFIG_ENHANCED_MCAST_FILTER,
                tag::CONFIG_ENHANCED_MCAST_FILTER,
                &[id, u32::from(enable)],
            ),
            _ => Err(PARAM),
        }
    }
}

hw::flags! {
    /// Hardware filters during host sleep. Empty disables both.
    pub struct Hardware(u32){
        /// Suppress broadcast other than ARP.
        BROADCAST=0,"DROP_NON_ARP_BC";
        /// Suppress multicast other than ICMPv6.
        MULTICAST=1,"DROP_NON_ICMPV6_MC";
    }
}

impl Hardware {
    pub(super) fn encode(self, out: &mut [u8], id: u32) -> Result<usize> {
        if self.0 & !3 != 0 {
            return Err(PARAM);
        }
        let enable = !self.is_empty();
        single(
            out,
            cmd::HW_DATA_FILTER,
            tag::HW_DATA_FILTER_CMD,
            &[
                id,
                u32::from(enable),
                if enable { self.0 } else { u32::MAX },
            ],
        )
    }
}

/// Information element masks for beacon changes. All 256 ordinary
/// element IDs and 256 extension IDs fit in the two WMI arrays.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Beacon {
    /// Ordinary IE numbers.
    pub elements: [u32; 8],
    /// Extended IE numbers.
    pub extensions: [u32; 8],
}
impl Beacon {
    /// No elements selected.
    pub const EMPTY: Self = Self {
        elements: [0; 8],
        extensions: [0; 8],
    };
    /// Add or remove one IE.
    pub fn select(&mut self, extension: bool, id: u8, enable: bool) {
        let table = if extension {
            &mut self.extensions
        } else {
            &mut self.elements
        };
        let v = &mut table[usize::from(id / 32)];
        let bit = 1 << (id % 32);
        if enable {
            *v |= bit;
        } else {
            *v &= !bit;
        }
    }
    pub(super) fn encode(self, out: &mut [u8], id: u32) -> Result<usize> {
        let mut w = Command::new(out, cmd::ADD_BCN_FILTER)?;
        w.words(tag::ADD_BCN_FILTER_CMD, &[id])?;
        w.words(ARRAY_UINT32, &self.elements)?;
        w.words(ARRAY_UINT32, &self.extensions)?;
        Ok(w.finish())
    }
}

/// Action wake bitmap operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Action {
    /// Restore firmware defaults.
    Reset = 0,
    /// Set the entire map.
    Set = 1,
    /// Add bits.
    Add = 2,
    /// Clear bits.
    Delete = 3,
}

/// Management action-frame wake table. Keep this in host storage.
#[derive(Clone, Copy)]
pub struct Actions {
    /// Category bitmap.
    pub categories: [u32; 8],
    /// Suppressed subcategory bits for each category.
    pub suppressed: [u32; 256],
}
impl Actions {
    /// Clear table.
    pub const EMPTY: Self = Self {
        categories: [0; 8],
        suppressed: [0; 256],
    };
    pub(super) fn encode(&self, out: &mut [u8], id: u32, action: Action) -> Result<usize> {
        let mut w = Command::new(out, cmd::WOW_SET_ACTION_WAKE_UP)?;
        let mut h = [0; 10];
        h[..2].copy_from_slice(&[id, action as u32]);
        h[2..].copy_from_slice(&self.categories);
        w.words(tag::WOW_SET_ACTION_WAKE_UP_CMD, &h)?;
        w.words(ARRAY_UINT32, &self.suppressed)?;
        Ok(w.finish())
    }
}

/// Add an IPv6 router advertisement filter with a firmware rate
/// limit, or remove it. The same pattern slots back bitmap filters.
pub(super) fn router(out: &mut [u8], id: u32, slot: u8, interval: Option<u16>) -> Result<usize> {
    let slot = u32::from(slot);
    if slot >= WAKE_FILTERS {
        return Err(PARAM);
    }
    let words = [id, slot, 6];
    let Some(interval) = interval else {
        return single(
            out,
            cmd::WOW_DEL_WAKE_PATTERN,
            tag::WOW_DEL_PATTERN_CMD,
            &words,
        );
    };
    let mut w = Command::new(out, cmd::WOW_ADD_WAKE_PATTERN)?;
    w.words(tag::WOW_ADD_PATTERN_CMD, &words)?;
    for _ in 0..4 {
        w.array(0)?;
    }
    w.words(ARRAY_UINT32, &[])?;
    w.words(ARRAY_UINT32, &[u32::from(interval)])?;
    Ok(w.finish())
}
