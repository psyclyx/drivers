//! Station and AP services retained by WMI during host sleep.
//!
//! Submit [`crate::wmi::Request::Offload`] on the same serialized
//! owner used for ordinary vdev commands. The host chooses addresses,
//! keys, filters and wake configuration. Key installation does not
//! perform an authentication exchange. Issue a WMI echo to order
//! unacknowledged commands before requesting sleep. On wake query
//! [`Gtk::Status`] and reconcile the response before disconnecting.
//!
//! linux: Qualcomm wmi_unified_pmo_tlv.c, fw-api/fw/wmi_unified.h,
//! wmi_tlv_defs.h and ath10k/wmi-tlv.c.
use super::{
    Command, Feature, PARAM, checked_vdev,
    ids::{cmd, tag},
    single,
};
use crate::Result;

mod filter;
mod gtk;
mod network;

pub use filter::{Action, Actions, Beacon, Change, Hardware, MULTICAST_LIMIT, Multicast};
pub use gtk::{GTK_PORTS, Gtk, Refresh};
pub use network::{ARP_LIMIT, Addresses, Arp, Keepalive, Method, NS_LIMIT, Neighbor};

/// Typed WMI power-management services. Program active policy per
/// virtual device. Separate calls can replace individual tables.
#[derive(Clone, Copy)]
pub enum Operation<'a> {
    /// ARP and IPv6 neighbor solicitation response tables.
    Addresses(Addresses<'a>),
    /// Group key refresh or status request.
    Gtk(Gtk<'a>),
    /// Station keep-alive frames.
    Keepalive(Keepalive),
    /// Multicast receive filters.
    Multicast(Multicast<'a>),
    /// Install beacon element masks, or remove the filter.
    Beacon(Option<&'a Beacon>),
    /// Have the target report channel switch announcements of the associated
    /// AP as [`crate::wmi::Event::Switch`]. The host still has to act on them.
    ChannelSwitch(bool),
    /// Protected Management Frame SA Query retry interval in milliseconds
    /// and retry limit.
    SaQuery(u32, u32),
    /// Hardware multicast and broadcast suppression.
    Hardware(Hardware),
    /// IPv6 neighbor advertisement filtering.
    NeighborFilter(bool),
    /// IPv6 router advertisement wake slot, and optional rate limit.
    /// Passing `None` removes the slot.
    Router(u8, Option<u16>),
    /// Set or remove the specified extended wake events. Bits 0 to
    /// 49 follow `WOW_WAKE_EVENT_TYPE`. Action frame reception is bit 49.
    Wake([u32; 4], bool),
    /// Action management frame categories and subcategory masks.
    Actions(Action, &'a Actions),
}
impl Operation<'_> {
    /// Required advertised service. The host supplies the actual role.
    pub const fn feature(self, ap: bool) -> Option<Feature> {
        Some(match self {
            Self::Addresses(_) if ap => Feature::ApArpNs,
            Self::Addresses(_) => Feature::ArpNs,
            Self::Gtk(_) => Feature::Gtk,
            Self::Keepalive(_) => Feature::Keepalive,
            Self::Multicast(Multicast::Enhanced(_)) => Feature::EnhancedMulticast,
            Self::Multicast(Multicast::List(..)) => Feature::MultipleMulticast,
            Self::Multicast(Multicast::Address(..)) => return None,
            Self::Beacon(_) => Feature::BeaconFilter,
            Self::ChannelSwitch(_) => Feature::ChannelSwitch,
            Self::SaQuery(..) => Feature::Pmf,
            Self::Hardware(_) => Feature::HardwareFilter,
            _ => Feature::Wake,
        })
    }

    /// Encode without submission. Clear the output after use when it
    /// carries GTK session material.
    pub fn encode(self, out: &mut [u8], vdev: u8) -> Result<usize> {
        let id = checked_vdev(vdev)?;
        match self {
            Self::Addresses(v) => v.encode(out, id),
            Self::Gtk(v) => v.encode(out, id),
            Self::Keepalive(v) => v.encode(out, id),
            Self::Multicast(v) => v.encode(out, id),
            Self::Beacon(Some(v)) => v.encode(out, id),
            Self::Beacon(None) => single(out, cmd::RMV_BCN_FILTER, tag::RMV_BCN_FILTER_CMD, &[id]),
            Self::ChannelSwitch(enable) => single(
                out,
                cmd::CSA_OFFLOAD_ENABLE,
                tag::CSA_OFFLOAD_ENABLE_CMD,
                &[id, u32::from(enable)],
            ),
            Self::SaQuery(interval, tries) => {
                if interval == 0 || tries == 0 {
                    return Err(PARAM);
                }
                single(
                    out,
                    cmd::PMF_OFFLOAD_SET_SA_QUERY,
                    tag::PMF_OFFLOAD_SET_SA_QUERY_CMD,
                    &[id, interval, tries],
                )
            }
            Self::Hardware(v) => v.encode(out, id),
            Self::NeighborFilter(enable) => single(
                out,
                cmd::WOW_ENABLE_ICMPV6_NA_FLT,
                tag::WOW_ENABLE_ICMPV6_NA_FLT_CMD,
                &[id, u32::from(enable)],
            ),
            Self::Router(slot, interval) => filter::router(out, id, slot, interval),
            Self::Wake(bits, enable) => {
                let [lo, hi, c, d] = bits;
                if lo | hi == 0 || hi >= 1 << 18 || c != 0 || d != 0 {
                    return Err(PARAM);
                }
                single(
                    out,
                    cmd::WOW_ENABLE_DISABLE_WAKE_EVENT,
                    tag::WOW_ADD_DEL_EVT_CMD,
                    &[id, u32::from(enable), lo, hi, c, d],
                )
            }
            Self::Actions(action, map) => map.encode(out, id, action),
        }
    }
}
