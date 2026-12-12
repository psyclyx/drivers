//! Event Notification, Event Ack and Port Enable (`mpi2_ioc.h`), the
//! event reply, and the SAS topology change list `_scsih_sas_topology_change_event()`
//! turns into device additions and removals.

use hw::ByteSource;

use mpi2::function;

use super::{IocStatus, get8, get16, get32, put16, put32};

/// `MPI2_EVENT_NOTIFY_EVENTMASK_WORDS`.
pub const EVENTMASK_WORDS: usize = 4;
/// Bytes of `MPI2_EVENT_NOTIFICATION_REQUEST`.
pub const EVENT_NOTIFICATION_REQUEST_BYTES: usize = 0x2c;
/// Bytes of `MPI2_EVENT_ACK_REQUEST`.
pub const EVENT_ACK_REQUEST_BYTES: usize = 0x14;
/// Bytes of `MPI2_PORT_ENABLE_REQUEST`.
pub const PORT_ENABLE_REQUEST_BYTES: usize = 0x0c;
/// Offset of `EventData` in an event notification reply.
pub const EVENT_DATA: usize = 0x1c;

/// `MPI2_EVENT_*` this driver names.
pub mod code {
    /// `MPI2_EVENT_LOG_DATA`.
    pub const LOG_DATA: u16 = 0x0001;
    /// `MPI2_EVENT_STATE_CHANGE`.
    pub const STATE_CHANGE: u16 = 0x0002;
    /// `MPI2_EVENT_SAS_DEVICE_STATUS_CHANGE`.
    pub const SAS_DEVICE_STATUS_CHANGE: u16 = 0x000f;
    /// `MPI2_EVENT_IR_OPERATION_STATUS`.
    pub const IR_OPERATION_STATUS: u16 = 0x0014;
    /// `MPI2_EVENT_SAS_DISCOVERY`.
    pub const SAS_DISCOVERY: u16 = 0x0016;
    /// `MPI2_EVENT_SAS_BROADCAST_PRIMITIVE`.
    pub const SAS_BROADCAST_PRIMITIVE: u16 = 0x0017;
    /// `MPI2_EVENT_SAS_TOPOLOGY_CHANGE_LIST`.
    pub const SAS_TOPOLOGY_CHANGE_LIST: u16 = 0x001c;
    /// `MPI2_EVENT_SAS_ENCL_DEVICE_STATUS_CHANGE`.
    pub const SAS_ENCL_DEVICE_STATUS_CHANGE: u16 = 0x001d;
    /// `MPI2_EVENT_IR_VOLUME`.
    pub const IR_VOLUME: u16 = 0x001e;
    /// `MPI2_EVENT_IR_PHYSICAL_DISK`.
    pub const IR_PHYSICAL_DISK: u16 = 0x001f;
    /// `MPI2_EVENT_IR_CONFIGURATION_CHANGE_LIST`.
    pub const IR_CONFIGURATION_CHANGE_LIST: u16 = 0x0020;
    /// `MPI2_EVENT_LOG_ENTRY_ADDED`.
    pub const LOG_ENTRY_ADDED: u16 = 0x0021;
    /// `MPI2_EVENT_TEMP_THRESHOLD`.
    pub const TEMP_THRESHOLD: u16 = 0x0027;
    /// `MPI2_EVENT_PCIE_DEVICE_STATUS_CHANGE`.
    pub const PCIE_DEVICE_STATUS_CHANGE: u16 = 0x0030;
    /// `MPI2_EVENT_PCIE_ENUMERATION`.
    pub const PCIE_ENUMERATION: u16 = 0x0031;
    /// `MPI2_EVENT_PCIE_TOPOLOGY_CHANGE_LIST`.
    pub const PCIE_TOPOLOGY_CHANGE_LIST: u16 = 0x0032;
    /// `MPI2_EVENT_ACTIVE_CABLE_EXCEPTION`.
    pub const ACTIVE_CABLE_EXCEPTION: u16 = 0x0034;
    /// `MPI2_EVENT_SAS_DEVICE_DISCOVERY_ERROR`.
    pub const SAS_DEVICE_DISCOVERY_ERROR: u16 = 0x0035;
}

/// Event masks with `event` unmasked (`_base_unmask_events()`).
#[inline]
#[must_use]
pub const fn unmask(mut masks: [u32; EVENTMASK_WORDS], event: u16) -> [u32; EVENTMASK_WORDS] {
    if event < 128 {
        masks[(event / 32) as usize] &= !(1 << (event % 32));
    }
    masks
}

/// Is `event` unmasked in `masks`?
#[inline]
#[must_use]
pub const fn unmasked(masks: &[u32; EVENTMASK_WORDS], event: u16) -> bool {
    event < 128 && masks[(event / 32) as usize] & (1 << (event % 32)) == 0
}

/// The events `mpt3sas_base_attach()` unmasks for a SAS HBA (the PCIe
/// events too on MPI 2.6, which this driver does not handle and leaves
/// masked).
#[must_use]
pub const fn linux_event_masks() -> [u32; EVENTMASK_WORDS] {
    let mut m = [u32::MAX; EVENTMASK_WORDS];
    m = unmask(m, code::SAS_DISCOVERY);
    m = unmask(m, code::SAS_BROADCAST_PRIMITIVE);
    m = unmask(m, code::SAS_TOPOLOGY_CHANGE_LIST);
    m = unmask(m, code::SAS_DEVICE_STATUS_CHANGE);
    m = unmask(m, code::SAS_ENCL_DEVICE_STATUS_CHANGE);
    m = unmask(m, code::IR_CONFIGURATION_CHANGE_LIST);
    m = unmask(m, code::IR_VOLUME);
    m = unmask(m, code::IR_PHYSICAL_DISK);
    m = unmask(m, code::IR_OPERATION_STATUS);
    m = unmask(m, code::LOG_ENTRY_ADDED);
    m = unmask(m, code::TEMP_THRESHOLD);
    m = unmask(m, code::ACTIVE_CABLE_EXCEPTION);
    m = unmask(m, code::SAS_DEVICE_DISCOVERY_ERROR);
    m
}

/// An Event Notification request (`_base_event_notification()`).
#[must_use]
pub fn event_notification_request(
    masks: &[u32; EVENTMASK_WORDS],
) -> [u8; EVENT_NOTIFICATION_REQUEST_BYTES] {
    let mut b = [0u8; EVENT_NOTIFICATION_REQUEST_BYTES];
    b[3] = function::EVENT_NOTIFICATION;
    for (i, m) in masks.iter().enumerate() {
        put32(&mut b, 0x14 + 4 * i, *m);
    }
    b
}

/// The masks an Event Notification request carries (for models).
#[must_use]
pub fn event_masks_of<B: ByteSource + ?Sized>(b: &B) -> [u32; EVENTMASK_WORDS] {
    let mut m = [0u32; EVENTMASK_WORDS];
    for (i, w) in m.iter_mut().enumerate() {
        *w = get32(b, 0x14 + 4 * i);
    }
    m
}

/// An Event Ack request (`_base_async_event()`).
#[must_use]
pub fn event_ack_request(event: u16, context: u32) -> [u8; EVENT_ACK_REQUEST_BYTES] {
    let mut b = [0u8; EVENT_ACK_REQUEST_BYTES];
    b[3] = function::EVENT_ACK;
    put16(&mut b, 0x0c, event);
    put32(&mut b, 0x10, context);
    b
}

/// A Port Enable request (`_base_send_port_enable()`).
#[must_use]
pub const fn port_enable_request() -> [u8; PORT_ENABLE_REQUEST_BYTES] {
    let mut b = [0u8; PORT_ENABLE_REQUEST_BYTES];
    b[3] = function::PORT_ENABLE;
    b
}

/// `MPI2_EVENT_NOTIFICATION_REPLY`'s header.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EventReply {
    /// `EventDataLength`, in dwords.
    pub data_dwords: u16,
    /// `AckRequired`: the host must send an Event Ack.
    pub ack_required: bool,
    /// `IOCStatus`.
    pub ioc_status: IocStatus,
    /// `Event`.
    pub event: u16,
    /// `EventContext`: what the Event Ack echoes.
    pub context: u32,
}

impl EventReply {
    /// Decode the header of an event notification reply.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            data_dwords: get16(b, 0x00),
            ack_required: get8(b, 0x06) & 1 != 0,
            ioc_status: IocStatus(get16(b, 0x0e)),
            event: get16(b, 0x14),
            context: get32(b, 0x18),
        }
    }

    /// Write the header of a reply carrying `data_dwords` of event data
    /// (for models).
    pub fn encode(&self, b: &mut [u8]) {
        put16(b, 0x00, self.data_dwords);
        b[0x02] = (EVENT_DATA / 4) as u8 + self.data_dwords as u8;
        b[0x03] = function::EVENT_NOTIFICATION;
        b[0x06] = u8::from(self.ack_required);
        put16(b, 0x0e, self.ioc_status.0);
        put16(b, 0x14, self.event);
        put32(b, 0x18, self.context);
    }
}

/// `MPI2_EVENT_SAS_TOPO_ES_*`: what happened to the expander.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ExpStatus {
    /// `NO_EXPANDER`: the entries are the HBA's own phys.
    NoExpander,
    /// `ADDED`.
    Added,
    /// `NOT_RESPONDING`.
    NotResponding,
    /// `RESPONDING`.
    Responding,
    /// `DELAY_NOT_RESPONDING`.
    DelayNotResponding,
    /// Anything else.
    Other(u8),
}

impl ExpStatus {
    /// From the byte.
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v {
            0 => Self::NoExpander,
            1 => Self::Added,
            2 => Self::NotResponding,
            3 => Self::Responding,
            4 => Self::DelayNotResponding,
            v => Self::Other(v),
        }
    }
}

/// `MPI2_EVENT_SAS_TOPO_RC_*`: what happened at one phy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TopoReason {
    /// `TARG_ADDED`.
    TargetAdded,
    /// `TARG_NOT_RESPONDING`.
    TargetNotResponding,
    /// `PHY_CHANGED`.
    PhyChanged,
    /// `NO_CHANGE`.
    NoChange,
    /// `DELAY_NOT_RESPONDING`.
    DelayNotResponding,
    /// Anything else.
    Other(u8),
}

impl TopoReason {
    /// From `PhyStatus & MPI2_EVENT_SAS_TOPO_RC_MASK`.
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v & 0x0f {
            1 => Self::TargetAdded,
            2 => Self::TargetNotResponding,
            3 => Self::PhyChanged,
            4 => Self::NoChange,
            5 => Self::DelayNotResponding,
            v => Self::Other(v),
        }
    }
    /// The code.
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::TargetAdded => 1,
            Self::TargetNotResponding => 2,
            Self::PhyChanged => 3,
            Self::NoChange => 4,
            Self::DelayNotResponding => 5,
            Self::Other(v) => v & 0x0f,
        }
    }
}

/// `MPI2_EVENT_SAS_TOPO_PHYSTATUS_VACANT`.
pub const PHYSTATUS_VACANT: u8 = 0x80;
/// `MPI2_SAS_NEG_LINK_RATE_1_5`: the lowest rate a device is usable at.
pub const NEG_LINK_RATE_1_5: u8 = 0x08;
/// The most phy entries [`TopologyChangeList`] keeps (a 128-byte reply
/// frame holds `(128 - 0x1c - 12) / 4 = 22`).
pub const MAX_TOPO_ENTRIES: usize = 32;

/// `MPI2_EVENT_SAS_TOPO_PHY_ENTRY`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct TopoPhy {
    /// `AttachedDevHandle`.
    pub attached_dev_handle: u16,
    /// `LinkRate`: current rate in the high nibble, previous in the low.
    pub link_rate: u8,
    /// `PhyStatus`.
    pub phy_status: u8,
}

impl TopoPhy {
    /// `MPI2_EVENT_SAS_TOPO_RC_*`.
    #[inline]
    #[must_use]
    pub const fn reason(&self) -> TopoReason {
        TopoReason::from_raw(self.phy_status)
    }
    /// `MPI2_EVENT_SAS_TOPO_PHYSTATUS_VACANT`.
    #[inline]
    #[must_use]
    pub const fn vacant(&self) -> bool {
        self.phy_status & PHYSTATUS_VACANT != 0
    }
    /// The current link rate.
    #[inline]
    #[must_use]
    pub const fn rate(&self) -> u8 {
        self.link_rate >> 4
    }
    /// The previous link rate.
    #[inline]
    #[must_use]
    pub const fn prev_rate(&self) -> u8 {
        self.link_rate & 0x0f
    }
}

/// `MPI2_EVENT_DATA_SAS_TOPOLOGY_CHANGE_LIST`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TopologyChangeList {
    /// `EnclosureHandle`.
    pub enclosure_handle: u16,
    /// `ExpanderDevHandle` (zero for the HBA's own phys).
    pub expander_dev_handle: u16,
    /// `NumPhys`.
    pub num_phys: u8,
    /// `NumEntries` (the entries kept: at most [`MAX_TOPO_ENTRIES`]).
    pub num_entries: u8,
    /// `StartPhyNum`.
    pub start_phy_num: u8,
    /// `ExpStatus`.
    pub exp_status: ExpStatus,
    /// `PhysicalPort`.
    pub physical_port: u8,
    /// `PHY[]`.
    pub phy: [TopoPhy; MAX_TOPO_ENTRIES],
}

impl TopologyChangeList {
    /// Decode event data (from [`EVENT_DATA`] of the reply). Entries past
    /// the end of `b` are dropped.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        let mut phy = [TopoPhy::default(); MAX_TOPO_ENTRIES];
        let want = usize::from(get8(b, 0x08)).min(MAX_TOPO_ENTRIES);
        let fits = b.len().saturating_sub(0x0c) / 4;
        let n = want.min(fits);
        for (i, p) in phy.iter_mut().enumerate().take(n) {
            let at = 0x0c + 4 * i;
            *p = TopoPhy {
                attached_dev_handle: get16(b, at),
                link_rate: get8(b, at + 2),
                phy_status: get8(b, at + 3),
            };
        }
        Self {
            enclosure_handle: get16(b, 0x00),
            expander_dev_handle: get16(b, 0x02),
            num_phys: get8(b, 0x04),
            num_entries: n as u8,
            start_phy_num: get8(b, 0x09),
            exp_status: ExpStatus::from_raw(get8(b, 0x0a)),
            physical_port: get8(b, 0x0b),
            phy,
        }
    }

    /// Encode event data (for models); returns the bytes written.
    pub fn encode(&self, b: &mut [u8]) -> usize {
        put16(b, 0x00, self.enclosure_handle);
        put16(b, 0x02, self.expander_dev_handle);
        b[0x04] = self.num_phys;
        b[0x08] = self.num_entries;
        b[0x09] = self.start_phy_num;
        b[0x0a] = match self.exp_status {
            ExpStatus::NoExpander => 0,
            ExpStatus::Added => 1,
            ExpStatus::NotResponding => 2,
            ExpStatus::Responding => 3,
            ExpStatus::DelayNotResponding => 4,
            ExpStatus::Other(v) => v,
        };
        b[0x0b] = self.physical_port;
        for (i, p) in self
            .phy
            .iter()
            .enumerate()
            .take(usize::from(self.num_entries))
        {
            let at = 0x0c + 4 * i;
            put16(b, at, p.attached_dev_handle);
            b[at + 2] = p.link_rate;
            b[at + 3] = p.phy_status;
        }
        0x0c + 4 * usize::from(self.num_entries)
    }

    /// The entries.
    #[must_use]
    pub fn entries(&self) -> &[TopoPhy] {
        &self.phy[..usize::from(self.num_entries)]
    }

    /// What each entry means for the host's device table, as
    /// `_scsih_sas_topology_change_event()` decides: vacant phys are
    /// skipped unless the target stopped responding, handle zero is
    /// skipped, a phy change to a usable rate (re)checks the device.
    pub fn changes(&self) -> impl Iterator<Item = DeviceChange> + '_ {
        self.entries().iter().enumerate().filter_map(move |(i, p)| {
            let phy = self.start_phy_num.wrapping_add(i as u8);
            let reason = p.reason();
            if p.vacant() && reason != TopoReason::TargetNotResponding {
                return None;
            }
            let handle = p.attached_dev_handle;
            if handle == 0 {
                return None;
            }
            match reason {
                TopoReason::TargetAdded => Some(DeviceChange::Added { handle, phy }),
                TopoReason::TargetNotResponding => Some(DeviceChange::Removed { handle, phy }),
                TopoReason::PhyChanged
                    if p.rate() != p.prev_rate() && p.rate() >= NEG_LINK_RATE_1_5 =>
                {
                    Some(DeviceChange::Check { handle, phy })
                }
                _ => None,
            }
        })
    }
}

/// One device-level consequence of a topology change list.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DeviceChange {
    /// `MPI2_EVENT_SAS_TOPO_RC_TARG_ADDED`: read SAS Device Page 0 for the
    /// handle and add the end device (`_scsih_add_device()`).
    Added {
        /// The device handle.
        handle: u16,
        /// The parent's phy.
        phy: u8,
    },
    /// `MPI2_EVENT_SAS_TOPO_RC_TARG_NOT_RESPONDING`: remove it
    /// (`_scsih_device_remove_by_handle()`); outstanding requests to it
    /// complete as `DID_NO_CONNECT`.
    Removed {
        /// The device handle.
        handle: u16,
        /// The parent's phy.
        phy: u8,
    },
    /// `MPI2_EVENT_SAS_TOPO_RC_PHY_CHANGED` to a usable rate: check the
    /// device (`_scsih_check_device()`), adding it if it is new.
    Check {
        /// The device handle.
        handle: u16,
        /// The parent's phy.
        phy: u8,
    },
}

/// `MPI2_EVENT_DATA_SAS_DISCOVERY`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Discovery {
    /// `Flags` (`MPI2_EVENT_SAS_DISC_IN_PROGRESS`, `_DEVICE_CHANGE`).
    pub flags: u8,
    /// `ReasonCode`: 1 started, 2 completed.
    pub reason_code: u8,
    /// `PhysicalPort`.
    pub physical_port: u8,
    /// `DiscoveryStatus`.
    pub discovery_status: u32,
}

/// `MPI2_EVENT_SAS_DISC_RC_STARTED`.
pub const DISC_RC_STARTED: u8 = 0x01;
/// `MPI2_EVENT_SAS_DISC_RC_COMPLETED`.
pub const DISC_RC_COMPLETED: u8 = 0x02;

impl Discovery {
    /// Decode event data.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            flags: get8(b, 0),
            reason_code: get8(b, 1),
            physical_port: get8(b, 2),
            discovery_status: get32(b, 4),
        }
    }
    /// Encode event data.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; 8] {
        let mut b = [0u8; 8];
        b[0] = self.flags;
        b[1] = self.reason_code;
        b[2] = self.physical_port;
        put32(&mut b, 4, self.discovery_status);
        b
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn masks() {
        let m = linux_event_masks();
        assert!(unmasked(&m, code::SAS_TOPOLOGY_CHANGE_LIST));
        assert!(unmasked(&m, code::SAS_DISCOVERY));
        assert!(!unmasked(&m, code::LOG_DATA));
        assert!(!unmasked(&m, code::PCIE_TOPOLOGY_CHANGE_LIST));
        assert!(!unmasked(&m, 200));
        // 0x1c is bit 28 of word 0.
        assert_eq!(m[0] & (1 << 28), 0);
        let r = event_notification_request(&m);
        assert_eq!(r[3], function::EVENT_NOTIFICATION);
        assert_eq!(event_masks_of(&r[..]), m);
        let a = event_ack_request(0x1c, 0x55);
        assert_eq!(&a[0x0c..0x14], &[0x1c, 0, 0, 0, 0x55, 0, 0, 0]);
    }

    #[test]
    fn topology_decisions() {
        let mut t = TopologyChangeList {
            enclosure_handle: 1,
            expander_dev_handle: 0,
            num_phys: 8,
            num_entries: 5,
            start_phy_num: 2,
            exp_status: ExpStatus::NoExpander,
            physical_port: 0,
            phy: [TopoPhy::default(); MAX_TOPO_ENTRIES],
        };
        t.phy[0] = TopoPhy {
            attached_dev_handle: 9,
            link_rate: 0xa0,
            phy_status: 1,
        };
        t.phy[1] = TopoPhy {
            attached_dev_handle: 10,
            link_rate: 0,
            phy_status: 0x82,
        };
        t.phy[2] = TopoPhy {
            attached_dev_handle: 11,
            link_rate: 0,
            phy_status: 0x81,
        }; // vacant add
        t.phy[3] = TopoPhy {
            attached_dev_handle: 12,
            link_rate: 0xa9,
            phy_status: 3,
        };
        t.phy[4] = TopoPhy {
            attached_dev_handle: 0,
            link_rate: 0,
            phy_status: 1,
        };
        let c: Vec<_> = t.changes().collect();
        assert_eq!(
            c,
            [
                DeviceChange::Added { handle: 9, phy: 2 },
                DeviceChange::Removed { handle: 10, phy: 3 },
                DeviceChange::Check { handle: 12, phy: 5 },
            ]
        );
        let mut b = [0u8; 128];
        let n = t.encode(&mut b);
        assert_eq!(n, 0x0c + 20);
        assert_eq!(TopologyChangeList::parse(&b[..n]), t);
    }

    proptest! {
        #[test]
        fn topology_parse_is_total(b in prop::collection::vec(any::<u8>(), 0..200)) {
            let t = TopologyChangeList::parse(&b[..]);
            prop_assert!(usize::from(t.num_entries) <= MAX_TOPO_ENTRIES);
            prop_assert!(t.changes().count() <= usize::from(t.num_entries));
        }

        #[test]
        fn event_header_round_trips(len in 0u16..40, ack in any::<bool>(), ev in any::<u16>(), ctx in any::<u32>()) {
            let e = EventReply { data_dwords: len, ack_required: ack, ioc_status: IocStatus::SUCCESS, event: ev, context: ctx };
            let mut b = [0u8; 0x1c];
            e.encode(&mut b);
            prop_assert_eq!(EventReply::parse(&b[..]), e);
        }
    }
}
