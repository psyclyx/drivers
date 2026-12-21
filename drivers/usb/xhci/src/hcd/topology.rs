//! Validate each child against an acknowledged upstream hub context.
use super::{
    DeviceHandle, HostController, HubInfo, Speed, Topology, TransferError, XSpeed, XhciHost,
};
use hw::{DmaBuffer, Mmio};
use usb::wire::hub::HubDescriptor;

impl<M: Mmio, D: DmaBuffer, const SLOTS: usize, const EPS: usize, const Q: usize>
    XhciHost<M, D, SLOTS, EPS, Q>
{
    pub(super) fn validate_route(&self, t: Topology, speed: Speed) -> Result<(), TransferError> {
        let invalid = TransferError::Unsupported;
        if !t.valid() || t.root_port > self.root_ports() {
            return Err(invalid);
        }
        if let Some(id) = t.parent {
            let parent = &self.slots[self.slot_index(id)?];
            let hub = parent.hub.ok_or(invalid)?;
            // A USB 3 hub has a distinct USB 2 companion. A full speed
            // hub can transport only full and low speed traffic.
            if t.parent_port > hub.num_ports
                || speed.is_superspeed() != parent.speed.is_superspeed()
                || (parent.speed == XSpeed::Full && speed == Speed::High)
            {
                return Err(invalid);
            }
            let translator = (parent.speed == XSpeed::High).then_some(hub.multi_tt);
            if parent.topology.child(id, t.parent_port, speed, translator) != t {
                return Err(invalid);
            }
        }
        // Compare the actual port too. Ports above fifteen share a
        // saturated route nibble in the hardware context.
        if self.slots.iter().any(|s| {
            s.id != 0
                && s.topology.root_port == t.root_port
                && s.topology.parent == t.parent
                && s.topology.parent_port == t.parent_port
        }) {
            return Err(TransferError::Busy);
        }
        Ok(())
    }

    pub(super) fn validate_hub(&self, i: usize, info: HubInfo) -> Result<(), TransferError> {
        let s = &self.slots[i];
        let limit = if s.speed.is_superspeed() {
            HubDescriptor::SS_MAX_PORTS
        } else {
            HubDescriptor::MAX_CHILDREN
        };
        if !(1..=limit).contains(&info.num_ports)
            || s.speed == XSpeed::Low
            || (info.multi_tt && s.speed != XSpeed::High)
            || s.topology.depth >= Topology::MAX_DEPTH
        {
            return Err(TransferError::Unsupported);
        }
        self.require_leaf(DeviceHandle(s.id))
    }

    /// xHCI 4.6.4. A TT and its root path stay live until every
    /// downstream slot has acknowledged Disable Slot.
    pub(super) fn require_leaf(&self, dev: DeviceHandle) -> Result<(), TransferError> {
        if self
            .slots
            .iter()
            .any(|s| s.id != 0 && s.topology.parent == Some(dev))
        {
            return Err(TransferError::Busy);
        }
        Ok(())
    }
}
