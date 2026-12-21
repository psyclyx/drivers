//! Walk the configured parent slots from the root port to the destination.
//! Decode raw slot dwords independently of the HCD's context declarations.
use crate::{
    XhciModel,
    layout::{PORT_CCS, PORT_PED, SLOT_CONFIGURED},
    usbdev::Target,
};
use sim::Bus;

impl XhciModel {
    /// Resolve a slot's class device, including devices behind external
    /// hubs. A disconnected or unpowered path and a replacement device
    /// at address zero do not match the old addressed slot.
    #[cfg(feature = "classes")]
    pub fn slot_function_mut(&mut self, slot: u8) -> Option<&mut usb_model::VirtualDevice> {
        let s = self.slots.get(usize::from(slot))?;
        if !s.enabled || s.port == 0 {
            return None;
        }
        let d = self
            .ports
            .get_mut(usize::from(s.port) - 1)?
            .device
            .as_mut()?
            .downstream(s.route, self.now.as_nanos())?;
        (s.address == d.address).then_some(d)
    }

    // xHCI 6.2.2. Every nonzero nibble must select a port on an
    // already-configured hub. The closest high-speed hop on a LS/FS
    // route determines the split transaction translator.
    pub(super) fn resolve(&self, bus: &Bus, port: u8, dw0: u32, dw2: u32) -> Option<[u8; 5]> {
        let mut route = [0u8; 5];
        let mut digits = dw0 & 0x000f_ffff;
        let speed = (dw0 >> 20) & 15;
        let mut translator = None;
        for level in 0..5 {
            if digits == 0 {
                break;
            }
            let mut hop = (digits & 15) as u8;
            if hop == 0 {
                return None;
            }
            let parent = self.slots.iter().position(|s| {
                s.enabled && s.state == SLOT_CONFIGURED && s.port == port && s.route == route
            })? as u8;
            let [hub, ports, _, _] = self.slot_context(bus, parent)?;
            if hub & (1 << 26) == 0 {
                return None;
            }
            let parent_speed = (hub >> 20) & 15;
            if parent_speed == 3 && matches!(speed, 1 | 2) {
                // USB 2 ports >15 saturate the route nibble. For split
                // transfers the TT port retains the full port number.
                let tt_port = (dw2 >> 8) as u8;
                if hop == 15 && tt_port > 15 {
                    hop = tt_port;
                }
                translator = Some((parent, hop, hub & (1 << 25) != 0));
            }
            if self.cfg.hci_version > 0x95 && hop > (ports >> 24) as u8 {
                return None;
            }
            route[level] = hop;
            digits >>= 4;
        }
        let tt = (dw2 as u8, (dw2 >> 8) as u8, dw0 & (1 << 25) != 0);
        (tt == translator.unwrap_or_default()).then_some(route)
    }

    pub(super) fn routed_target(
        &mut self,
        port: u8,
        route: [u8; 5],
        ep_type: u32,
    ) -> Option<Target<'_>> {
        let p = self.ports.get_mut(usize::from(port).checked_sub(1)?)?;
        if p.portsc & (PORT_CCS | PORT_PED) != PORT_CCS | PORT_PED {
            return None;
        }
        p.device
            .as_mut()?
            .target(route, self.now.as_nanos(), ep_type)
    }

    pub(super) fn device_for_slot(&mut self, slot: u8, ep_type: u32) -> Option<Target<'_>> {
        let s = self.slots.get(usize::from(slot))?;
        let address = s.address;
        let d = self.routed_target(s.port, s.route, ep_type)?;
        (d.address() == address).then_some(d)
    }
}
