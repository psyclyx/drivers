//! Select a packet target at the instant of an exchange. Never cache a
//! reference across port reset, unplug or a later command.
#[cfg(feature = "classes")]
use super::classes::{Endpoint, class_speed};
use super::{BulkResult, ControlResult, DeviceSpeed, VirtualDevice};

pub(crate) enum Target<'a> {
    Direct(&'a mut VirtualDevice),
    #[cfg(feature = "classes")]
    Child(Endpoint<'a>),
}

impl VirtualDevice {
    pub(crate) fn target(
        &mut self,
        route: [u8; 5],
        now_ns: u64,
        ep_type: u32,
    ) -> Option<Target<'_>> {
        if route[0] == 0 {
            #[cfg(feature = "classes")]
            self.endpoint_time(now_ns, ep_type);
            return Some(Target::Direct(self));
        }
        #[cfg(feature = "classes")]
        {
            let device = self.downstream(route, now_ns)?;
            Some(Target::Child(Endpoint::new(
                device,
                now_ns,
                matches!(ep_type, 1 | 5),
            )))
        }
        #[cfg(not(feature = "classes"))]
        {
            let _ = (now_ns, ep_type);
            None
        }
    }

    #[cfg(feature = "classes")]
    pub(crate) fn downstream(
        &mut self,
        route: [u8; 5],
        now_ns: u64,
    ) -> Option<&mut usb_model::VirtualDevice> {
        let mut device = self.function_mut()?;
        for (depth, port) in route.into_iter().take_while(|&p| p != 0).enumerate() {
            if device.configuration == 0 {
                return None;
            }
            let hub = device.as_hub_mut()?;
            if hub.superspeed && hub.depth != Some(depth as u16) {
                return None;
            }
            hub.settle(now_ns);
            let p = hub.ports.get_mut(usize::from(port) - 1)?;
            if !p.powered || !p.enabled || p.suspended || p.reset_until.is_some() {
                return None;
            }
            device = p.device.as_deref_mut()?;
        }
        Some(device)
    }
}

impl Target<'_> {
    pub(crate) fn speed(&self) -> DeviceSpeed {
        match self {
            Self::Direct(d) => d.speed,
            #[cfg(feature = "classes")]
            Self::Child(c) => class_speed(c.device.speed),
        }
    }

    pub(crate) fn address(&self) -> u8 {
        match self {
            Self::Direct(d) => d.address,
            #[cfg(feature = "classes")]
            Self::Child(c) => c.device.address,
        }
    }

    pub(crate) fn reset(self) {
        match self {
            Self::Direct(d) => d.reset(),
            #[cfg(feature = "classes")]
            Self::Child(c) => c.device.bus_reset(),
        }
    }

    pub(crate) fn control(self, setup: [u8; 8], data: &[u8]) -> ControlResult {
        match self {
            Self::Direct(d) => d.control(setup, data),
            #[cfg(feature = "classes")]
            Self::Child(c) => c.control(setup, data),
        }
    }

    pub(crate) fn bulk_in_stream(self, ep: u8, stream: u16, max: usize) -> BulkResult {
        match self {
            Self::Direct(d) => d.bulk_in_stream(ep, stream, max),
            #[cfg(feature = "classes")]
            Self::Child(c) => c.transfer(ep, stream, &[], max),
        }
    }

    pub(crate) fn bulk_out_stream(self, ep: u8, stream: u16, data: &[u8]) -> BulkResult {
        match self {
            Self::Direct(d) => d.bulk_out_stream(ep, stream, data),
            #[cfg(feature = "classes")]
            Self::Child(c) => c.transfer(ep, stream, data, 0),
        }
    }
}
