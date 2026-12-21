//! Plug a device from the USB bus model into a real xHCI transport.
//! Clock it with the controller's virtual time, including class requests.

use super::{BulkResult, ControlResult, DeviceSpeed, VirtualDevice};
use usb::{SetupPacket, Speed};
use usb_model::{Ctrl, Pkt};

#[derive(Clone, Debug)]
pub(super) struct Function {
    pub(super) device: usb_model::VirtualDevice,
    now_ns: u64,
    isoch: bool,
}

pub(super) fn class_speed(speed: Speed) -> DeviceSpeed {
    match speed {
        Speed::Low => DeviceSpeed::Low,
        Speed::Full => DeviceSpeed::Full,
        Speed::High => DeviceSpeed::High,
        Speed::Super => DeviceSpeed::Super,
        Speed::SuperPlus => DeviceSpeed::SuperPlus,
    }
}

impl VirtualDevice {
    /// Use the supplied device for descriptors, control and packet traffic
    /// in place of the loopback endpoints (feature `classes`). Speed and
    /// IDs come from the device. Arm class or packet faults on
    /// [`Self::function_mut`]. The outer EP0 stall switch still applies.
    #[must_use]
    pub fn with_function(device: usb_model::VirtualDevice) -> Self {
        let mut v = Self::new(class_speed(device.speed));
        v.vendor_id = device.vendor_id;
        v.product_id = device.product_id;
        v.address = device.address;
        v.configuration = device.configuration;
        v.function = Some(Function {
            device,
            now_ns: 0,
            isoch: false,
        });
        v
    }

    /// Access the attached USB bus model device, if present.
    pub fn function_mut(&mut self) -> Option<&mut usb_model::VirtualDevice> {
        self.function.as_mut().map(|f| &mut f.device)
    }

    pub(super) fn endpoint_time(&mut self, now_ns: u64, ep_type: u32) {
        if let Some(f) = &mut self.function {
            f.now_ns = now_ns;
            f.isoch = matches!(ep_type, 1 | 5);
        }
    }
}

impl Function {
    pub(super) fn control(&mut self, setup: [u8; 8], data: &[u8]) -> ControlResult {
        Endpoint::new(&mut self.device, self.now_ns, self.isoch).control(setup, data)
    }

    pub(super) fn transfer(&mut self, ep: u8, stream: u16, data: &[u8], max: usize) -> BulkResult {
        Endpoint::new(&mut self.device, self.now_ns, self.isoch).transfer(ep, stream, data, max)
    }
}

pub(crate) struct Endpoint<'a> {
    pub(super) device: &'a mut usb_model::VirtualDevice,
    now_ns: u64,
    isoch: bool,
}

impl<'a> Endpoint<'a> {
    pub(super) fn new(device: &'a mut usb_model::VirtualDevice, now_ns: u64, isoch: bool) -> Self {
        Self {
            device,
            now_ns,
            isoch,
        }
    }

    pub(super) fn control(self, setup: [u8; 8], data: &[u8]) -> ControlResult {
        let packet = SetupPacket::from_bytes(&setup);
        match self.device.control(packet, data, self.now_ns) {
            Ctrl::Ok(mut bytes) => {
                bytes.truncate(usize::from(packet.length));
                ControlResult::Ok(bytes)
            }
            Ctrl::Stall => ControlResult::Stall,
        }
    }

    pub(super) fn transfer(self, ep: u8, stream: u16, data: &[u8], max: usize) -> BulkResult {
        if self.device.configuration == 0 {
            return BulkResult::Stall;
        }
        match self
            .device
            .transfer_stream(ep, stream, data, max, self.now_ns)
        {
            Pkt::Data(bytes) if bytes.len() <= max => BulkResult::Ok(bytes),
            Pkt::Data(_) | Pkt::Babble => BulkResult::Babble,
            Pkt::Nak if self.isoch => BulkResult::Ok(Vec::new()),
            Pkt::Nak => BulkResult::Nak,
            Pkt::Stall => BulkResult::Stall,
            Pkt::TransactionError => BulkResult::TransactionError,
        }
    }
}
