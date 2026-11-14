//! USB chapter 9: the SETUP packet and the standard descriptors a host
//! controller driver needs to configure endpoints (Linux
//! `include/uapi/linux/usb/ch9.h`).
//!
//! Only parsing and the handful of requests enumeration needs; a USB core
//! on top owns everything else.

/// `bmRequestType` direction bit: device to host (Linux `USB_DIR_IN`).
pub const DIR_IN: u8 = 0x80;
/// Request type: standard (Linux `USB_TYPE_STANDARD`).
pub const TYPE_STANDARD: u8 = 0x00;
/// Request type: class.
pub const TYPE_CLASS: u8 = 0x20;
/// Request type: vendor.
pub const TYPE_VENDOR: u8 = 0x40;
/// Recipient: device.
pub const RECIP_DEVICE: u8 = 0x00;
/// Recipient: interface.
pub const RECIP_INTERFACE: u8 = 0x01;
/// Recipient: endpoint.
pub const RECIP_ENDPOINT: u8 = 0x02;

/// Standard request codes (Linux `USB_REQ_*`).
pub mod request {
    /// GET_STATUS.
    pub const GET_STATUS: u8 = 0x00;
    /// CLEAR_FEATURE.
    pub const CLEAR_FEATURE: u8 = 0x01;
    /// SET_FEATURE.
    pub const SET_FEATURE: u8 = 0x03;
    /// SET_ADDRESS. The xHC issues this itself during Address Device.
    pub const SET_ADDRESS: u8 = 0x05;
    /// GET_DESCRIPTOR.
    pub const GET_DESCRIPTOR: u8 = 0x06;
    /// SET_DESCRIPTOR.
    pub const SET_DESCRIPTOR: u8 = 0x07;
    /// GET_CONFIGURATION.
    pub const GET_CONFIGURATION: u8 = 0x08;
    /// SET_CONFIGURATION.
    pub const SET_CONFIGURATION: u8 = 0x09;
    /// GET_INTERFACE.
    pub const GET_INTERFACE: u8 = 0x0a;
    /// SET_INTERFACE.
    pub const SET_INTERFACE: u8 = 0x0b;
    /// SET_SEL (USB 3).
    pub const SET_SEL: u8 = 0x30;
    /// SET_ISOCH_DELAY (USB 3).
    pub const SET_ISOCH_DELAY: u8 = 0x31;
}

/// Descriptor types (Linux `USB_DT_*`).
pub mod descriptor {
    /// DEVICE.
    pub const DEVICE: u8 = 0x01;
    /// CONFIGURATION.
    pub const CONFIG: u8 = 0x02;
    /// STRING.
    pub const STRING: u8 = 0x03;
    /// INTERFACE.
    pub const INTERFACE: u8 = 0x04;
    /// ENDPOINT.
    pub const ENDPOINT: u8 = 0x05;
    /// DEVICE_QUALIFIER.
    pub const DEVICE_QUALIFIER: u8 = 0x06;
    /// BOS (USB 3).
    pub const BOS: u8 = 0x0f;
    /// SUPERSPEED_USB_ENDPOINT_COMPANION (Linux `USB_DT_SS_ENDPOINT_COMP`).
    pub const SS_ENDPOINT_COMPANION: u8 = 0x30;
}

/// Standard feature selectors.
pub mod feature {
    /// ENDPOINT_HALT.
    pub const ENDPOINT_HALT: u16 = 0;
    /// DEVICE_REMOTE_WAKEUP.
    pub const DEVICE_REMOTE_WAKEUP: u16 = 1;
}

/// The 8-byte SETUP packet (USB 2.0 9.3; Linux `struct usb_ctrlrequest`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct SetupPacket {
    /// bmRequestType.
    pub request_type: u8,
    /// bRequest.
    pub request: u8,
    /// wValue.
    pub value: u16,
    /// wIndex.
    pub index: u16,
    /// wLength: bytes in the data stage.
    pub length: u16,
}

impl SetupPacket {
    /// Encode little-endian.
    #[inline]
    #[must_use]
    pub const fn to_bytes(self) -> [u8; 8] {
        let v = self.value.to_le_bytes();
        let i = self.index.to_le_bytes();
        let l = self.length.to_le_bytes();
        [
            self.request_type,
            self.request,
            v[0],
            v[1],
            i[0],
            i[1],
            l[0],
            l[1],
        ]
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub const fn from_bytes(b: &[u8; 8]) -> Self {
        Self {
            request_type: b[0],
            request: b[1],
            value: u16::from_le_bytes([b[2], b[3]]),
            index: u16::from_le_bytes([b[4], b[5]]),
            length: u16::from_le_bytes([b[6], b[7]]),
        }
    }
    /// Is the data stage device-to-host?
    #[inline]
    #[must_use]
    pub const fn is_in(self) -> bool {
        self.request_type & DIR_IN != 0
    }

    /// GET_DESCRIPTOR(type, index) with `length` bytes requested; `lang_id`
    /// is the string descriptor language (0 otherwise).
    #[inline]
    #[must_use]
    pub const fn get_descriptor(desc_type: u8, index: u8, lang_id: u16, length: u16) -> Self {
        Self {
            request_type: DIR_IN | TYPE_STANDARD | RECIP_DEVICE,
            request: request::GET_DESCRIPTOR,
            value: ((desc_type as u16) << 8) | index as u16,
            index: lang_id,
            length,
        }
    }
    /// SET_CONFIGURATION(value).
    #[inline]
    #[must_use]
    pub const fn set_configuration(value: u8) -> Self {
        Self {
            request_type: TYPE_STANDARD | RECIP_DEVICE,
            request: request::SET_CONFIGURATION,
            value: value as u16,
            index: 0,
            length: 0,
        }
    }
    /// SET_INTERFACE(interface, alternate).
    #[inline]
    #[must_use]
    pub const fn set_interface(interface: u8, alternate: u8) -> Self {
        Self {
            request_type: TYPE_STANDARD | RECIP_INTERFACE,
            request: request::SET_INTERFACE,
            value: alternate as u16,
            index: interface as u16,
            length: 0,
        }
    }
    /// CLEAR_FEATURE(ENDPOINT_HALT) for endpoint `address` (with direction
    /// bit), the device-side half of stall recovery.
    #[inline]
    #[must_use]
    pub const fn clear_endpoint_halt(address: u8) -> Self {
        Self {
            request_type: TYPE_STANDARD | RECIP_ENDPOINT,
            request: request::CLEAR_FEATURE,
            value: feature::ENDPOINT_HALT,
            index: address as u16,
            length: 0,
        }
    }
    /// GET_STATUS for the device (2 bytes).
    #[inline]
    #[must_use]
    pub const fn get_device_status() -> Self {
        Self {
            request_type: DIR_IN | TYPE_STANDARD | RECIP_DEVICE,
            request: request::GET_STATUS,
            value: 0,
            index: 0,
            length: 2,
        }
    }
}

/// Device descriptor (USB 2.0 9.6.1; Linux `struct usb_device_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DeviceDescriptor {
    /// bcdUSB.
    pub usb_version: u16,
    /// bDeviceClass.
    pub class: u8,
    /// bDeviceSubClass.
    pub sub_class: u8,
    /// bDeviceProtocol.
    pub protocol: u8,
    /// bMaxPacketSize0: for SuperSpeed devices an exponent (9 = 512 bytes).
    pub max_packet_size0: u8,
    /// idVendor.
    pub vendor_id: u16,
    /// idProduct.
    pub product_id: u16,
    /// bcdDevice.
    pub device_version: u16,
    /// iManufacturer.
    pub manufacturer: u8,
    /// iProduct.
    pub product: u8,
    /// iSerialNumber.
    pub serial_number: u8,
    /// bNumConfigurations.
    pub num_configurations: u8,
}

impl DeviceDescriptor {
    /// bLength of a device descriptor.
    pub const SIZE: usize = 18;

    /// Parse; needs at least 8 bytes (the first GET_DESCRIPTOR reads only
    /// those, enough for `max_packet_size0`). Fields past the available
    /// bytes are zero.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        if b.len() < 8 || b[1] != descriptor::DEVICE {
            return None;
        }
        let at = |i: usize| b.get(i).copied().unwrap_or(0);
        let at16 = |i: usize| u16::from_le_bytes([at(i), at(i + 1)]);
        Some(Self {
            usb_version: at16(2),
            class: at(4),
            sub_class: at(5),
            protocol: at(6),
            max_packet_size0: at(7),
            vendor_id: at16(8),
            product_id: at16(10),
            device_version: at16(12),
            manufacturer: at(14),
            product: at(15),
            serial_number: at(16),
            num_configurations: at(17),
        })
    }

    /// Encode the full 18 bytes.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0u8; Self::SIZE];
        b[0] = Self::SIZE as u8;
        b[1] = descriptor::DEVICE;
        b[2..4].copy_from_slice(&self.usb_version.to_le_bytes());
        b[4] = self.class;
        b[5] = self.sub_class;
        b[6] = self.protocol;
        b[7] = self.max_packet_size0;
        b[8..10].copy_from_slice(&self.vendor_id.to_le_bytes());
        b[10..12].copy_from_slice(&self.product_id.to_le_bytes());
        b[12..14].copy_from_slice(&self.device_version.to_le_bytes());
        b[14] = self.manufacturer;
        b[15] = self.product;
        b[16] = self.serial_number;
        b[17] = self.num_configurations;
        b
    }

    /// The endpoint 0 max packet size in bytes: SuperSpeed devices encode
    /// `2^bMaxPacketSize0` (USB 3.2 9.6.1), everything else the byte count.
    #[inline]
    #[must_use]
    pub fn ep0_max_packet(&self, superspeed: bool) -> u16 {
        if superspeed {
            1u16 << self.max_packet_size0.min(15)
        } else {
            u16::from(self.max_packet_size0)
        }
    }
}

/// Configuration descriptor header (USB 2.0 9.6.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ConfigDescriptor {
    /// wTotalLength: bytes of the whole configuration blob.
    pub total_length: u16,
    /// bNumInterfaces.
    pub num_interfaces: u8,
    /// bConfigurationValue.
    pub configuration_value: u8,
    /// iConfiguration.
    pub configuration: u8,
    /// bmAttributes.
    pub attributes: u8,
    /// bMaxPower, 2 mA units (8 mA for SuperSpeed).
    pub max_power: u8,
}

impl ConfigDescriptor {
    /// bLength of a configuration descriptor.
    pub const SIZE: usize = 9;

    /// Parse the 9-byte header.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        if b.len() < Self::SIZE || b[1] != descriptor::CONFIG {
            return None;
        }
        Some(Self {
            total_length: u16::from_le_bytes([b[2], b[3]]),
            num_interfaces: b[4],
            configuration_value: b[5],
            configuration: b[6],
            attributes: b[7],
            max_power: b[8],
        })
    }

    /// Encode the 9-byte header.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let l = self.total_length.to_le_bytes();
        [
            Self::SIZE as u8,
            descriptor::CONFIG,
            l[0],
            l[1],
            self.num_interfaces,
            self.configuration_value,
            self.configuration,
            self.attributes,
            self.max_power,
        ]
    }
}

/// Interface descriptor (USB 2.0 9.6.5).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct InterfaceDescriptor {
    /// bInterfaceNumber.
    pub interface_number: u8,
    /// bAlternateSetting.
    pub alternate_setting: u8,
    /// bNumEndpoints.
    pub num_endpoints: u8,
    /// bInterfaceClass.
    pub class: u8,
    /// bInterfaceSubClass.
    pub sub_class: u8,
    /// bInterfaceProtocol.
    pub protocol: u8,
    /// iInterface.
    pub interface: u8,
}

impl InterfaceDescriptor {
    /// bLength.
    pub const SIZE: usize = 9;

    /// Parse.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        if b.len() < Self::SIZE || b[1] != descriptor::INTERFACE {
            return None;
        }
        Some(Self {
            interface_number: b[2],
            alternate_setting: b[3],
            num_endpoints: b[4],
            class: b[5],
            sub_class: b[6],
            protocol: b[7],
            interface: b[8],
        })
    }

    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        [
            Self::SIZE as u8,
            descriptor::INTERFACE,
            self.interface_number,
            self.alternate_setting,
            self.num_endpoints,
            self.class,
            self.sub_class,
            self.protocol,
            self.interface,
        ]
    }
}

/// Endpoint transfer types (bmAttributes bits 1:0; Linux `USB_ENDPOINT_XFER_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum TransferKind {
    /// Control.
    Control = 0,
    /// Isochronous.
    Isochronous = 1,
    /// Bulk.
    Bulk = 2,
    /// Interrupt.
    Interrupt = 3,
}

impl TransferKind {
    /// From bmAttributes.
    #[inline]
    #[must_use]
    pub const fn from_attributes(attr: u8) -> Self {
        match attr & 0x3 {
            0 => Self::Control,
            1 => Self::Isochronous,
            2 => Self::Bulk,
            _ => Self::Interrupt,
        }
    }
}

/// Endpoint descriptor (USB 2.0 9.6.6; Linux `struct usb_endpoint_descriptor`,
/// 7-byte form).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EndpointDescriptor {
    /// bEndpointAddress: number in bits 3:0, direction in bit 7.
    pub address: u8,
    /// bmAttributes.
    pub attributes: u8,
    /// wMaxPacketSize: bits 10:0 size, bits 12:11 additional transactions
    /// per microframe for high-speed periodic endpoints.
    pub max_packet_size: u16,
    /// bInterval.
    pub interval: u8,
}

impl EndpointDescriptor {
    /// bLength of the standard form.
    pub const SIZE: usize = 7;

    /// Parse (accepts the 9-byte audio form too).
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        if b.len() < Self::SIZE || b[1] != descriptor::ENDPOINT {
            return None;
        }
        Some(Self {
            address: b[2],
            attributes: b[3],
            max_packet_size: u16::from_le_bytes([b[4], b[5]]),
            interval: b[6],
        })
    }

    /// Encode the 7-byte form.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let m = self.max_packet_size.to_le_bytes();
        [
            Self::SIZE as u8,
            descriptor::ENDPOINT,
            self.address,
            self.attributes,
            m[0],
            m[1],
            self.interval,
        ]
    }

    /// Endpoint number, 0..=15 (Linux `usb_endpoint_num`).
    #[inline]
    #[must_use]
    pub const fn number(&self) -> u8 {
        self.address & 0x0f
    }
    /// Direction IN (Linux `usb_endpoint_dir_in`).
    #[inline]
    #[must_use]
    pub const fn is_in(&self) -> bool {
        self.address & DIR_IN != 0
    }
    /// Transfer type.
    #[inline]
    #[must_use]
    pub const fn kind(&self) -> TransferKind {
        TransferKind::from_attributes(self.attributes)
    }
    /// Max packet size in bytes, bits 10:0 (Linux `usb_endpoint_maxp`).
    #[inline]
    #[must_use]
    pub const fn maxp(&self) -> u16 {
        self.max_packet_size & 0x7ff
    }
    /// Transactions per microframe for high-speed periodic endpoints:
    /// bits 12:11 plus one (Linux `usb_endpoint_maxp_mult`).
    #[inline]
    #[must_use]
    pub const fn maxp_mult(&self) -> u8 {
        (((self.max_packet_size >> 11) & 0x3) + 1) as u8
    }
    /// The xHCI Device Context Index of this endpoint (spec 4.5.1):
    /// `2 * number + (in ? 1 : 0)`, control endpoints count as IN.
    #[inline]
    #[must_use]
    pub const fn dci(&self) -> u8 {
        let is_in = self.is_in() || matches!(self.kind(), TransferKind::Control);
        self.number() * 2 + is_in as u8
    }
}

/// SuperSpeed Endpoint Companion descriptor (USB 3.2 9.6.7).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SsEndpointCompanion {
    /// bMaxBurst: packets per burst minus one.
    pub max_burst: u8,
    /// bmAttributes: Mult for isoch (bits 1:0), MaxStreams for bulk (bits 4:0).
    pub attributes: u8,
    /// wBytesPerInterval.
    pub bytes_per_interval: u16,
}

impl SsEndpointCompanion {
    /// bLength.
    pub const SIZE: usize = 6;

    /// Parse.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        if b.len() < Self::SIZE || b[1] != descriptor::SS_ENDPOINT_COMPANION {
            return None;
        }
        Some(Self {
            max_burst: b[2],
            attributes: b[3],
            bytes_per_interval: u16::from_le_bytes([b[4], b[5]]),
        })
    }

    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let bpi = self.bytes_per_interval.to_le_bytes();
        [
            Self::SIZE as u8,
            descriptor::SS_ENDPOINT_COMPANION,
            self.max_burst,
            self.attributes,
            bpi[0],
            bpi[1],
        ]
    }
}

/// Walk a descriptor blob (a configuration and everything under it),
/// yielding `(bDescriptorType, descriptor bytes)`. Stops at a descriptor
/// with a zero or truncated length.
#[derive(Debug, Clone)]
pub struct DescriptorIter<'a> {
    rest: &'a [u8],
}

impl<'a> DescriptorIter<'a> {
    /// Iterate over `blob`.
    #[inline]
    #[must_use]
    pub const fn new(blob: &'a [u8]) -> Self {
        Self { rest: blob }
    }
}

impl<'a> Iterator for DescriptorIter<'a> {
    type Item = (u8, &'a [u8]);

    fn next(&mut self) -> Option<Self::Item> {
        if self.rest.len() < 2 {
            return None;
        }
        let len = self.rest[0] as usize;
        if len < 2 || len > self.rest.len() {
            self.rest = &[];
            return None;
        }
        let (d, rest) = self.rest.split_at(len);
        self.rest = rest;
        Some((d[1], d))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn setup_roundtrip(a: u8, b: u8, v: u16, i: u16, l: u16) {
            let s = SetupPacket { request_type: a, request: b, value: v, index: i, length: l };
            prop_assert_eq!(SetupPacket::from_bytes(&s.to_bytes()), s);
        }

        #[test]
        fn device_descriptor_roundtrip(a in any::<(u16, u8, u8, u8, u8, u16)>(), b in any::<(u16, u16, u8, u8, u8, u8)>()) {
            let d = DeviceDescriptor { usb_version: a.0, class: a.1, sub_class: a.2, protocol: a.3, max_packet_size0: a.4, vendor_id: a.5, product_id: b.0, device_version: b.1, manufacturer: b.2, product: b.3, serial_number: b.4, num_configurations: b.5 };
            prop_assert_eq!(DeviceDescriptor::parse(&d.to_bytes()), Some(d));
            // The 8-byte prefix parses with the tail zeroed.
            let p = DeviceDescriptor::parse(&d.to_bytes()[..8]).unwrap();
            prop_assert_eq!(p.max_packet_size0, d.max_packet_size0);
            prop_assert_eq!(p.vendor_id, 0);
        }

        #[test]
        fn endpoint_descriptor_roundtrip(address: u8, attributes: u8, mps: u16, interval: u8) {
            let e = EndpointDescriptor { address, attributes, max_packet_size: mps, interval };
            prop_assert_eq!(EndpointDescriptor::parse(&e.to_bytes()), Some(e));
            let dci = e.dci();
            prop_assert!(dci <= 31);
            prop_assert_eq!(dci / 2, e.number());
            if e.kind() == TransferKind::Control { prop_assert_eq!(dci % 2, 1); } else { prop_assert_eq!(dci % 2 == 1, e.is_in()); }
        }

        #[test]
        fn config_and_interface_roundtrip(c in any::<(u16, u8, u8, u8, u8, u8)>(), i in any::<(u8, u8, u8, u8, u8, u8, u8)>()) {
            let s = SsEndpointCompanion { max_burst: i.0, attributes: i.1, bytes_per_interval: c.0 };
            prop_assert_eq!(SsEndpointCompanion::parse(&s.to_bytes()), Some(s));
            let c = ConfigDescriptor { total_length: c.0, num_interfaces: c.1, configuration_value: c.2, configuration: c.3, attributes: c.4, max_power: c.5 };
            prop_assert_eq!(ConfigDescriptor::parse(&c.to_bytes()), Some(c));
            let i = InterfaceDescriptor { interface_number: i.0, alternate_setting: i.1, num_endpoints: i.2, class: i.3, sub_class: i.4, protocol: i.5, interface: i.6 };
            prop_assert_eq!(InterfaceDescriptor::parse(&i.to_bytes()), Some(i));
        }
    }

    #[test]
    fn descriptor_walk() {
        let mut blob = [0u8; 9 + 9 + 7 + 7];
        blob[..9].copy_from_slice(
            &ConfigDescriptor {
                total_length: 32,
                num_interfaces: 1,
                configuration_value: 1,
                ..Default::default()
            }
            .to_bytes(),
        );
        blob[9..18].copy_from_slice(
            &InterfaceDescriptor {
                num_endpoints: 2,
                class: 0xff,
                ..Default::default()
            }
            .to_bytes(),
        );
        blob[18..25].copy_from_slice(
            &EndpointDescriptor {
                address: 0x81,
                attributes: 2,
                max_packet_size: 512,
                interval: 0,
            }
            .to_bytes(),
        );
        blob[25..32].copy_from_slice(
            &EndpointDescriptor {
                address: 0x01,
                attributes: 2,
                max_packet_size: 512,
                interval: 0,
            }
            .to_bytes(),
        );
        let types: heapless_vec::V<u8> = DescriptorIter::new(&blob).map(|(t, _)| t).collect();
        assert_eq!(types.0, [2, 4, 5, 5]);
        let eps: heapless_vec::V<u8> = DescriptorIter::new(&blob)
            .filter_map(|(_, d)| EndpointDescriptor::parse(d))
            .map(|e| e.dci())
            .collect();
        assert_eq!(eps.0, [3, 2]);
        assert_eq!(
            DeviceDescriptor {
                max_packet_size0: 9,
                ..Default::default()
            }
            .ep0_max_packet(true),
            512
        );
        assert_eq!(
            DeviceDescriptor {
                max_packet_size0: 64,
                ..Default::default()
            }
            .ep0_max_packet(false),
            64
        );
    }

    /// Tiny collect target so the test stays allocation-free in spirit.
    mod heapless_vec {
        pub(super) struct V<T>(pub(super) std::vec::Vec<T>);
        impl<T> FromIterator<T> for V<T> {
            fn from_iter<I: IntoIterator<Item = T>>(i: I) -> Self {
                V(i.into_iter().collect())
            }
        }
    }
}
