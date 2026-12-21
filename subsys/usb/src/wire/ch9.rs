//! USB chapter 9: the SETUP packet, standard requests and the standard
//! descriptors (`include/uapi/linux/usb/ch9.h`).

use hw::ByteSource;

/// `bmRequestType` direction bit: device to host (Linux `USB_DIR_IN`).
pub const DIR_IN: u8 = 0x80;
/// `bmRequestType` direction bit: host to device (`USB_DIR_OUT`).
pub const DIR_OUT: u8 = 0x00;
/// Request type: standard (`USB_TYPE_STANDARD`).
pub const TYPE_STANDARD: u8 = 0x00;
/// Request type: class (`USB_TYPE_CLASS`).
pub const TYPE_CLASS: u8 = 0x20;
/// Request type: vendor (`USB_TYPE_VENDOR`).
pub const TYPE_VENDOR: u8 = 0x40;
/// Request type mask (`USB_TYPE_MASK`).
pub const TYPE_MASK: u8 = 0x60;
/// Recipient: device (`USB_RECIP_DEVICE`).
pub const RECIP_DEVICE: u8 = 0x00;
/// Recipient: interface (`USB_RECIP_INTERFACE`).
pub const RECIP_INTERFACE: u8 = 0x01;
/// Recipient: endpoint (`USB_RECIP_ENDPOINT`).
pub const RECIP_ENDPOINT: u8 = 0x02;
/// Recipient: other (`USB_RECIP_OTHER`; hub ports).
pub const RECIP_OTHER: u8 = 0x03;
/// Recipient mask (`USB_RECIP_MASK`).
pub const RECIP_MASK: u8 = 0x1f;

/// Standard request codes (Linux `USB_REQ_*`).
pub mod request {
    /// GET_STATUS.
    pub const GET_STATUS: u8 = 0x00;
    /// CLEAR_FEATURE.
    pub const CLEAR_FEATURE: u8 = 0x01;
    /// SET_FEATURE.
    pub const SET_FEATURE: u8 = 0x03;
    /// SET_ADDRESS.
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
    /// SYNCH_FRAME.
    pub const SYNCH_FRAME: u8 = 0x0c;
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
    /// OTHER_SPEED_CONFIGURATION.
    pub const OTHER_SPEED_CONFIG: u8 = 0x07;
    /// INTERFACE_POWER.
    pub const INTERFACE_POWER: u8 = 0x08;
    /// OTG.
    pub const OTG: u8 = 0x09;
    /// DEBUG.
    pub const DEBUG: u8 = 0x0a;
    /// INTERFACE_ASSOCIATION.
    pub const INTERFACE_ASSOCIATION: u8 = 0x0b;
    /// BOS (USB 3).
    pub const BOS: u8 = 0x0f;
    /// DEVICE_CAPABILITY (inside a BOS set).
    pub const DEVICE_CAPABILITY: u8 = 0x10;
    /// eUSB2 isochronous endpoint companion.
    pub const EUSB2_ISOC_ENDPOINT_COMP: u8 = 0x12;
    /// Pipe usage (UAS, `USB_DT_PIPE_USAGE`).
    pub const PIPE_USAGE: u8 = 0x24;
    /// SUPERSPEED_USB_ENDPOINT_COMPANION (`USB_DT_SS_ENDPOINT_COMP`).
    pub const SS_ENDPOINT_COMPANION: u8 = 0x30;
    /// SUPERSPEEDPLUS_ISOCHRONOUS_ENDPOINT_COMPANION.
    pub const SSP_ISOC_ENDPOINT_COMP: u8 = 0x31;
    /// Class-specific interface descriptor (`USB_DT_CS_INTERFACE`).
    pub const CS_INTERFACE: u8 = 0x24;
    /// Class-specific endpoint descriptor (`USB_DT_CS_ENDPOINT`).
    pub const CS_ENDPOINT: u8 = 0x25;
    /// HID class descriptor (`HID_DT_HID`).
    pub const HID: u8 = 0x21;
    /// HID report descriptor (`HID_DT_REPORT`).
    pub const HID_REPORT: u8 = 0x22;
    /// Hub descriptor (`USB_DT_HUB`).
    pub const HUB: u8 = 0x29;
    /// SuperSpeed hub descriptor (`USB_DT_SS_HUB`).
    pub const SS_HUB: u8 = 0x2a;
}

/// Standard feature selectors (Linux `USB_DEVICE_*`, `USB_ENDPOINT_HALT`).
pub mod feature {
    /// ENDPOINT_HALT.
    pub const ENDPOINT_HALT: u16 = 0;
    /// DEVICE_REMOTE_WAKEUP.
    pub const DEVICE_REMOTE_WAKEUP: u16 = 1;
    /// TEST_MODE.
    pub const TEST_MODE: u16 = 2;
    /// U1_ENABLE (USB 3).
    pub const U1_ENABLE: u16 = 48;
    /// U2_ENABLE (USB 3).
    pub const U2_ENABLE: u16 = 49;
    /// LTM_ENABLE (USB 3).
    pub const LTM_ENABLE: u16 = 50;
}

/// Device class codes a core driver looks at (Linux `USB_CLASS_*`).
pub mod class {
    /// Per-interface class (`USB_CLASS_PER_INTERFACE`).
    pub const PER_INTERFACE: u8 = 0;
    /// Communications (`USB_CLASS_COMM`).
    pub const COMM: u8 = 2;
    /// HID (`USB_CLASS_HID`).
    pub const HID: u8 = 3;
    /// Mass storage (`USB_CLASS_MASS_STORAGE`).
    pub const MASS_STORAGE: u8 = 8;
    /// Hub (`USB_CLASS_HUB`).
    pub const HUB: u8 = 9;
    /// CDC data (`USB_CLASS_CDC_DATA`).
    pub const CDC_DATA: u8 = 0x0a;
    /// Vendor specific (`USB_CLASS_VENDOR_SPEC`).
    pub const VENDOR_SPEC: u8 = 0xff;
}

/// GET_STATUS device bits (Linux `USB_DEVICE_SELF_POWERED`, `USB_DEVICE_REMOTE_WAKEUP`).
pub mod device_status {
    /// Self powered (bit 0).
    pub const SELF_POWERED: u16 = 1 << 0;
    /// Remote wakeup enabled (bit 1).
    pub const REMOTE_WAKEUP: u16 = 1 << 1;
}

/// Device speed (Linux `enum usb_device_speed`), ordered as Linux compares
/// them (`udev->speed >= USB_SPEED_SUPER`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Speed {
    /// Low speed, 1.5 Mb/s.
    Low,
    /// Full speed, 12 Mb/s.
    Full,
    /// High speed, 480 Mb/s.
    High,
    /// SuperSpeed, 5 Gb/s.
    Super,
    /// SuperSpeedPlus, 10 Gb/s and up.
    SuperPlus,
}

impl Speed {
    /// Is this a USB 3 speed?
    #[inline]
    #[must_use]
    pub const fn is_superspeed(self) -> bool {
        matches!(self, Self::Super | Self::SuperPlus)
    }
    /// The endpoint-0 max packet the core assumes before it has read the
    /// device descriptor (`hub_port_init`: 512 / 64 / 64 (guess) / 8).
    #[inline]
    #[must_use]
    pub const fn ep0_initial_max_packet(self) -> u16 {
        match self {
            Self::Super | Self::SuperPlus => 512,
            Self::High | Self::Full => 64,
            Self::Low => 8,
        }
    }
    /// Linux `usb_speed_string`.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Low => "low-speed",
            Self::Full => "full-speed",
            Self::High => "high-speed",
            Self::Super => "super-speed",
            Self::SuperPlus => "super-speed-plus",
        }
    }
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
    /// The recipient bits.
    #[inline]
    #[must_use]
    pub const fn recipient(self) -> u8 {
        self.request_type & RECIP_MASK
    }
    /// The type bits.
    #[inline]
    #[must_use]
    pub const fn kind(self) -> u8 {
        self.request_type & TYPE_MASK
    }

    /// A request with every field spelled out.
    #[inline]
    #[must_use]
    pub const fn new(request_type: u8, request: u8, value: u16, index: u16, length: u16) -> Self {
        Self {
            request_type,
            request,
            value,
            index,
            length,
        }
    }

    /// GET_DESCRIPTOR(type, index) with `length` bytes requested; `lang_id`
    /// is the string descriptor language (0 otherwise) (`usb_get_descriptor`).
    #[inline]
    #[must_use]
    pub const fn get_descriptor(desc_type: u8, index: u8, lang_id: u16, length: u16) -> Self {
        Self::new(
            DIR_IN | TYPE_STANDARD | RECIP_DEVICE,
            request::GET_DESCRIPTOR,
            ((desc_type as u16) << 8) | index as u16,
            lang_id,
            length,
        )
    }
    /// GET_DESCRIPTOR to an interface recipient (HID report descriptors,
    /// `hid_get_class_descriptor`).
    #[inline]
    #[must_use]
    pub const fn get_interface_descriptor(desc_type: u8, interface: u8, length: u16) -> Self {
        Self::new(
            DIR_IN | TYPE_STANDARD | RECIP_INTERFACE,
            request::GET_DESCRIPTOR,
            (desc_type as u16) << 8,
            interface as u16,
            length,
        )
    }
    /// SET_ADDRESS(address) (`hub_set_address` on non-xHCI hosts).
    #[inline]
    #[must_use]
    pub const fn set_address(address: u8) -> Self {
        Self::new(
            DIR_OUT | TYPE_STANDARD | RECIP_DEVICE,
            request::SET_ADDRESS,
            address as u16,
            0,
            0,
        )
    }
    /// SET_CONFIGURATION(value) (`usb_set_configuration`).
    #[inline]
    #[must_use]
    pub const fn set_configuration(value: u8) -> Self {
        Self::new(
            DIR_OUT | TYPE_STANDARD | RECIP_DEVICE,
            request::SET_CONFIGURATION,
            value as u16,
            0,
            0,
        )
    }
    /// GET_CONFIGURATION (1 byte).
    #[inline]
    #[must_use]
    pub const fn get_configuration() -> Self {
        Self::new(
            DIR_IN | TYPE_STANDARD | RECIP_DEVICE,
            request::GET_CONFIGURATION,
            0,
            0,
            1,
        )
    }
    /// SET_INTERFACE(interface, alternate) (`usb_set_interface`).
    #[inline]
    #[must_use]
    pub const fn set_interface(interface: u8, alternate: u8) -> Self {
        Self::new(
            DIR_OUT | TYPE_STANDARD | RECIP_INTERFACE,
            request::SET_INTERFACE,
            alternate as u16,
            interface as u16,
            0,
        )
    }
    /// GET_INTERFACE(interface) (1 byte).
    #[inline]
    #[must_use]
    pub const fn get_interface(interface: u8) -> Self {
        Self::new(
            DIR_IN | TYPE_STANDARD | RECIP_INTERFACE,
            request::GET_INTERFACE,
            0,
            interface as u16,
            1,
        )
    }
    /// CLEAR_FEATURE(ENDPOINT_HALT) for endpoint `address` (with direction
    /// bit) (`usb_clear_halt`).
    #[inline]
    #[must_use]
    pub const fn clear_endpoint_halt(address: u8) -> Self {
        Self::new(
            DIR_OUT | TYPE_STANDARD | RECIP_ENDPOINT,
            request::CLEAR_FEATURE,
            feature::ENDPOINT_HALT,
            address as u16,
            0,
        )
    }
    /// SET_FEATURE(selector) on the device.
    #[inline]
    #[must_use]
    pub const fn set_device_feature(selector: u16) -> Self {
        Self::new(
            DIR_OUT | TYPE_STANDARD | RECIP_DEVICE,
            request::SET_FEATURE,
            selector,
            0,
            0,
        )
    }
    /// CLEAR_FEATURE(selector) on the device.
    #[inline]
    #[must_use]
    pub const fn clear_device_feature(selector: u16) -> Self {
        Self::new(
            DIR_OUT | TYPE_STANDARD | RECIP_DEVICE,
            request::CLEAR_FEATURE,
            selector,
            0,
            0,
        )
    }
    /// GET_STATUS for the device (2 bytes; `usb_get_std_status`).
    #[inline]
    #[must_use]
    pub const fn get_device_status() -> Self {
        Self::new(
            DIR_IN | TYPE_STANDARD | RECIP_DEVICE,
            request::GET_STATUS,
            0,
            0,
            2,
        )
    }
    /// GET_STATUS for an endpoint (2 bytes; bit 0 is Halt).
    #[inline]
    #[must_use]
    pub const fn get_endpoint_status(address: u8) -> Self {
        Self::new(
            DIR_IN | TYPE_STANDARD | RECIP_ENDPOINT,
            request::GET_STATUS,
            0,
            address as u16,
            2,
        )
    }
    /// SET_SEL (USB 3.2 9.4.12): the 6-byte `usb_set_sel_req` follows in
    /// the data stage (`usb_req_set_sel`).
    #[inline]
    #[must_use]
    pub const fn set_sel() -> Self {
        Self::new(
            DIR_OUT | TYPE_STANDARD | RECIP_DEVICE,
            request::SET_SEL,
            0,
            0,
            6,
        )
    }
    /// SET_ISOCH_DELAY(delay_ns) (USB 3.2 9.4.11; `usb_set_isoch_delay`).
    #[inline]
    #[must_use]
    pub const fn set_isoch_delay(delay_ns: u16) -> Self {
        Self::new(
            DIR_OUT | TYPE_STANDARD | RECIP_DEVICE,
            request::SET_ISOCH_DELAY,
            delay_ns,
            0,
            0,
        )
    }
}

/// Device descriptor (USB 2.0 9.6.1; Linux `struct usb_device_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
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
    /// bytes are zero. `None` if the type byte is not DEVICE.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < 8 || b.u8_at(1) != descriptor::DEVICE {
            return None;
        }
        let at = |i: usize| if i < b.len() { b.u8_at(i) } else { 0 };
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

    /// The endpoint 0 max packet size in bytes `bMaxPacketSize0` encodes
    /// (`hub_port_init`: logarithmic for SuperSpeed or greater, `0` when
    /// the exponent is above 16, i.e. "Invalid").
    #[inline]
    #[must_use]
    pub fn ep0_max_packet(&self, speed: Speed) -> u16 {
        ep0_max_packet(self.max_packet_size0, speed)
    }
}

/// `bMaxPacketSize0` to bytes for a device at `speed` (`hub_port_init`:
/// `i = maxp0`, or `1 << maxp0` for SuperSpeed, else 0 = invalid).
///
/// Deviation: Linux accepts `maxp0 == 16` and stores 65536 in the 16-bit
/// `wMaxPacketSize`, which truncates to 0; here 16 is invalid like 17..=255.
#[inline]
#[must_use]
pub const fn ep0_max_packet(raw: u8, speed: Speed) -> u16 {
    if speed.is_superspeed() {
        if raw <= 15 { 1u16 << raw } else { 0 }
    } else {
        raw as u16
    }
}

/// Is `maxp` a value `hub_port_init` accepts for endpoint 0 at `speed`?
/// Full and high speed: 8, 16, 32 or 64; SuperSpeed: anything non-zero;
/// low speed: 8.
#[inline]
#[must_use]
pub const fn ep0_max_packet_valid(maxp: u16, speed: Speed) -> bool {
    match speed {
        Speed::Full | Speed::High => matches!(maxp, 8 | 16 | 32 | 64),
        Speed::Super | Speed::SuperPlus => maxp > 0,
        Speed::Low => maxp == 8,
    }
}

/// Configuration descriptor header (USB 2.0 9.6.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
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
    /// bmAttributes: self powered (`USB_CONFIG_ATT_SELFPOWER`).
    pub const ATT_SELFPOWER: u8 = 1 << 6;
    /// bmAttributes: remote wakeup (`USB_CONFIG_ATT_WAKEUP`).
    pub const ATT_WAKEUP: u8 = 1 << 5;

    /// Parse the 9-byte header.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < Self::SIZE || b.u8_at(1) != descriptor::CONFIG {
            return None;
        }
        Some(Self {
            total_length: b.u16_at(2),
            num_interfaces: b.u8_at(4),
            configuration_value: b.u8_at(5),
            configuration: b.u8_at(6),
            attributes: b.u8_at(7),
            max_power: b.u8_at(8),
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

    /// Current draw in mA (`usb_get_max_power`: bMaxPower × 2, × 8 at
    /// SuperSpeed).
    #[inline]
    #[must_use]
    pub const fn max_power_ma(&self, speed: Speed) -> u16 {
        let unit = if speed.is_superspeed() { 8 } else { 2 };
        self.max_power as u16 * unit
    }
    /// Self powered (`USB_CONFIG_ATT_SELFPOWER`).
    #[inline]
    #[must_use]
    pub const fn self_powered(&self) -> bool {
        self.attributes & Self::ATT_SELFPOWER != 0
    }
}

/// Interface descriptor (USB 2.0 9.6.5).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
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
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < Self::SIZE || b.u8_at(1) != descriptor::INTERFACE {
            return None;
        }
        Some(Self {
            interface_number: b.u8_at(2),
            alternate_setting: b.u8_at(3),
            num_endpoints: b.u8_at(4),
            class: b.u8_at(5),
            sub_class: b.u8_at(6),
            protocol: b.u8_at(7),
            interface: b.u8_at(8),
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

/// Interface Association descriptor (USB 3.2 9.6.4; Linux
/// `struct usb_interface_assoc_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct InterfaceAssociation {
    /// bFirstInterface.
    pub first_interface: u8,
    /// bInterfaceCount.
    pub interface_count: u8,
    /// bFunctionClass.
    pub function_class: u8,
    /// bFunctionSubClass.
    pub function_sub_class: u8,
    /// bFunctionProtocol.
    pub function_protocol: u8,
    /// iFunction.
    pub function: u8,
}

impl InterfaceAssociation {
    /// bLength (`USB_DT_INTERFACE_ASSOCIATION_SIZE`).
    pub const SIZE: usize = 8;

    /// Parse.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < Self::SIZE || b.u8_at(1) != descriptor::INTERFACE_ASSOCIATION {
            return None;
        }
        Some(Self {
            first_interface: b.u8_at(2),
            interface_count: b.u8_at(3),
            function_class: b.u8_at(4),
            function_sub_class: b.u8_at(5),
            function_protocol: b.u8_at(6),
            function: b.u8_at(7),
        })
    }
    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        [
            Self::SIZE as u8,
            descriptor::INTERFACE_ASSOCIATION,
            self.first_interface,
            self.interface_count,
            self.function_class,
            self.function_sub_class,
            self.function_protocol,
            self.function,
        ]
    }
    /// Does this association cover interface `n` (`find_iad`)?
    #[inline]
    #[must_use]
    pub const fn covers(&self, n: u8) -> bool {
        n >= self.first_interface
            && (n as u16) < self.first_interface as u16 + self.interface_count as u16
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
    /// Is it periodic (interrupt or isochronous)?
    #[inline]
    #[must_use]
    pub const fn is_periodic(self) -> bool {
        matches!(self, Self::Isochronous | Self::Interrupt)
    }
}

/// Endpoint descriptor (USB 2.0 9.6.6; Linux `struct usb_endpoint_descriptor`,
/// 7-byte form; the 9-byte audio form parses too).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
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
    /// bLength of the standard form (`USB_DT_ENDPOINT_SIZE`).
    pub const SIZE: usize = 7;
    /// bLength of the audio form (`USB_DT_ENDPOINT_AUDIO_SIZE`).
    pub const AUDIO_SIZE: usize = 9;

    /// Gadget bulk endpoint with the largest standard packet size at
    /// this speed. Use the full address, including the direction bit.
    /// Low speed has no bulk transfers. Endpoint zero is reserved for
    /// control. Linux f_qdss.c and f_etr_miu.c descriptor tables.
    #[must_use]
    pub const fn bulk(speed: Speed, address: u8) -> Option<Self> {
        if !matches!(address & !DIR_IN, 1..=15) {
            return None;
        }
        let max_packet_size = match speed {
            Speed::Low => return None,
            Speed::Full => 64,
            Speed::High => 512,
            Speed::Super | Speed::SuperPlus => 1024,
        };
        Some(Self {
            address,
            attributes: TransferKind::Bulk as u8,
            max_packet_size,
            interval: 0,
        })
    }

    /// Parse (needs 7 bytes; the type byte must be ENDPOINT).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < Self::SIZE || b.u8_at(1) != descriptor::ENDPOINT {
            return None;
        }
        Some(Self {
            address: b.u8_at(2),
            attributes: b.u8_at(3),
            max_packet_size: b.u16_at(4),
            interval: b.u8_at(6),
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
    /// Transfer type (`usb_endpoint_type`).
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
    /// `usb_endpoint_is_int_in`.
    #[inline]
    #[must_use]
    pub const fn is_int_in(&self) -> bool {
        self.is_in() && matches!(self.kind(), TransferKind::Interrupt)
    }
    /// `usb_endpoint_is_bulk_in` / `usb_endpoint_is_bulk_out`.
    #[inline]
    #[must_use]
    pub const fn is_bulk(&self) -> bool {
        matches!(self.kind(), TransferKind::Bulk)
    }
}

/// SuperSpeed Endpoint Companion descriptor (USB 3.2 9.6.7; Linux
/// `struct usb_ss_ep_comp_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct SsEndpointCompanion {
    /// bMaxBurst: packets per burst minus one.
    pub max_burst: u8,
    /// bmAttributes: Mult for isoch (bits 1:0), MaxStreams for bulk (bits 4:0).
    pub attributes: u8,
    /// wBytesPerInterval.
    pub bytes_per_interval: u16,
}

impl SsEndpointCompanion {
    /// bLength (`USB_DT_SS_EP_COMP_SIZE`).
    pub const SIZE: usize = 6;

    /// Parse.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < Self::SIZE || b.u8_at(1) != descriptor::SS_ENDPOINT_COMPANION {
            return None;
        }
        Some(Self {
            max_burst: b.u8_at(2),
            attributes: b.u8_at(3),
            bytes_per_interval: b.u16_at(4),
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
    /// Bulk streams supported: `2^MaxStreams`, 0 when none (Linux
    /// `usb_ss_max_streams`).
    #[inline]
    #[must_use]
    pub const fn max_streams(&self) -> u32 {
        let s = self.attributes & 0x1f;
        if s == 0 { 0 } else { 1u32 << s }
    }
    /// Isoch Mult + 1 (`USB_SS_MULT`).
    #[inline]
    #[must_use]
    pub const fn ss_mult(&self) -> u8 {
        1 + (self.attributes & 0x3)
    }
    /// SuperSpeedPlus isoch companion follows (`USB_SS_SSP_ISOC_COMP`).
    #[inline]
    #[must_use]
    pub const fn ssp_isoc_comp(&self) -> bool {
        self.attributes & (1 << 7) != 0
    }
}

/// Linux `usb_endpoint_max_periodic_payload`: the bytes a periodic
/// (isochronous or interrupt) endpoint moves per service interval: the
/// companion's wBytesPerInterval at SuperSpeed, `maxp * mult` at high
/// speed, `maxp` otherwise. What class drivers size isochronous packets
/// and choose altsettings by (UVC, USB audio).
#[inline]
#[must_use]
pub const fn max_periodic_payload(
    speed: Speed,
    desc: &EndpointDescriptor,
    companion: Option<SsEndpointCompanion>,
) -> u32 {
    match speed {
        Speed::Super | Speed::SuperPlus => match companion {
            Some(c) => c.bytes_per_interval as u32,
            None => desc.maxp() as u32,
        },
        Speed::High => desc.maxp() as u32 * desc.maxp_mult() as u32,
        _ => desc.maxp() as u32,
    }
}

/// Walk a descriptor blob in memory, yielding `(bDescriptorType, descriptor
/// bytes)`. Stops at a descriptor with a zero or truncated length.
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

/// One descriptor header found by [`DescriptorHeaders`]: where the
/// descriptor starts, its `bLength` and its `bDescriptorType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DescriptorHeader {
    /// Offset of `bLength` in the source.
    pub offset: usize,
    /// `bLength`: at least 2, and the descriptor fits the walked range.
    pub len: u8,
    /// `bDescriptorType`.
    pub kind: u8,
}

impl DescriptorHeader {
    /// The descriptor's bytes as a range of the source.
    #[inline]
    #[must_use]
    pub const fn range(&self) -> core::ops::Range<usize> {
        self.offset..self.offset + self.len as usize
    }
    /// Byte `i` of the descriptor (`0` is `bLength`), or 0 past its end.
    #[inline]
    #[must_use]
    pub fn byte<B: ByteSource + ?Sized>(&self, src: &B, i: usize) -> u8 {
        if i < usize::from(self.len) && self.offset + i < src.len() {
            src.u8_at(self.offset + i)
        } else {
            0
        }
    }
    /// The class-specific subtype (byte 2) of a `CS_*` descriptor, or 0
    /// when the descriptor has no third byte.
    #[inline]
    #[must_use]
    pub fn subtype<B: ByteSource + ?Sized>(&self, src: &B) -> u8 {
        self.byte(src, 2)
    }
}

/// Walk the descriptor headers of a blob behind a [`ByteSource`] (a DMA
/// buffer the device filled, a configuration's raw bytes, a slice) with
/// Linux's tolerant rules. The one walk every class driver needs for its
/// class-specific descriptors (`extra` ranges): UAS pipe usage, CDC
/// functional descriptors, UAC entities, HID.
///
/// * Default (Linux `usb_parse_configuration`'s pre-scan, `__usb_get_extra_descriptor`,
///   `snd_usb_find_desc`): yields every descriptor whose `bLength` is at
///   least 2 and fits the range; stops at the first that does not
///   ("skipping remainder"). Any input terminates: each step consumes at
///   least two bytes.
/// * [`skipping_zero_bytes`](Self::skipping_zero_bytes) (Linux
///   `cdc_parse_cdc_header`): a zero `bLength` is a garbage byte, skipped
///   one at a time and counted; a descriptor shorter than `min_len` or
///   running past the range still stops the walk.
///
/// [`stopped_early`](Self::stopped_early) says whether bytes were left
/// unwalked (Linux's "invalid descriptor length" warnings).
#[derive(Debug, Clone)]
pub struct DescriptorHeaders<'a, B: ?Sized> {
    src: &'a B,
    pos: usize,
    end: usize,
    min_len: u8,
    skip_zero: bool,
    garbage: u16,
    stopped: bool,
}

impl<'a, B: ByteSource + ?Sized> DescriptorHeaders<'a, B> {
    /// Headers in `src[start..end]` (`end` clamped to the source length).
    #[must_use]
    pub fn new(src: &'a B, start: usize, end: usize) -> Self {
        Self {
            src,
            pos: start,
            end: end.min(src.len()),
            min_len: 2,
            skip_zero: false,
            garbage: 0,
            stopped: false,
        }
    }
    /// Headers in `src[range]`.
    #[must_use]
    pub fn in_range(src: &'a B, range: core::ops::Range<usize>) -> Self {
        Self::new(src, range.start, range.end)
    }
    /// `cdc_parse_cdc_header`'s rules: skip zero bytes one at a time
    /// (counted in [`garbage`](Self::garbage)) and stop at a descriptor
    /// shorter than `min_len` (CDC: 3) or running past the range.
    #[must_use]
    pub const fn skipping_zero_bytes(self, min_len: u8) -> Self {
        Self {
            skip_zero: true,
            min_len: if min_len < 2 { 2 } else { min_len },
            ..self
        }
    }
    /// The first remaining descriptor of type `kind` (Linux
    /// `snd_usb_find_desc`, `__usb_get_extra_descriptor`).
    pub fn find_kind(&mut self, kind: u8) -> Option<DescriptorHeader> {
        Iterator::find(self, |h| h.kind == kind)
    }
    /// Where the walk is (the next descriptor's offset, or where it
    /// stopped).
    #[inline]
    #[must_use]
    pub const fn position(&self) -> usize {
        self.pos
    }
    /// Zero bytes skipped so far (only with
    /// [`skipping_zero_bytes`](Self::skipping_zero_bytes)).
    #[inline]
    #[must_use]
    pub const fn garbage(&self) -> u16 {
        self.garbage
    }
    /// The walk stopped at a malformed descriptor with bytes left over.
    #[inline]
    #[must_use]
    pub const fn stopped_early(&self) -> bool {
        self.stopped
    }
}

impl<B: ByteSource + ?Sized> Iterator for DescriptorHeaders<'_, B> {
    type Item = DescriptorHeader;

    fn next(&mut self) -> Option<DescriptorHeader> {
        loop {
            if self.pos >= self.end {
                return None;
            }
            let len = self.src.u8_at(self.pos);
            if len == 0 && self.skip_zero {
                self.garbage = self.garbage.saturating_add(1);
                self.pos += 1;
                continue;
            }
            if self.pos + 2 > self.end
                || len < self.min_len
                || self.pos + usize::from(len) > self.end
            {
                self.stopped = true;
                self.pos = self.end;
                return None;
            }
            let h = DescriptorHeader {
                offset: self.pos,
                len,
                kind: self.src.u8_at(self.pos + 1),
            };
            self.pos += usize::from(len);
            return Some(h);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    proptest! {
        #[test]
        fn setup_roundtrip(a: u8, b: u8, v: u16, i: u16, l: u16) {
            let s = SetupPacket::new(a, b, v, i, l);
            prop_assert_eq!(SetupPacket::from_bytes(&s.to_bytes()), s);
            prop_assert_eq!(s.is_in(), a & 0x80 != 0);
        }

        #[test]
        fn device_descriptor_roundtrip(a in any::<(u16, u8, u8, u8, u8, u16)>(), b in any::<(u16, u16, u8, u8, u8, u8)>()) {
            let d = DeviceDescriptor { usb_version: a.0, class: a.1, sub_class: a.2, protocol: a.3, max_packet_size0: a.4, vendor_id: a.5, product_id: b.0, device_version: b.1, manufacturer: b.2, product: b.3, serial_number: b.4, num_configurations: b.5 };
            prop_assert_eq!(DeviceDescriptor::parse(&d.to_bytes()), Some(d));
            let p = DeviceDescriptor::parse(&d.to_bytes()[..8]).unwrap();
            prop_assert_eq!(p.max_packet_size0, d.max_packet_size0);
            prop_assert_eq!(p.vendor_id, 0);
            prop_assert_eq!(d.ep0_max_packet(Speed::High), u16::from(a.4));
            let ss = d.ep0_max_packet(Speed::Super);
            if a.4 <= 15 { prop_assert_eq!(ss, 1u16 << a.4); } else { prop_assert_eq!(ss, 0); }
        }

        #[test]
        fn endpoint_descriptor_roundtrip(address: u8, attributes: u8, mps: u16, interval: u8) {
            let e = EndpointDescriptor { address, attributes, max_packet_size: mps, interval };
            prop_assert_eq!(EndpointDescriptor::parse(&e.to_bytes()), Some(e));
            prop_assert_eq!(e.maxp(), mps & 0x7ff);
            prop_assert!(e.maxp_mult() >= 1 && e.maxp_mult() <= 4);
            prop_assert_eq!(e.number(), address & 0xf);
        }

        /// `usb_endpoint_max_periodic_payload` per speed.
        #[test]
        fn max_periodic_payload_per_speed(mps: u16, bpi: u16) {
            let e = EndpointDescriptor { address: 0x81, attributes: 5, max_packet_size: mps, interval: 1 };
            let c = SsEndpointCompanion { max_burst: 0, attributes: 0, bytes_per_interval: bpi };
            let maxp = u32::from(mps & 0x7ff);
            prop_assert_eq!(max_periodic_payload(Speed::Full, &e, Some(c)), maxp);
            prop_assert_eq!(max_periodic_payload(Speed::High, &e, None), maxp * (u32::from(mps >> 11 & 3) + 1));
            prop_assert_eq!(max_periodic_payload(Speed::Super, &e, Some(c)), u32::from(bpi));
            prop_assert_eq!(max_periodic_payload(Speed::SuperPlus, &e, None), maxp);
        }

        #[test]
        fn config_interface_iad_companion_roundtrip(c in any::<(u16, u8, u8, u8, u8, u8)>(), i in any::<(u8, u8, u8, u8, u8, u8, u8)>()) {
            let s = SsEndpointCompanion { max_burst: i.0, attributes: i.1, bytes_per_interval: c.0 };
            prop_assert_eq!(SsEndpointCompanion::parse(&s.to_bytes()), Some(s));
            let c2 = ConfigDescriptor { total_length: c.0, num_interfaces: c.1, configuration_value: c.2, configuration: c.3, attributes: c.4, max_power: c.5 };
            prop_assert_eq!(ConfigDescriptor::parse(&c2.to_bytes()), Some(c2));
            prop_assert_eq!(c2.max_power_ma(Speed::Super), u16::from(c.5) * 8);
            let d = InterfaceDescriptor { interface_number: i.0, alternate_setting: i.1, num_endpoints: i.2, class: i.3, sub_class: i.4, protocol: i.5, interface: i.6 };
            prop_assert_eq!(InterfaceDescriptor::parse(&d.to_bytes()), Some(d));
            let a = InterfaceAssociation { first_interface: i.0, interface_count: i.1, function_class: i.2, function_sub_class: i.3, function_protocol: i.4, function: i.5 };
            prop_assert_eq!(InterfaceAssociation::parse(&a.to_bytes()), Some(a));
            prop_assert_eq!(a.covers(i.0), i.1 > 0);
        }

        /// The two walkers agree on every blob and never run past it.
        #[test]
        fn walkers_agree(blob in prop::collection::vec(any::<u8>(), 0..64)) {
            let a: Vec<(usize, u8, u8)> = DescriptorHeaders::new(&blob[..], 0, blob.len()).map(|h| (h.offset, h.kind, h.len)).collect();
            let mut off = 0;
            let b: Vec<(usize, u8, u8)> = DescriptorIter::new(&blob).map(|(t, d)| { let o = off; off += d.len(); (o, t, d.len() as u8) }).collect();
            prop_assert_eq!(a, b);
        }

        /// The CDC mode against a direct transcription of
        /// `cdc_parse_cdc_header`'s loop, over arbitrary ranges.
        #[test]
        fn skipping_walk_matches_cdc_loop(blob in prop::collection::vec(any::<u8>(), 0..64), a in 0usize..70, b in 0usize..70, min in 0u8..5) {
            let (start, end) = (a.min(b), a.max(b));
            let mut w = DescriptorHeaders::new(&blob[..], start, end).skipping_zero_bytes(min);
            let got: Vec<DescriptorHeader> = w.by_ref().collect();
            let (mut want, mut garbage, mut at) = (Vec::new(), 0u16, start);
            let end = end.min(blob.len());
            let min = min.max(2);
            while at < end {
                let l = blob[at];
                if l == 0 { garbage += 1; at += 1; continue; }
                if end - at < 2 || l < min || at + usize::from(l) > end { break; }
                want.push(DescriptorHeader { offset: at, len: l, kind: blob[at + 1] });
                at += usize::from(l);
            }
            prop_assert_eq!(&got, &want);
            prop_assert_eq!(w.garbage(), garbage);
            for h in &got { prop_assert!(h.range().end <= end && h.len >= min); }
        }
    }

    #[test]
    fn request_shapes() {
        assert_eq!(
            SetupPacket::get_descriptor(descriptor::DEVICE, 0, 0, 8).to_bytes(),
            [0x80, 0x06, 0x00, 0x01, 0, 0, 8, 0]
        );
        assert_eq!(
            SetupPacket::set_configuration(1).to_bytes(),
            [0x00, 0x09, 1, 0, 0, 0, 0, 0]
        );
        assert_eq!(
            SetupPacket::clear_endpoint_halt(0x81).to_bytes(),
            [0x02, 0x01, 0, 0, 0x81, 0, 0, 0]
        );
        assert_eq!(SetupPacket::set_sel().length, 6);
        assert_eq!(SetupPacket::set_isoch_delay(40).value, 40);
        assert_eq!(
            SetupPacket::get_interface_descriptor(descriptor::HID_REPORT, 2, 65).to_bytes(),
            [0x81, 0x06, 0x00, 0x22, 2, 0, 65, 0]
        );
        assert!(ep0_max_packet_valid(64, Speed::Full));
        assert!(!ep0_max_packet_valid(24, Speed::High));
        assert!(ep0_max_packet_valid(512, Speed::Super));
        assert!(!ep0_max_packet_valid(0, Speed::SuperPlus));
        assert!(Speed::Super > Speed::High);
        assert_eq!(Speed::Full.ep0_initial_max_packet(), 64);
    }
}
