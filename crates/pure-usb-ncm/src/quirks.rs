//! Linux's device table (`cdc_devs[]` in `drivers/net/usb/cdc_ncm.c`) and
//! the flags it selects: the `usbnet` `driver_info` flags
//! (`include/linux/usb/usbnet.h`) and the CDC-NCM driver flags
//! (`include/linux/usb/cdc_ncm.h`), bit-compatible with Linux.

use pure_hw::flags;
use pure_usb::wire::ch9::{InterfaceDescriptor, class::COMM};

use crate::wire::cdc::class::{PROTO_NONE, SUBCLASS_NCM};

flags! {
    /// `struct driver_info` flags (`FLAG_*` in `usbnet.h`) that matter
    /// to an NCM function.
    pub struct InfoFlags(u32) {
        /// The device cannot SET_INTERFACE (usbnet's own endpoint lookup).
        NO_SETINT = 4, "FLAG_NO_SETINT";
        /// Ethernet framing ("eth%d").
        ETHER = 5, "FLAG_ETHER";
        /// The hardware needs a ZLP after a transfer that is a multiple
        /// of the max packet size (`URB_ZERO_PACKET`).
        SEND_ZLP = 9, "FLAG_SEND_ZLP";
        /// A mobile broadband function ("wwan%d").
        WWAN = 10, "FLAG_WWAN";
        /// Carrier comes from the notification endpoint.
        LINK_INTR = 11, "FLAG_LINK_INTR";
        /// Point-to-point ("usb%d").
        POINTTOPOINT = 12, "FLAG_POINTTOPOINT";
        /// `rx_fixup` returns several frames per transfer.
        MULTI_PACKET = 13, "FLAG_MULTI_PACKET";
        /// No ARP.
        NOARP = 15, "FLAG_NOARP";
    }
}

flags! {
    /// CDC-NCM driver flags (`CDC_NCM_FLAG_*`, `CDC_MBIM_FLAG_*`).
    pub struct NcmFlags(u32) {
        /// Put the NDP after the datagrams.
        NDP_TO_END = 1, "CDC_NCM_FLAG_NDP_TO_END";
        /// Do not toggle the data interface's altsetting at bind.
        AVOID_ALTSETTING_TOGGLE = 2, "CDC_MBIM_FLAG_AVOID_ALTSETTING_TOGGLE";
        /// Ask for NTB32 when the device has it.
        PREFER_NTB32 = 3, "CDC_NCM_FLAG_PREFER_NTB32";
    }
}

/// How the packet filter is set when the receive mode changes
/// (`driver_info.set_rx_mode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FilterPolicy {
    /// `cdc_ncm_update_filter`: only when the NCM descriptor announces
    /// `USB_CDC_NCM_NCAP_ETH_FILTER`.
    IfSupported,
    /// `usbnet_cdc_update_filter`: always.
    Always,
}

/// A `struct driver_info` as data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DriverInfo {
    /// `description`.
    pub description: &'static str,
    /// `flags`.
    pub flags: InfoFlags,
    /// `set_rx_mode`.
    pub filter: FilterPolicy,
}

const BASE: InfoFlags =
    InfoFlags(InfoFlags::POINTTOPOINT.0 | InfoFlags::NO_SETINT.0 | InfoFlags::MULTI_PACKET.0);

/// `cdc_ncm_info`.
pub const CDC_NCM_INFO: DriverInfo = DriverInfo {
    description: "CDC NCM (NO ZLP)",
    flags: InfoFlags(BASE.0 | InfoFlags::LINK_INTR.0 | InfoFlags::ETHER.0),
    filter: FilterPolicy::IfSupported,
};
/// `cdc_ncm_zlp_info`.
pub const CDC_NCM_ZLP_INFO: DriverInfo = DriverInfo {
    description: "CDC NCM (SEND ZLP)",
    flags: InfoFlags(BASE.0 | InfoFlags::LINK_INTR.0 | InfoFlags::ETHER.0 | InfoFlags::SEND_ZLP.0),
    filter: FilterPolicy::IfSupported,
};
/// `apple_tethering_interface_info`.
pub const APPLE_TETHERING_INFO: DriverInfo = DriverInfo {
    description: "CDC NCM (Apple Tethering)",
    flags: InfoFlags(BASE.0 | InfoFlags::LINK_INTR.0 | InfoFlags::ETHER.0 | InfoFlags::SEND_ZLP.0),
    filter: FilterPolicy::Always,
};
/// `apple_private_interface_info` (no `FLAG_LINK_INTR`).
pub const APPLE_PRIVATE_INFO: DriverInfo = DriverInfo {
    description: "CDC NCM (Apple Private)",
    flags: InfoFlags(BASE.0 | InfoFlags::ETHER.0 | InfoFlags::SEND_ZLP.0),
    filter: FilterPolicy::Always,
};
/// `wwan_info`.
pub const WWAN_INFO: DriverInfo = DriverInfo {
    description: "Mobile Broadband Network Device",
    flags: InfoFlags(BASE.0 | InfoFlags::LINK_INTR.0 | InfoFlags::WWAN.0),
    filter: FilterPolicy::IfSupported,
};
/// `wwan_noarp_info`.
pub const WWAN_NOARP_INFO: DriverInfo = DriverInfo {
    description: "Mobile Broadband Network Device (NO ARP)",
    flags: InfoFlags(BASE.0 | InfoFlags::LINK_INTR.0 | InfoFlags::WWAN.0 | InfoFlags::NOARP.0),
    filter: FilterPolicy::IfSupported,
};

/// How a `cdc_devs[]` row matches (`USB_DEVICE_INTERFACE_NUMBER`,
/// `USB_VENDOR_AND_INTERFACE_INFO`, `USB_DEVICE_AND_INTERFACE_INFO`,
/// `USB_INTERFACE_INFO`; the class triple is always COMM / NCM / none).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Match {
    /// Vendor, product and `bInterfaceNumber`.
    DeviceInterfaceNumber(u16, u16, u8),
    /// Vendor and the NCM class triple.
    Vendor(u16),
    /// Vendor, product and the NCM class triple.
    Device(u16, u16),
    /// The NCM class triple alone.
    Generic,
}

/// One `cdc_devs[]` row.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct IdRow {
    /// Match.
    pub id: Match,
    /// What it selects.
    pub info: DriverInfo,
}

const fn row(id: Match, info: DriverInfo) -> IdRow {
    IdRow { id, info }
}

/// `cdc_devs[]`, in Linux's order (first match wins).
pub const CDC_DEVS: &[IdRow] = &[
    // iPhone
    row(
        Match::DeviceInterfaceNumber(0x05ac, 0x12a8, 2),
        APPLE_TETHERING_INFO,
    ),
    row(
        Match::DeviceInterfaceNumber(0x05ac, 0x12a8, 4),
        APPLE_PRIVATE_INFO,
    ),
    // iPad
    row(
        Match::DeviceInterfaceNumber(0x05ac, 0x12ab, 2),
        APPLE_TETHERING_INFO,
    ),
    row(
        Match::DeviceInterfaceNumber(0x05ac, 0x12ab, 4),
        APPLE_PRIVATE_INFO,
    ),
    // Mac
    row(
        Match::DeviceInterfaceNumber(0x05ac, 0x1902, 0),
        APPLE_PRIVATE_INFO,
    ),
    row(
        Match::DeviceInterfaceNumber(0x05ac, 0x1902, 2),
        APPLE_PRIVATE_INFO,
    ),
    row(
        Match::DeviceInterfaceNumber(0x05ac, 0x1903, 0),
        APPLE_PRIVATE_INFO,
    ),
    row(
        Match::DeviceInterfaceNumber(0x05ac, 0x1903, 2),
        APPLE_PRIVATE_INFO,
    ),
    row(
        Match::DeviceInterfaceNumber(0x05ac, 0x1905, 0),
        APPLE_PRIVATE_INFO,
    ),
    row(
        Match::DeviceInterfaceNumber(0x05ac, 0x1905, 2),
        APPLE_PRIVATE_INFO,
    ),
    // Ericsson MBM devices like F5521gw
    row(Match::Vendor(0x0bdb), WWAN_INFO),
    // Telit LE910 V2
    row(Match::Device(0x1bc7, 0x0036), WWAN_NOARP_INFO),
    // DW5812 LTE Verizon Mobile Broadband Card
    row(Match::Device(0x413c, 0x81bb), WWAN_NOARP_INFO),
    // DW5813 LTE AT&T Mobile Broadband Card
    row(Match::Device(0x413c, 0x81bc), WWAN_NOARP_INFO),
    // Dell branded MBM devices like DW5550
    row(Match::Vendor(0x413c), WWAN_INFO),
    // Toshiba branded MBM devices
    row(Match::Vendor(0x0930), WWAN_INFO),
    // Huawei devices as wwan
    row(Match::Vendor(0x12d1), WWAN_INFO),
    // Infineon (now Intel) HSPA Modem platform
    row(Match::Device(0x1519, 0x0443), WWAN_NOARP_INFO),
    // u-blox TOBY-L4
    row(Match::Device(0x1546, 0x1010), WWAN_INFO),
    // Intel modem (Fibocom L850-GL)
    row(Match::Device(0x8087, 0x095a), WWAN_INFO),
    // DisplayLink docking stations
    row(Match::Vendor(0x17e9), CDC_NCM_ZLP_INFO),
    // Generic CDC-NCM devices
    row(Match::Generic, CDC_NCM_INFO),
];

/// Is `intf` the NCM communication interface triple (COMM, NCM, none)?
#[inline]
#[must_use]
pub const fn is_ncm_triple(intf: &InterfaceDescriptor) -> bool {
    intf.class == COMM && intf.sub_class == SUBCLASS_NCM && intf.protocol == PROTO_NONE
}

/// `usb_match_id(intf, cdc_devs)`: the first row matching the device ids
/// and the interface.
#[must_use]
pub fn driver_info(vendor: u16, product: u16, intf: &InterfaceDescriptor) -> Option<DriverInfo> {
    let triple = is_ncm_triple(intf);
    CDC_DEVS
        .iter()
        .find(|r| match r.id {
            Match::DeviceInterfaceNumber(v, p, n) => {
                v == vendor && p == product && n == intf.interface_number
            }
            Match::Vendor(v) => v == vendor && triple,
            Match::Device(v, p) => v == vendor && p == product && triple,
            Match::Generic => triple,
        })
        .map(|r| r.info)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn intf(n: u8, class: u8, sub: u8, proto: u8) -> InterfaceDescriptor {
        InterfaceDescriptor {
            interface_number: n,
            alternate_setting: 0,
            num_endpoints: 1,
            class,
            sub_class: sub,
            protocol: proto,
            interface: 0,
        }
    }

    #[test]
    fn table_matches_linux() {
        assert_eq!(CDC_DEVS.len(), 22);
        let ncm = intf(0, 2, 0x0d, 0);
        assert_eq!(driver_info(0x1234, 0x5678, &ncm), Some(CDC_NCM_INFO));
        assert_eq!(driver_info(0x17e9, 1, &ncm), Some(CDC_NCM_ZLP_INFO));
        assert_eq!(driver_info(0x413c, 0x81bb, &ncm), Some(WWAN_NOARP_INFO));
        assert_eq!(driver_info(0x413c, 0x81bd, &ncm), Some(WWAN_INFO));
        // Apple rows match on the interface number whatever its class.
        let apple = intf(2, 0xff, 0xfd, 1);
        assert_eq!(
            driver_info(0x05ac, 0x12a8, &apple),
            Some(APPLE_TETHERING_INFO)
        );
        assert_eq!(driver_info(0x05ac, 0x12a8, &intf(3, 0xff, 0xfd, 1)), None);
        // Not NCM.
        assert_eq!(driver_info(0x1234, 0x5678, &intf(0, 2, 0x06, 0)), None);
        assert_eq!(driver_info(0x1234, 0x5678, &intf(0, 2, 0x0d, 1)), None);
        assert!(!APPLE_PRIVATE_INFO.flags.contains(InfoFlags::LINK_INTR));
        assert!(CDC_NCM_INFO.flags.contains(InfoFlags::LINK_INTR));
        assert_eq!(InfoFlags::SEND_ZLP.0, 0x0200);
        assert_eq!(InfoFlags::LINK_INTR.0, 0x0800);
        assert_eq!(InfoFlags::NOARP.0, 0x8000);
        assert_eq!(NcmFlags::NDP_TO_END.0, 0x02);
        assert_eq!(NcmFlags::AVOID_ALTSETTING_TOGGLE.0, 0x04);
        assert_eq!(NcmFlags::PREFER_NTB32.0, 0x08);
    }
}
