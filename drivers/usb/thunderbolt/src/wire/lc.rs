//! Thunderbolt 1-3 routers as data (Linux `switch.c`, `lc.c`, `tb.h`):
//! the router generation from its id, the controller families Linux
//! special-cases, and where a lane adapter's link controller registers
//! sit in router configuration space.

use super::config::LcDesc;

/// `PCI_VENDOR_ID_INTEL`.
pub const INTEL: u16 = 0x8086;

/// Router device ids Linux names (`include/linux/pci_ids.h`, `nhi.h`).
pub mod device {
    /// `PCI_DEVICE_ID_INTEL_LIGHT_RIDGE` (Thunderbolt 1).
    pub const LIGHT_RIDGE: u16 = 0x1513;
    /// `PCI_DEVICE_ID_INTEL_EAGLE_RIDGE`.
    pub const EAGLE_RIDGE: u16 = 0x151a;
    /// `PCI_DEVICE_ID_INTEL_LIGHT_PEAK`.
    pub const LIGHT_PEAK: u16 = 0x151b;
    /// `PCI_DEVICE_ID_INTEL_CACTUS_RIDGE_4C`.
    pub const CACTUS_RIDGE_4C: u16 = 0x1547;
    /// `PCI_DEVICE_ID_INTEL_CACTUS_RIDGE_2C`.
    pub const CACTUS_RIDGE_2C: u16 = 0x1548;
    /// `PCI_DEVICE_ID_INTEL_PORT_RIDGE`.
    pub const PORT_RIDGE: u16 = 0x1549;
    /// `PCI_DEVICE_ID_INTEL_REDWOOD_RIDGE_2C_BRIDGE`.
    pub const REDWOOD_RIDGE_2C_BRIDGE: u16 = 0x1567;
    /// `PCI_DEVICE_ID_INTEL_REDWOOD_RIDGE_4C_BRIDGE`.
    pub const REDWOOD_RIDGE_4C_BRIDGE: u16 = 0x1569;
    /// `PCI_DEVICE_ID_INTEL_FALCON_RIDGE_2C_BRIDGE` (Thunderbolt 2).
    pub const FALCON_RIDGE_2C_BRIDGE: u16 = 0x156b;
    /// `PCI_DEVICE_ID_INTEL_FALCON_RIDGE_4C_BRIDGE`.
    pub const FALCON_RIDGE_4C_BRIDGE: u16 = 0x156d;
    /// `PCI_DEVICE_ID_INTEL_WIN_RIDGE_2C_BRIDGE`.
    pub const WIN_RIDGE_2C_BRIDGE: u16 = 0x157e;
    /// `PCI_DEVICE_ID_INTEL_ALPINE_RIDGE_2C_BRIDGE` (Thunderbolt 3).
    pub const ALPINE_RIDGE_2C_BRIDGE: u16 = 0x1576;
    /// `PCI_DEVICE_ID_INTEL_ALPINE_RIDGE_4C_BRIDGE`.
    pub const ALPINE_RIDGE_4C_BRIDGE: u16 = 0x1578;
    /// `PCI_DEVICE_ID_INTEL_ALPINE_RIDGE_LP_BRIDGE`.
    pub const ALPINE_RIDGE_LP_BRIDGE: u16 = 0x15c0;
    /// `PCI_DEVICE_ID_INTEL_ALPINE_RIDGE_C_4C_BRIDGE`.
    pub const ALPINE_RIDGE_C_4C_BRIDGE: u16 = 0x15d3;
    /// `PCI_DEVICE_ID_INTEL_ALPINE_RIDGE_C_2C_BRIDGE`.
    pub const ALPINE_RIDGE_C_2C_BRIDGE: u16 = 0x15da;
    /// `PCI_DEVICE_ID_INTEL_TITAN_RIDGE_2C_BRIDGE`.
    pub const TITAN_RIDGE_2C_BRIDGE: u16 = 0x15e7;
    /// `PCI_DEVICE_ID_INTEL_TITAN_RIDGE_4C_BRIDGE`.
    pub const TITAN_RIDGE_4C_BRIDGE: u16 = 0x15ea;
    /// `PCI_DEVICE_ID_INTEL_TITAN_RIDGE_DD_BRIDGE`.
    pub const TITAN_RIDGE_DD_BRIDGE: u16 = 0x15ef;
    /// `PCI_DEVICE_ID_INTEL_ICL_NHI0`.
    pub const ICL_NHI0: u16 = 0x8a17;
    /// `PCI_DEVICE_ID_INTEL_ICL_NHI1`.
    pub const ICL_NHI1: u16 = 0x8a0d;
}

/// The controller families Linux treats specially (`tb_switch_is_*()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Family {
    /// Cactus Ridge (Thunderbolt 1).
    CactusRidge,
    /// Falcon Ridge (Thunderbolt 2).
    FalconRidge,
    /// Alpine Ridge (Thunderbolt 3).
    AlpineRidge,
    /// Titan Ridge (Thunderbolt 3).
    TitanRidge,
    /// Anything else.
    Other,
}

/// The family of an Intel router (`tb_switch_is_cactus_ridge()`, ..).
#[must_use]
pub const fn family(vendor: u16, dev: u16) -> Family {
    if vendor != INTEL {
        return Family::Other;
    }
    match dev {
        device::CACTUS_RIDGE_2C | device::CACTUS_RIDGE_4C => Family::CactusRidge,
        device::FALCON_RIDGE_2C_BRIDGE | device::FALCON_RIDGE_4C_BRIDGE => Family::FalconRidge,
        device::ALPINE_RIDGE_2C_BRIDGE
        | device::ALPINE_RIDGE_4C_BRIDGE
        | device::ALPINE_RIDGE_LP_BRIDGE
        | device::ALPINE_RIDGE_C_4C_BRIDGE
        | device::ALPINE_RIDGE_C_2C_BRIDGE => Family::AlpineRidge,
        device::TITAN_RIDGE_2C_BRIDGE
        | device::TITAN_RIDGE_4C_BRIDGE
        | device::TITAN_RIDGE_DD_BRIDGE => Family::TitanRidge,
        _ => Family::Other,
    }
}

/// The router generation (`tb_switch_get_generation()`): 4 for a USB4
/// router, 1-3 for the Intel Thunderbolt routers Linux knows, and 1
/// ("to be on the safe side") for anything else.
#[must_use]
pub const fn generation(vendor: u16, dev: u16, usb4: bool) -> u8 {
    if usb4 {
        return 4;
    }
    if vendor != INTEL {
        return 1;
    }
    match dev {
        device::WIN_RIDGE_2C_BRIDGE
        | device::FALCON_RIDGE_2C_BRIDGE
        | device::FALCON_RIDGE_4C_BRIDGE => 2,
        device::ALPINE_RIDGE_LP_BRIDGE
        | device::ALPINE_RIDGE_2C_BRIDGE
        | device::ALPINE_RIDGE_4C_BRIDGE
        | device::ALPINE_RIDGE_C_2C_BRIDGE
        | device::ALPINE_RIDGE_C_4C_BRIDGE
        | device::TITAN_RIDGE_2C_BRIDGE
        | device::TITAN_RIDGE_4C_BRIDGE
        | device::TITAN_RIDGE_DD_BRIDGE
        | device::ICL_NHI0
        | device::ICL_NHI1 => 3,
        _ => 1,
    }
}

/// Does `tb_plug_events_active()` leave `TB_PLUG_EVENTS_USB_DISABLE`
/// clear for this router (Light, Eagle and Port Ridge; Alpine Ridge,
/// whose internal xHCI needs the vendor USB hot plug events)?
#[must_use]
pub const fn keeps_usb_plug_events(vendor: u16, dev: u16) -> bool {
    matches!(
        dev,
        device::LIGHT_RIDGE | device::EAGLE_RIDGE | device::PORT_RIDGE
    ) || matches!(family(vendor, dev), Family::AlpineRidge)
}

/// The physical port of a lane adapter (`tb_phy_port_from_link()`):
/// adapters 1-2 are port 0, 3-4 port 1, ...
#[must_use]
pub const fn phy_port(adapter: u8) -> u8 {
    adapter.saturating_sub(1) / 2
}

/// Where adapter `adapter`'s link controller registers start
/// (`find_port_lc_cap()`): the link controller capability, plus the
/// descriptor's start offset, plus one port block per physical port.
/// `None` if that does not fit the 13-bit configuration-space offset.
#[must_use]
pub const fn port_lc_offset(cap_lc: u16, desc: LcDesc, adapter: u8) -> Option<u16> {
    let start = desc.get(LcDesc::SIZE);
    let size = desc.get(LcDesc::PORT_SIZE);
    let off = cap_lc as u32 + start + phy_port(adapter) as u32 * size;
    // The highest per-port register Linux touches is TB_LC_LINK_REQ.
    if off + super::config::TB_LC_LINK_REQ as u32 > 0x1fff {
        None
    } else {
        Some(off as u16)
    }
}

/// The lane bits of `TB_LC_SX_CTRL` for an adapter: odd adapters are lane
/// 1 (`L1C`/`L1D`), even ones lane 2 (`L2C`/`L2D`). Returns the
/// "configured" and "inter-domain" bits.
#[must_use]
pub fn sx_ctrl_lane(adapter: u8) -> (u32, u32) {
    use super::config::LcSxCtrl;
    if adapter % 2 == 1 {
        (LcSxCtrl::L1C.mask(), LcSxCtrl::L1D.mask())
    } else {
        (LcSxCtrl::L2C.mask(), LcSxCtrl::L2D.mask())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn generations_follow_linux() {
        assert_eq!(generation(INTEL, device::TITAN_RIDGE_4C_BRIDGE, false), 3);
        assert_eq!(generation(INTEL, device::FALCON_RIDGE_4C_BRIDGE, false), 2);
        assert_eq!(generation(INTEL, device::LIGHT_RIDGE, false), 1);
        assert_eq!(generation(0x1234, 0x5678, false), 1);
        assert_eq!(generation(0x1234, 0x5678, true), 4);
        assert_eq!(
            family(INTEL, device::ALPINE_RIDGE_C_4C_BRIDGE),
            Family::AlpineRidge
        );
        assert!(keeps_usb_plug_events(INTEL, device::ALPINE_RIDGE_2C_BRIDGE));
        assert!(!keeps_usb_plug_events(INTEL, device::TITAN_RIDGE_4C_BRIDGE));
        assert_eq!(
            (phy_port(1), phy_port(2), phy_port(3), phy_port(4)),
            (0, 0, 1, 1)
        );
        let desc = LcDesc(0)
            .with(LcDesc::SIZE, 0x20)
            .with(LcDesc::PORT_SIZE, 0x100);
        assert_eq!(port_lc_offset(0x90, desc, 3), Some(0x90 + 0x20 + 0x100));
        assert_eq!(sx_ctrl_lane(3).0, 1 << 16);
        assert_eq!(sx_ctrl_lane(4).0, 1 << 20);
    }

    proptest! {
        #[test]
        fn lc_offsets_stay_in_config_space(cap in 0u16..0x2000, desc: u32, adapter in 1u8..64) {
            if let Some(o) = port_lc_offset(cap, LcDesc(desc), adapter) {
                prop_assert!(u32::from(o) + 0xad <= 0x1fff);
                prop_assert!(o >= cap);
            }
        }
    }
}
