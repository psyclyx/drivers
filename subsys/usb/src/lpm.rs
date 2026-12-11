//! Link power management policy as pure decisions (`hub.c`:
//! `usb_device_supports_lpm`, `usb_set_lpm_parameters` and its three
//! helpers, `usb_req_set_sel`, `hub_set_initial_usb2_lpm_policy`). The
//! xHCI U1/U2 timeout computation stays in the host controller driver.

use crate::quirks::Quirks;
use crate::wire::bos::BosSet;
use crate::wire::ch9::Speed;
use crate::wire::hub::HubDescriptor;

/// `USB_TP_TRANSMISSION_DELAY`: 40 ns per link.
pub const TP_TRANSMISSION_DELAY_NS: u32 = 40;
/// `USB_TP_TRANSMISSION_DELAY_MAX`: 65535 ns.
pub const TP_TRANSMISSION_DELAY_MAX_NS: u32 = 65535;
/// `USB_PING_RESPONSE_TIME`: 400 ns.
pub const PING_RESPONSE_TIME_NS: u32 = 400;
/// `USB3_LPM_MAX_U1_SEL_PEL`: 0xFF µs.
pub const MAX_U1_SEL_PEL_US: u32 = 0xff;
/// `USB3_LPM_MAX_U2_SEL_PEL`: 0xFFFF µs.
pub const MAX_U2_SEL_PEL_US: u32 = 0xffff;

/// `struct usb3_lpm_parameters`: MEL, PEL and SEL in nanoseconds for one
/// link state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct LpmParams {
    /// Maximum exit latency.
    pub mel: u32,
    /// Path exit latency.
    pub pel: u32,
    /// System exit latency.
    pub sel: u32,
}

/// The U1 and U2 parameters of a device.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Usb3Lpm {
    /// U1.
    pub u1: LpmParams,
    /// U2.
    pub u2: LpmParams,
}

/// Linux `usb_device_supports_lpm`: whether this device may use LPM at all.
#[must_use]
pub fn supports_lpm(
    quirks: Quirks,
    speed: Speed,
    bos: Option<&BosSet>,
    parent_lpm_capable: Option<bool>,
) -> bool {
    if quirks.contains(Quirks::NO_LPM) {
        return false;
    }
    let Some(bos) = bos else { return false };
    if matches!(speed, Speed::High | Speed::Full) {
        return bos.ext_cap.is_some_and(|e| e.lpm_support());
    }
    let Some(ss) = bos.ss_cap else { return false };
    if ss.u1_dev_exit_lat == 0 && ss.u2_dev_exit_lat == 0 {
        return false;
    }
    // Root-hub children (no parent) are capable; otherwise the parent must be.
    parent_lpm_capable.unwrap_or(true)
}

/// `usb_set_lpm_mel`.
#[must_use]
pub const fn mel(
    udev_exit_latency_us: u32,
    hub_params: LpmParams,
    hub_exit_latency_us: u32,
    hub_desc: &HubDescriptor,
    hub_is_root_child: bool,
) -> u32 {
    let max_exit = if udev_exit_latency_us > hub_exit_latency_us {
        udev_exit_latency_us
    } else {
        hub_exit_latency_us
    };
    let mut total = hub_params.mel + max_exit * 1000 + hub_desc.hub_hdr_dec_lat as u32 * 100;
    total += (hub_desc.hub_delay as u32 + TP_TRANSMISSION_DELAY_NS) * 2;
    if hub_is_root_child {
        total += PING_RESPONSE_TIME_NS + 2100;
    }
    total
}

/// `usb_set_lpm_pel`.
#[must_use]
pub const fn pel(
    udev_exit_latency_us: u32,
    hub_params: LpmParams,
    hub_exit_latency_us: u32,
    port_to_port_exit_latency_us: u32,
) -> u32 {
    let max_exit = if udev_exit_latency_us > hub_exit_latency_us {
        udev_exit_latency_us
    } else {
        hub_exit_latency_us
    };
    let first_link_pel = max_exit * 1000;
    let hub_pel = port_to_port_exit_latency_us * 1000 + hub_params.pel;
    if first_link_pel > hub_pel {
        first_link_pel
    } else {
        hub_pel
    }
}

/// `usb_set_lpm_sel`: `num_hubs` external hubs between the device and the
/// root port.
#[must_use]
pub const fn sel(pel_ns: u32, num_hubs: u32) -> u32 {
    let mut total = pel_ns;
    if num_hubs > 0 {
        total += 2100 + 250 * (num_hubs - 1);
    }
    total + 250 * num_hubs
}

/// `usb_set_lpm_parameters` for a SuperSpeed device under an external
/// hub: `dev_u1/u2` from the device's BOS SS capability (µs),
/// `hub_u1/u2` from the hub's, `hub_params` the hub's own values,
/// `hub_desc` the hub's descriptor, `num_hubs` the external hubs on the
/// path (at least 1), `hub_is_root_child` whether the hub sits on a root
/// port. `None` for a device on a root port (no time to transition the
/// root hub into U0) or when `lpm_capable` is false.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn parameters(
    lpm_capable: bool,
    speed: Speed,
    dev_u1: u8,
    dev_u2: u16,
    hub_u1: u8,
    hub_u2: u16,
    hub_params: Usb3Lpm,
    hub_desc: &HubDescriptor,
    num_hubs: u32,
    hub_is_root_child: bool,
) -> Option<Usb3Lpm> {
    if !lpm_capable || !speed.is_superspeed() || num_hubs == 0 {
        return None;
    }
    let (du1, du2, hu1, hu2) = (
        u32::from(dev_u1),
        u32::from(dev_u2),
        u32::from(hub_u1),
        u32::from(hub_u2),
    );
    let mut u1 = LpmParams::default();
    let mut u2 = LpmParams::default();
    u1.mel = mel(du1, hub_params.u1, hu1, hub_desc, hub_is_root_child);
    u2.mel = mel(du2, hub_params.u2, hu2, hub_desc, hub_is_root_child);
    // tHubPort2PortExitLat is 1 µs max for U1; for U2 add the hub's own
    // U2-U1 difference.
    u1.pel = pel(du1, hub_params.u1, hu1, 1);
    let p2p = if hu2 > hu1 { 1 + hu2 - hu1 } else { 1 + hu1 };
    u2.pel = pel(du2, hub_params.u2, hu2, p2p);
    u1.sel = sel(u1.pel, num_hubs);
    u2.sel = sel(u2.pel, num_hubs);
    Some(Usb3Lpm { u1, u2 })
}

/// The SET_SEL payload (`struct usb_set_sel_req`), from `usb_req_set_sel`:
/// nanoseconds rounded up to microseconds; `None` when a value exceeds
/// what the request can carry ("Device-initiated U1/U2 disabled due to
/// long SEL or PEL").
#[must_use]
pub fn set_sel_payload(p: &Usb3Lpm) -> Option<[u8; 6]> {
    let us = |ns: u32| ns.div_ceil(1000);
    let (u1_sel, u1_pel, u2_sel, u2_pel) = (us(p.u1.sel), us(p.u1.pel), us(p.u2.sel), us(p.u2.pel));
    if u1_sel > MAX_U1_SEL_PEL_US
        || u1_pel > MAX_U1_SEL_PEL_US
        || u2_sel > MAX_U2_SEL_PEL_US
        || u2_pel > MAX_U2_SEL_PEL_US
    {
        return None;
    }
    let s2 = (u2_sel as u16).to_le_bytes();
    let p2 = (u2_pel as u16).to_le_bytes();
    Some([u1_sel as u8, u1_pel as u8, s2[0], s2[1], p2[0], p2[1]])
}

/// Accumulated `hub_delay` for SET_ISOCH_DELAY (`hub_configure`: the
/// hub's `wHubDelay` plus its parent's delay plus 40 ns, clamped).
#[must_use]
pub const fn hub_delay_ns(w_hub_delay: u16, parent_delay_ns: u32) -> u32 {
    let d = w_hub_delay as u32 + parent_delay_ns + TP_TRANSMISSION_DELAY_NS;
    if d > TP_TRANSMISSION_DELAY_MAX_NS {
        TP_TRANSMISSION_DELAY_MAX_NS
    } else {
        d
    }
}

/// How a port is connected (`enum usb_port_connect_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum ConnectType {
    /// Unknown.
    #[default]
    Unknown,
    /// Hot-pluggable.
    HotPlug,
    /// Hard-wired (internal device).
    HardWired,
    /// Not used.
    NotUsed,
}

/// `hub_set_initial_usb2_lpm_policy`: enable USB 2 hardware LPM only when
/// the device advertises BESL or the port is hard-wired.
#[must_use]
pub fn usb2_hw_lpm_allowed(
    usb2_hw_lpm_capable: bool,
    bos: Option<&BosSet>,
    connect_type: ConnectType,
) -> bool {
    if !usb2_hw_lpm_capable {
        return false;
    }
    let Some(bos) = bos else { return false };
    let besl = bos.ext_cap.is_some_and(|e| e.besl_support());
    besl || connect_type == ConnectType::HardWired
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::bos::{SsCapability, Usb2Extension};
    use crate::wire::hub::HubCharacteristics;
    use proptest::prelude::*;

    fn bos(ext: Option<Usb2Extension>, ss: Option<SsCapability>) -> BosSet {
        BosSet {
            ext_cap: ext,
            ss_cap: ss,
            ..BosSet::default()
        }
    }

    #[test]
    fn supports_lpm_rules() {
        let ss = SsCapability {
            u1_dev_exit_lat: 4,
            u2_dev_exit_lat: 100,
            ..SsCapability::default()
        };
        assert!(supports_lpm(
            Quirks::NONE,
            Speed::Super,
            Some(&bos(None, Some(ss))),
            None
        ));
        assert!(!supports_lpm(
            Quirks::NO_LPM,
            Speed::Super,
            Some(&bos(None, Some(ss))),
            None
        ));
        assert!(!supports_lpm(Quirks::NONE, Speed::Super, None, None));
        assert!(!supports_lpm(
            Quirks::NONE,
            Speed::Super,
            Some(&bos(None, None)),
            None
        ));
        let zero = SsCapability::default();
        assert!(!supports_lpm(
            Quirks::NONE,
            Speed::Super,
            Some(&bos(None, Some(zero))),
            None
        ));
        assert!(!supports_lpm(
            Quirks::NONE,
            Speed::Super,
            Some(&bos(None, Some(ss))),
            Some(false)
        ));
        let ext = Usb2Extension {
            attributes: Usb2Extension::LPM_SUPPORT,
        };
        assert!(supports_lpm(
            Quirks::NONE,
            Speed::High,
            Some(&bos(Some(ext), None)),
            None
        ));
        assert!(!supports_lpm(
            Quirks::NONE,
            Speed::Full,
            Some(&bos(None, Some(ss))),
            None
        ));
        assert!(usb2_hw_lpm_allowed(
            true,
            Some(&bos(
                Some(Usb2Extension {
                    attributes: Usb2Extension::BESL_SUPPORT
                }),
                None
            )),
            ConnectType::Unknown
        ));
        assert!(!usb2_hw_lpm_allowed(
            true,
            Some(&bos(Some(ext), None)),
            ConnectType::HotPlug
        ));
        assert!(usb2_hw_lpm_allowed(
            true,
            Some(&bos(Some(ext), None)),
            ConnectType::HardWired
        ));
        assert!(!usb2_hw_lpm_allowed(
            false,
            Some(&bos(Some(ext), None)),
            ConnectType::HardWired
        ));
    }

    #[test]
    fn parameters_match_hub_c_arithmetic() {
        let hub_desc = HubDescriptor {
            num_ports: 4,
            characteristics: HubCharacteristics(0),
            power_on_to_power_good: 50,
            hub_controller_current: 0,
            device_removable: 0,
            hub_hdr_dec_lat: 2,
            hub_delay: 300,
            superspeed: true,
        };
        // Hub on a root port: its own params are zero (root hub has no link).
        let p = parameters(
            true,
            Speed::Super,
            10,
            500,
            4,
            300,
            Usb3Lpm::default(),
            &hub_desc,
            1,
            true,
        )
        .unwrap();
        // mel = 0 + max(10,4)*1000 + 2*100 + (300+40)*2 + 400 + 2100
        assert_eq!(p.u1.mel, 10_000 + 200 + 680 + 2500);
        assert_eq!(p.u2.mel, 500_000 + 200 + 680 + 2500);
        // pel u1 = max(10000, 1*1000 + 0) = 10000
        assert_eq!(p.u1.pel, 10_000);
        // u2: p2p = 1 + 300 - 4 = 297 -> hub_pel 297000 vs first link 500000
        assert_eq!(p.u2.pel, 500_000);
        // sel = pel + 2100 + 250
        assert_eq!(p.u1.sel, 10_000 + 2100 + 250);
        // u2 sel 502_350 ns rounds up to 503 µs (DIV_ROUND_UP).
        assert_eq!(set_sel_payload(&p), Some([13, 10, 0xf7, 0x01, 0xf4, 0x01]));
        // Root-port device: none.
        assert!(
            parameters(
                true,
                Speed::Super,
                10,
                500,
                0,
                0,
                Usb3Lpm::default(),
                &hub_desc,
                0,
                true
            )
            .is_none()
        );
        // Too long: U1 SEL over 255 µs.
        let long = Usb3Lpm {
            u1: LpmParams {
                mel: 0,
                pel: 300_000,
                sel: 300_000,
            },
            u2: LpmParams::default(),
        };
        assert_eq!(set_sel_payload(&long), None);
        assert_eq!(hub_delay_ns(300, 40), 380);
        assert_eq!(hub_delay_ns(0xffff, 1000), TP_TRANSMISSION_DELAY_MAX_NS);
    }

    proptest! {
        #[test]
        fn sel_pel_monotone(du1: u8, du2: u16, hu1: u8, hu2: u16, hubs in 1u32..5, delay: u16, lat: u8) {
            let hd = HubDescriptor { num_ports: 1, characteristics: HubCharacteristics(0), power_on_to_power_good: 0, hub_controller_current: 0, device_removable: 0, hub_hdr_dec_lat: lat, hub_delay: delay, superspeed: true };
            let p = parameters(true, Speed::Super, du1, du2, hu1, hu2, Usb3Lpm::default(), &hd, hubs, hubs == 1).unwrap();
            prop_assert!(p.u1.sel >= p.u1.pel);
            prop_assert!(p.u2.sel >= p.u2.pel);
            prop_assert!(p.u1.pel >= u32::from(du1.max(hu1)) * 1000);
            prop_assert!(p.u1.mel >= u32::from(du1.max(hu1)) * 1000);
            let _ = set_sel_payload(&p);
        }
    }
}
