//! Binding: which interface `btusb_probe` claims, its endpoints
//! (`usb_find_common_endpoints`), the SCO interface beside it, the
//! Bulk Serialization Mode altsetting, and the isochronous altsetting
//! policy of `btusb_work`.

use usb::Configuration;
use usb::wire::ch9::{DeviceDescriptor, EndpointDescriptor, TransferKind};

use crate::quirks::{Binding, BtUsbFlags, Decline, DeviceIds, InterfaceIds, match_interface};

/// One endpoint the transport uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Ep {
    /// `bEndpointAddress`.
    pub address: u8,
    /// `wMaxPacketSize` (size bits).
    pub max_packet: u16,
    /// `bInterval`.
    pub interval: u8,
}

impl From<EndpointDescriptor> for Ep {
    fn from(e: EndpointDescriptor) -> Self {
        Self {
            address: e.address,
            max_packet: e.max_packet_size & 0x07ff,
            interval: e.interval,
        }
    }
}

/// The interfaces and endpoints of a bound controller (`struct
/// btusb_data`'s `intr_ep`, `bulk_rx_ep`, `bulk_tx_ep`, `isoc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Layout {
    /// The HCI interface (`ifnum_base`).
    pub ifnum: u8,
    /// Interrupt IN: events.
    pub intr_in: Ep,
    /// Bulk IN: ACL from the controller.
    pub bulk_in: Ep,
    /// Bulk OUT: ACL to the controller.
    pub bulk_out: Ep,
    /// The SCO interface (`ifnum + 1`), when claimed.
    pub isoc_ifnum: Option<u8>,
    /// Altsettings the SCO interface has (bit `n` = altsetting `n`).
    pub isoc_alts: u8,
    /// Altsetting 1 of the HCI interface offers Bulk Serialization Mode
    /// (a bulk pair and no interrupt endpoint); see the README.
    pub h4_alt: bool,
}

impl DeviceIds {
    /// The ids of a device descriptor.
    #[must_use]
    pub const fn from_descriptor(d: &DeviceDescriptor) -> Self {
        Self {
            vendor: d.vendor_id,
            product: d.product_id,
            bcd_device: d.device_version,
            class: d.class,
            sub_class: d.sub_class,
            protocol: d.protocol,
        }
    }
}

/// The first interface (altsetting 0, in blob order) `btusb_probe` would
/// bind, with its flags; the last reason for declining when none binds.
pub fn find_interface<const I: usize, const E: usize, const R: usize>(
    config: &Configuration<I, E, R>,
    dev: &DeviceDescriptor,
) -> Result<(InterfaceIds, BtUsbFlags), Decline> {
    let d = DeviceIds::from_descriptor(dev);
    let mut why = Decline::NoMatch;
    for i in config.interfaces() {
        let desc = i.desc;
        if desc.alternate_setting != 0 {
            continue;
        }
        let ids = InterfaceIds {
            number: desc.interface_number,
            class: desc.class,
            sub_class: desc.sub_class,
            protocol: desc.protocol,
        };
        match match_interface(&d, &ids) {
            Ok(f) => return Ok((ids, f)),
            Err(e) => why = e,
        }
    }
    Err(why)
}

/// `btusb_probe`'s endpoint discovery on interface `ifnum`, altsetting 0:
/// the first bulk IN, bulk OUT and interrupt IN (all required in the
/// legacy protocol); the SCO interface `ifnum + 1` when the binding
/// claims it and it exists. `None` when an endpoint is missing ("failed
/// to enumerate endpoints").
#[must_use]
pub fn layout<const I: usize, const E: usize, const R: usize>(
    config: &Configuration<I, E, R>,
    ifnum: u8,
    binding: &Binding,
) -> Option<Layout> {
    let c = config.common_endpoints(ifnum, 0);
    let (bulk_in, bulk_out, intr_in) = (c.bulk_in?, c.bulk_out?, c.int_in?);
    let alt1 = config.common_endpoints(ifnum, 1);
    let h4_alt = config.interface(ifnum, 1).is_some()
        && alt1.int_in.is_none()
        && alt1.bulk_in.is_some()
        && alt1.bulk_out.is_some();
    let sco = ifnum.checked_add(1);
    let mut isoc_alts = 0u8;
    let mut isoc_ifnum = None;
    if binding.isoc
        && let Some(n) = sco
    {
        for i in config.interfaces() {
            if i.desc.interface_number == n && i.desc.alternate_setting < 8 {
                isoc_alts |= 1 << i.desc.alternate_setting;
                isoc_ifnum = Some(n);
            }
        }
        // An isochronous IN and OUT in some altsetting, as
        // `__set_isoc_interface` requires.
        let has_isoc = config
            .endpoints()
            .iter()
            .any(|e| e.interface == n && e.desc.kind() == TransferKind::Isochronous);
        if !has_isoc {
            isoc_ifnum = None;
            isoc_alts = 0;
        }
    }
    Some(Layout {
        ifnum,
        intr_in: intr_in.into(),
        bulk_in: bulk_in.into(),
        bulk_out: bulk_out.into(),
        isoc_ifnum,
        isoc_alts,
        h4_alt,
    })
}

/// The SCO air mode `btusb_notify` is told (`HCI_NOTIFY_ENABLE_SCO_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AirMode {
    /// CVSD (`HCI_NOTIFY_ENABLE_SCO_CVSD`).
    Cvsd,
    /// Transparent, mSBC wideband speech (`HCI_NOTIFY_ENABLE_SCO_TRANSP`).
    Transparent,
}

/// `btusb_work`'s altsetting choice for the SCO interface: 0 with no SCO
/// link; for CVSD with 16-bit voice 2/4/5 by link count, else the link
/// count; for transparent (wideband) 6 if present, 3 if present and the
/// SCO MTU is at least 72 and the device prefers it, else 1.
#[must_use]
pub fn isoc_alt(
    sco_links: u8,
    air: AirMode,
    voice_setting: u16,
    alts: u8,
    sco_mtu: u16,
    use_alt3_for_wbs: bool,
) -> u8 {
    if sco_links == 0 {
        return 0;
    }
    match air {
        AirMode::Cvsd if voice_setting & 0x0020 != 0 => {
            const ALTS: [u8; 3] = [2, 4, 5];
            ALTS[usize::from(sco_links - 1).min(2)]
        }
        AirMode::Cvsd => sco_links,
        AirMode::Transparent if alts & (1 << 6) != 0 => 6,
        AirMode::Transparent if alts & (1 << 3) != 0 && sco_mtu >= 72 && use_alt3_for_wbs => 3,
        AirMode::Transparent => 1,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn altsetting_policy() {
        assert_eq!(isoc_alt(0, AirMode::Cvsd, 0x60, 0x3f, 64, false), 0);
        assert_eq!(isoc_alt(1, AirMode::Cvsd, 0x60, 0x3f, 64, false), 2);
        assert_eq!(isoc_alt(2, AirMode::Cvsd, 0x60, 0x3f, 64, false), 4);
        assert_eq!(isoc_alt(7, AirMode::Cvsd, 0x60, 0x3f, 64, false), 5);
        assert_eq!(isoc_alt(1, AirMode::Cvsd, 0x40, 0x3f, 64, false), 1);
        assert_eq!(isoc_alt(1, AirMode::Transparent, 0, 0x7f, 64, false), 6);
        assert_eq!(isoc_alt(1, AirMode::Transparent, 0, 0x3f, 72, true), 3);
        assert_eq!(isoc_alt(1, AirMode::Transparent, 0, 0x3f, 71, true), 1);
        assert_eq!(isoc_alt(1, AirMode::Transparent, 0, 0x3f, 72, false), 1);
    }

    proptest! {
        #[test]
        fn alt_in_range(n in any::<u8>(), cvsd in any::<bool>(), v in any::<u16>(), a in any::<u8>(), m in any::<u16>(), p in any::<bool>()) {
            let air = if cvsd { AirMode::Cvsd } else { AirMode::Transparent };
            let alt = isoc_alt(n, air, v, a, m, p);
            prop_assert_eq!(alt == 0, n == 0);
            if !cvsd && n > 0 { prop_assert!(matches!(alt, 1 | 3 | 6)); }
        }
    }
}
