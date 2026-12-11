//! The x86 MSI message (`struct x86_msi_addr_lo`, `struct x86_msi_data`):
//! what a PCI function, an HPET FSB route or an I/O APIC entry writes to
//! reach a local APIC. `__irq_msi_compose_msg` and
//! `x86_msi_msg_get_destid` from `arch/x86/kernel/apic/apic.c`.

use pure_hw::MsiMsg;

use crate::regs::{MsiAddrLo, MsiData, X86_MSI_BASE_ADDRESS};
use crate::wire::DeliveryMode;

/// An MSI destination.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MsiDest {
    /// The APIC ID (physical) or logical ID.
    pub id: u32,
    /// `dest_mode_logical` (`apic->dest_mode_logical`; false for
    /// "physical flat" and physical x2APIC, Linux's 64-bit defaults).
    pub logical: bool,
}

impl MsiDest {
    /// Physical destination `id`.
    #[must_use]
    #[inline]
    pub const fn physical(id: u32) -> Self {
        Self { id, logical: false }
    }
}

/// `__irq_msi_compose_msg(cfg, msg, dmar = false)`: fixed delivery of
/// `vector` to `dest`. APIC IDs above 255 need `virt_ext_dest_id` (a
/// hypervisor's extended destination ID in address bits 11:5, up to
/// `0x7fff`); otherwise `None` (Linux `WARN_ON_ONCE(cfg->dest_apicid >
/// 0xFF)`; bare metal needs interrupt remapping for those).
#[must_use]
pub const fn compose_msi(dest: MsiDest, vector: u8, ext_dest_id: bool) -> Option<MsiMsg> {
    let limit = if ext_dest_id { 0x7fff } else { 0xff };
    if dest.id > limit {
        return None;
    }
    let lo = MsiAddrLo(X86_MSI_BASE_ADDRESS)
        .with(MsiAddrLo::DEST_MODE_LOGICAL, dest.logical as u32)
        .with(MsiAddrLo::DESTID_0_7, dest.id & 0xff)
        .with(MsiAddrLo::VIRT_DESTID_8_14, dest.id >> 8);
    let data = MsiData(0)
        .with(MsiData::DELIVERY_MODE, DeliveryMode::Fixed.bits())
        .with(MsiData::VECTOR, vector as u32);
    Some(MsiMsg {
        address: lo.0 as u64,
        data: data.0,
    })
}

/// What an x86 MSI message targets: destination, vector, delivery mode
/// (`x86_msi_msg_get_destid` with the extended ID bits). `None` if the
/// address is not in the `0xfeeXXXXX` window.
#[must_use]
pub const fn decode_msi(msg: MsiMsg) -> Option<(MsiDest, u8, DeliveryMode)> {
    let lo = MsiAddrLo(msg.address as u32);
    if msg.address >> 32 != 0 || lo.get(MsiAddrLo::BASE_ADDRESS) != 0xfee {
        return None;
    }
    let data = MsiData(msg.data);
    Some((
        MsiDest {
            id: lo.get(MsiAddrLo::DESTID_0_7) | lo.get(MsiAddrLo::VIRT_DESTID_8_14) << 8,
            logical: lo.is_set(MsiAddrLo::DEST_MODE_LOGICAL),
        },
        data.get(MsiData::VECTOR) as u8,
        DeliveryMode::from_bits(data.get(MsiData::DELIVERY_MODE)),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_messages() {
        let m = compose_msi(MsiDest::physical(1), 0x22, false).unwrap();
        assert_eq!(m.address, 0xfee0_1000);
        assert_eq!(m.data, 0x22);
        assert_eq!(compose_msi(MsiDest::physical(256), 0x22, false), None);
        let m = compose_msi(MsiDest::physical(0x7fff), 0x22, true).unwrap();
        assert_eq!(m.address, 0xfeef_f000 | 0x7f << 5);
        assert_eq!(
            decode_msi(MsiMsg {
                address: 0xfed0_0000,
                data: 0
            }),
            None
        );
    }

    proptest! {
        #[test]
        fn compose_decode_roundtrip(id in 0u32..0x8000, logical: bool, vector: u8, ext: bool) {
            let d = MsiDest { id, logical };
            match compose_msi(d, vector, ext) {
                Some(m) => {
                    prop_assert!(ext || id <= 0xff);
                    prop_assert_eq!(decode_msi(m), Some((d, vector, DeliveryMode::Fixed)));
                    prop_assert_eq!(m.address & !0xf_fffc, 0xfee0_0000);
                    prop_assert_eq!(m.address >> 32, 0);
                }
                None => prop_assert!(!ext && id > 0xff),
            }
        }
    }
}
