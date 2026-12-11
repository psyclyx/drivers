//! I/O APIC redirection entries (`struct IO_APIC_route_entry`) as a typed
//! [`Route`], and the MSI message an entry is equivalent to
//! (`ioapic_setup_msg_from_msi`: "The I/OAPIC is just a device for
//! generating MSI messages from legacy interrupt pins").

use pure_hw::MsiMsg;

use crate::regs::{MsiAddrLo, MsiData, Rte};
use crate::wire::{DeliveryMode, Polarity, Trigger};

/// What one redirection entry says, minus the read-only status bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Route {
    /// `vector`.
    pub vector: u8,
    /// `delivery_mode`: fixed, lowest priority, SMI, NMI, INIT or ExtINT.
    pub mode: DeliveryMode,
    /// `dest_mode_logical`.
    pub logical: bool,
    /// `destid_0_7`, plus `virt_destid_8_14` above 255 (an extended
    /// destination ID under a hypervisor that offers it).
    pub dest: u32,
    /// `is_level`.
    pub trigger: Trigger,
    /// `active_low`.
    pub polarity: Polarity,
    /// `masked`.
    pub masked: bool,
}

/// The widest destination an entry can carry: 8 bits plus the 7
/// `virt_destid_8_14` bits.
pub const MAX_RTE_DEST: u32 = 0x7fff;

impl Route {
    /// A fixed, physical-destination route as `mp_irqdomain_alloc` +
    /// `ioapic_configure_entry` build it, masked when level-triggered
    /// (`mp_preconfigure_entry`: "Mask level triggered irqs. Edge
    /// triggered irqs are masked by the irq core code in case they fire").
    #[must_use]
    #[inline]
    pub const fn fixed(vector: u8, dest: u32, trigger: Trigger, polarity: Polarity) -> Self {
        Self {
            vector,
            mode: DeliveryMode::Fixed,
            logical: false,
            dest,
            trigger,
            polarity,
            masked: matches!(trigger, Trigger::Level),
        }
    }

    /// `native_restore_boot_irq_mode`'s virtual-wire entry: ExtINT, edge,
    /// active high, unmasked, to the boot CPU.
    #[must_use]
    #[inline]
    pub const fn virtual_wire(apic_id: u32) -> Self {
        Self {
            vector: 0,
            mode: DeliveryMode::ExtInt,
            logical: false,
            dest: apic_id,
            trigger: Trigger::Edge,
            polarity: Polarity::High,
            masked: false,
        }
    }

    /// The entry. `None` when the delivery mode is not one an I/O APIC
    /// has (STARTUP, remote read) or the destination does not fit
    /// ([`MAX_RTE_DEST`], or 255 without `ext_dest_id`; Linux
    /// `__irq_msi_compose_msg`'s `WARN_ON_ONCE(cfg->dest_apicid > 0xFF)`).
    #[must_use]
    pub const fn encode(self, ext_dest_id: bool) -> Option<Rte> {
        if matches!(self.mode, DeliveryMode::StartUp | DeliveryMode::RemoteRead) {
            return None;
        }
        let limit = if ext_dest_id { MAX_RTE_DEST } else { 0xff };
        if self.dest > limit {
            return None;
        }
        let r = Rte(0)
            .with(Rte::VECTOR, self.vector as u64)
            .with(Rte::DELIVERY_MODE, self.mode.bits() as u64)
            .with(Rte::DEST_MODE_LOGICAL, self.logical as u64)
            .with(
                Rte::ACTIVE_LOW,
                matches!(self.polarity, Polarity::Low) as u64,
            )
            .with(Rte::IS_LEVEL, matches!(self.trigger, Trigger::Level) as u64)
            .with(Rte::MASKED, self.masked as u64)
            .with(Rte::DESTID_0_7, (self.dest & 0xff) as u64)
            .with(Rte::VIRT_DESTID_8_14, (self.dest >> 8) as u64);
        Some(r)
    }

    /// Decode an entry (status bits ignored).
    #[must_use]
    pub const fn decode(r: Rte) -> Self {
        Self {
            vector: r.get(Rte::VECTOR) as u8,
            mode: DeliveryMode::from_bits(r.get(Rte::DELIVERY_MODE) as u32),
            logical: r.is_set(Rte::DEST_MODE_LOGICAL),
            dest: (r.get(Rte::DESTID_0_7) | r.get(Rte::VIRT_DESTID_8_14) << 8) as u32,
            trigger: if r.is_set(Rte::IS_LEVEL) {
                Trigger::Level
            } else {
                Trigger::Edge
            },
            polarity: if r.is_set(Rte::ACTIVE_LOW) {
                Polarity::Low
            } else {
                Polarity::High
            },
            masked: r.is_set(Rte::MASKED),
        }
    }

    /// `ioapic_setup_msg_from_msi`: take the vector, delivery mode,
    /// destination mode and destination (`destid_0_7` and
    /// `virt_destid_8_14`) from a composed MSI message; keep this route's
    /// trigger, polarity and mask. `None` if `msg` is not an x86 MSI
    /// address (`0xfeeXXXXX`).
    #[must_use]
    pub const fn with_msi(self, msg: MsiMsg) -> Option<Self> {
        let lo = MsiAddrLo(msg.address as u32);
        if lo.get(MsiAddrLo::BASE_ADDRESS) != 0xfee || msg.address >> 32 != 0 {
            return None;
        }
        let data = MsiData(msg.data);
        Some(Self {
            vector: data.get(MsiData::VECTOR) as u8,
            mode: DeliveryMode::from_bits(data.get(MsiData::DELIVERY_MODE)),
            logical: lo.is_set(MsiAddrLo::DEST_MODE_LOGICAL),
            dest: lo.get(MsiAddrLo::DESTID_0_7) | lo.get(MsiAddrLo::VIRT_DESTID_8_14) << 8,
            ..self
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::msi::{MsiDest, compose_msi};
    use proptest::prelude::*;

    #[test]
    fn linux_entries() {
        // A PCI GSI: level, active low, masked until startup, vector 0x31 to APIC 0.
        let r = Route::fixed(0x31, 0, Trigger::Level, Polarity::Low)
            .encode(false)
            .unwrap();
        assert_eq!(r.0, 0x1_a031);
        assert_eq!(r.w1(), 0x1_a031);
        assert_eq!(r.w2(), 0);
        let vw = Route::virtual_wire(0).encode(false).unwrap();
        assert_eq!(vw.0, 0x700);
        assert_eq!(
            Route::fixed(1, 0x100, Trigger::Edge, Polarity::High).encode(false),
            None
        );
        let ext = Route::fixed(1, 0x1ff, Trigger::Edge, Polarity::High)
            .encode(true)
            .unwrap();
        assert_eq!(ext.get(Rte::VIRT_DESTID_8_14), 1);
        let mut start = Route::fixed(1, 0, Trigger::Edge, Polarity::High);
        start.mode = DeliveryMode::StartUp;
        assert_eq!(start.encode(true), None);
    }

    #[test]
    fn msi_to_entry() {
        let msg = compose_msi(MsiDest::physical(3), 0x45, false).unwrap();
        let r = Route::fixed(0, 0, Trigger::Level, Polarity::Low)
            .with_msi(msg)
            .unwrap();
        assert_eq!((r.vector, r.dest, r.logical), (0x45, 3, false));
        assert_eq!(r.trigger, Trigger::Level);
        assert!(r.masked);
        assert_eq!(
            r.with_msi(MsiMsg {
                address: 0xfed0_0000,
                data: 0
            }),
            None
        );
    }

    fn arb_route() -> impl Strategy<Value = Route> {
        (
            any::<u8>(),
            prop::sample::select(&[0u32, 1, 2, 4, 5, 7][..]),
            any::<bool>(),
            0u32..=MAX_RTE_DEST,
            any::<bool>(),
            any::<bool>(),
            any::<bool>(),
        )
            .prop_map(|(vector, mode, logical, dest, level, low, masked)| Route {
                vector,
                mode: DeliveryMode::from_bits(mode),
                logical,
                dest,
                trigger: if level { Trigger::Level } else { Trigger::Edge },
                polarity: if low { Polarity::Low } else { Polarity::High },
                masked,
            })
    }

    proptest! {
        #[test]
        fn encode_decode_roundtrip(route in arb_route(), status in 0u64..8) {
            let r = route.encode(true).unwrap();
            // Read-only status bits do not change the decoded route.
            let with_status = Rte(r.0 | (status & 1) << 12 | (status >> 1 & 1) << 14);
            prop_assert_eq!(Route::decode(with_status), route);
            prop_assert_eq!(route.encode(false).is_some(), route.dest <= 0xff);
            // Reserved bits 17..49 are never written.
            prop_assert_eq!(r.0 & 0x0001_ffff_fffe_0000, 0);
            prop_assert_eq!(r.0 & (1 << 12 | 1 << 14), 0);
        }
    }
}
