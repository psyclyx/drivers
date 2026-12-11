//! MP-table / ACPI MADT interrupt flags (the "MPS INTI flags" of an
//! interrupt source override): polarity in bits 1:0, trigger in bits 3:2,
//! "conforms to the bus" resolving to ISA's edge/active-high or PCI's
//! level/active-low. Linux `irq_active_low()` and `irq_is_level()` in
//! `io_apic.c`, and `mp_irqdomain_get_attr()`'s default for a GSI with no
//! override.

use crate::wire::{Polarity, Trigger};

/// `MP_IRQPOL_MASK`.
pub const MP_IRQPOL_MASK: u16 = 0x3;
/// `MP_IRQPOL_DEFAULT`: conforms to the bus.
pub const MP_IRQPOL_DEFAULT: u16 = 0x0;
/// `MP_IRQPOL_ACTIVE_HIGH`.
pub const MP_IRQPOL_ACTIVE_HIGH: u16 = 0x1;
/// `MP_IRQPOL_RESERVED`.
pub const MP_IRQPOL_RESERVED: u16 = 0x2;
/// `MP_IRQPOL_ACTIVE_LOW`.
pub const MP_IRQPOL_ACTIVE_LOW: u16 = 0x3;
/// `MP_IRQTRIG_MASK`.
pub const MP_IRQTRIG_MASK: u16 = 0xc;
/// `MP_IRQTRIG_DEFAULT`.
pub const MP_IRQTRIG_DEFAULT: u16 = 0x0;
/// `MP_IRQTRIG_EDGE`.
pub const MP_IRQTRIG_EDGE: u16 = 0x4;
/// `MP_IRQTRIG_RESERVED`.
pub const MP_IRQTRIG_RESERVED: u16 = 0x8;
/// `MP_IRQTRIG_LEVEL`.
pub const MP_IRQTRIG_LEVEL: u16 = 0xc;

/// The bus an interrupt source sits on, for "conforms" flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Bus {
    /// ISA: edge, active high.
    Isa,
    /// EISA: active high; the trigger is the ELCR bit (`EISA_ELCR`), which
    /// the caller reads from ports `0x4d0`/`0x4d1`.
    Eisa {
        /// The line's ELCR bit: level when set.
        elcr_level: bool,
    },
    /// PCI: level, active low.
    Pci,
}

/// The decoded flags. `reserved_*` report the values Linux warns about
/// ("IOAPIC: Invalid polarity: 2, defaulting to low", "Invalid trigger
/// mode 2 defaulting to level") and resolves as it does.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct IntiFlags {
    /// The trigger mode.
    pub trigger: Trigger,
    /// The polarity.
    pub polarity: Polarity,
    /// The polarity field was the reserved value 2.
    pub reserved_polarity: bool,
    /// The trigger field was the reserved value 2.
    pub reserved_trigger: bool,
}

/// `irq_active_low()` + `irq_is_level()` for `flags` on `bus`.
#[must_use]
pub const fn decode(flags: u16, bus: Bus) -> IntiFlags {
    let not_pci = !matches!(bus, Bus::Pci);
    let pol = flags & MP_IRQPOL_MASK;
    let polarity = match pol {
        MP_IRQPOL_DEFAULT => {
            if not_pci {
                Polarity::High
            } else {
                Polarity::Low
            }
        }
        MP_IRQPOL_ACTIVE_HIGH => Polarity::High,
        _ => Polarity::Low,
    };
    let trig = flags & MP_IRQTRIG_MASK;
    let level = match trig {
        MP_IRQTRIG_DEFAULT => match bus {
            Bus::Pci => true,
            Bus::Isa => false,
            Bus::Eisa { elcr_level } => elcr_level,
        },
        MP_IRQTRIG_EDGE => false,
        _ => true,
    };
    IntiFlags {
        trigger: if level { Trigger::Level } else { Trigger::Edge },
        polarity,
        reserved_polarity: pol == MP_IRQPOL_RESERVED,
        reserved_trigger: trig == MP_IRQTRIG_RESERVED,
    }
}

/// `mp_irqdomain_get_attr()` for a GSI with no override: "PCI interrupts
/// are always active low level triggered."
pub const PCI_DEFAULT: (Trigger, Polarity) = (Trigger::Level, Polarity::Low);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_table() {
        // QEMU's MADT: IRQ0 → GSI2 with flags 0 (conforms, ISA).
        let d = decode(0, Bus::Isa);
        assert_eq!((d.trigger, d.polarity), (Trigger::Edge, Polarity::High));
        // SCI: level, active high (flags 0xd).
        let d = decode(0xd, Bus::Isa);
        assert_eq!((d.trigger, d.polarity), (Trigger::Level, Polarity::High));
        assert_eq!(
            (decode(0, Bus::Pci).trigger, decode(0, Bus::Pci).polarity),
            PCI_DEFAULT
        );
        let r = decode(0xa, Bus::Isa);
        assert!(r.reserved_polarity && r.reserved_trigger);
        assert_eq!((r.trigger, r.polarity), (Trigger::Level, Polarity::Low));
        assert_eq!(
            decode(0, Bus::Eisa { elcr_level: true }).trigger,
            Trigger::Level
        );
        assert_eq!(
            decode(0, Bus::Eisa { elcr_level: true }).polarity,
            Polarity::High
        );
    }
}
