//! `APIC`, the multiple APIC description table (ACPI 6.5 §5.2.12; Linux
//! `arch/x86/kernel/acpi/boot.c`).

use crate::{Error, HEADER_LEN, Table, u32_at, u64_at};

/// How an interrupt line says that it wants something.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Trigger {
    /// Active low.
    pub low: bool,
    /// By level, otherwise by edge.
    pub level: bool,
}

/// An interrupt input by its number over all I/O APICs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// The global system interrupt.
    pub gsi: u32,
    /// How it asks.
    pub trigger: Trigger,
}

/// An I/O APIC: its identifier, its registers and its first interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IoApic {
    /// `id`.
    pub id: u8,
    /// Physical address of its registers.
    pub address: u32,
    /// `global_irq_base`.
    pub first: u32,
}

/// The table.
#[derive(Debug, Clone, Copy)]
pub struct Madt<'a> {
    bytes: &'a [u8],
    /// Physical address of the local APICs, if they are used by memory.
    pub local: u64,
    /// `ACPI_MADT_PCAT_COMPAT`: there are two 8259 to turn off.
    pub pics: bool,
}

const LOCAL: u8 = 0;
const IO: u8 = 1;
const OVERRIDE: u8 = 2;
const LOCAL_ADDRESS: u8 = 5;
const X2APIC: u8 = 9;

impl<'a> Madt<'a> {
    /// The fields and the address, which an entry can replace.
    pub fn parse(t: Table<'a>) -> Result<Self, Error> {
        let bytes = t.of(*b"APIC")?;
        let mut m = Self {
            bytes,
            local: u32_at(bytes, HEADER_LEN)?.into(),
            pics: u32_at(bytes, HEADER_LEN + 4)? & 1 != 0,
        };
        if let Some(at) = m.entries(LOCAL_ADDRESS).find_map(|e| u64_at(e, 4).ok()) {
            m.local = at;
        }
        Ok(m)
    }
    /// The entries of one type. One without length, or past the end, ends
    /// them.
    fn entries(&self, kind: u8) -> impl Iterator<Item = &'a [u8]> + use<'a> {
        let mut rest = self.bytes.get(HEADER_LEN + 8..).unwrap_or(&[]);
        core::iter::from_fn(move || {
            let len = usize::from(*rest.get(1)?);
            if len < 2 {
                return None;
            }
            let (e, after) = rest.split_at_checked(len)?;
            rest = after;
            Some(e)
        })
        .filter(move |e| e[0] == kind)
    }
    /// The APIC identifiers of all processors that may be started:
    /// enabled, or "online capable". One that is in both lists comes once.
    pub fn cpus(&self) -> impl Iterator<Item = u32> + use<'a> {
        const USABLE: u32 = 1 | 2;
        let old = |e: &[u8]| (e.len() >= 8).then(|| (u32::from(e[3]), u32_at(e, 4)));
        let old = self.entries(LOCAL).filter_map(old);
        let old = old.filter(|(id, flags)| *id != 0xff && flags.is_ok_and(|f| f & USABLE != 0));
        let new = |e: &[u8]| Some((u32_at(e, 4).ok()?, u32_at(e, 8).ok()?));
        let new = self.entries(X2APIC).filter_map(new);
        // linux: acpi_parse_x2apic leaves out those that an xAPIC entry has.
        let new = new.filter(|(id, flags)| *id >= 0xff && flags & USABLE != 0);
        old.map(|(id, _)| id).chain(new.map(|(id, _)| id))
    }
    /// All I/O APICs.
    pub fn io_apics(&self) -> impl Iterator<Item = IoApic> + use<'a> {
        self.entries(IO).filter_map(|e| {
            Some(IoApic {
                id: *e.get(2)?,
                address: u32_at(e, 4).ok()?,
                first: u32_at(e, 8).ok()?,
            })
        })
    }
    /// Where an interrupt of the ISA bus arrives: as an override says, or
    /// at the input with its number, by edge and active high.
    #[must_use]
    pub fn isa(&self, irq: u8) -> Irq {
        let usual = Irq {
            gsi: irq.into(),
            trigger: Trigger {
                low: false,
                level: false,
            },
        };
        let said = |e: &[u8]| {
            let flags = *e.get(8)?;
            Some(Irq {
                gsi: u32_at(e, 4).ok()?,
                // 0 is what the bus has, 1 high or edge, 3 low or level.
                trigger: Trigger {
                    low: flags & 3 == 3,
                    level: flags >> 2 & 3 == 3,
                },
            })
        };
        let mut all = self
            .entries(OVERRIDE)
            .filter(|e| e.get(2..4) == Some(&[0, irq]));
        all.find_map(said).unwrap_or(usual)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::table;
    use std::vec::Vec;

    #[test]
    fn a_pc() {
        let mut b = 0xfee0_0000u32.to_le_bytes().to_vec();
        b.extend(1u32.to_le_bytes());
        // Two processors, one that is off, and a large x2APIC.
        b.extend([0, 8, 0, 0, 1, 0, 0, 0]);
        b.extend([0, 8, 1, 2, 1, 0, 0, 0]);
        b.extend([0, 8, 2, 4, 0, 0, 0, 0]);
        b.extend([9, 16, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 3, 0, 0, 0]);
        // The same as the second again.
        b.extend([9, 16, 0, 0, 2, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0]);
        b.extend([1, 12, 2, 0, 0, 0, 0xc0, 0xfe, 0, 0, 0, 0]);
        // The timer at input 2, and the SCI low and by level.
        b.extend([2, 10, 0, 0, 2, 0, 0, 0, 0, 0]);
        b.extend([2, 10, 0, 9, 9, 0, 0, 0, 0xf, 0]);
        let v = table(*b"APIC", &b);
        let m = Madt::parse(Table::parse(&v).unwrap()).unwrap();
        assert!(m.pics);
        assert_eq!(m.local, 0xfee0_0000);
        assert_eq!(m.cpus().collect::<Vec<_>>(), [0, 2, 0x100]);
        let io: Vec<_> = m.io_apics().collect();
        assert_eq!((io.len(), io[0].id, io[0].address), (1, 2, 0xfec0_0000));
        assert_eq!(m.isa(0).gsi, 2);
        assert!(m.isa(9).trigger.low && m.isa(9).trigger.level);
        assert_eq!((m.isa(1).gsi, m.isa(1).trigger.level), (1, false));
    }
    #[test]
    fn an_entry_without_length_ends_it() {
        let v = table(*b"APIC", &[0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0]);
        let m = Madt::parse(Table::parse(&v).unwrap()).unwrap();
        assert_eq!(m.cpus().count(), 0);
    }
}
