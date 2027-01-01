//! `MCFG`, `HPET`, `FACP` and `TPM2`.

use crate::{Error, HEADER_LEN, Table, u16_at, u32_at, u64_at};

/// A generic address (`struct acpi_generic_address`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gas {
    /// 0 for memory, 1 for a port, 2 for PCI configuration space.
    pub space: u8,
    /// Where.
    pub address: u64,
}
impl Gas {
    fn at(b: &[u8], at: usize) -> Result<Self, Error> {
        let address = u64_at(b, at + 4)?;
        Ok(Self {
            space: b[at],
            address,
        })
    }
}

/// Where the configuration space of some buses is in memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ecam {
    /// Address of bus 0, also if the first bus is another one.
    pub address: u64,
    /// PCI segment group.
    pub segment: u16,
    /// First bus.
    pub first: u8,
    /// Last bus, included.
    pub last: u8,
}

/// PCI Express memory mapped configuration (PCI Firmware 3.3 §4.1.2).
#[derive(Debug, Clone, Copy)]
pub struct Mcfg<'a>(&'a [u8]);
impl<'a> Mcfg<'a> {
    /// The table.
    pub fn parse(t: Table<'a>) -> Result<Self, Error> {
        t.of(*b"MCFG").map(Self)
    }
    /// All of its windows.
    pub fn windows(&self) -> impl Iterator<Item = Ecam> + use<'a> {
        let all = self.0.get(HEADER_LEN + 8..).unwrap_or(&[]);
        all.as_chunks::<16>().0.iter().filter_map(|e| {
            Some(Ecam {
                address: u64_at(e, 0).ok()?,
                segment: u16_at(e, 8).ok()?,
                first: e[10],
                last: e[11],
            })
        })
    }
}

/// The high precision event timer (IA-PC HPET 1.0a §3.2.4).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Hpet {
    /// `hpet_block`.
    pub id: u32,
    /// Its registers.
    pub address: Gas,
}
impl Hpet {
    /// linux: `acpi_parse_hpet`.
    pub fn parse(t: Table<'_>) -> Result<Self, Error> {
        let b = t.of(*b"HPET")?;
        Ok(Self {
            id: u32_at(b, 36)?,
            address: Gas::at(b, 40)?,
        })
    }
}

/// The fixed hardware (ACPI 6.5 §5.2.9).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fadt {
    /// Interrupt of ACPI events.
    pub sci: u16,
    /// Port of the 3.579545 MHz timer, or zero.
    pub pm_timer: u32,
    /// Whether that timer has 32 bits, otherwise 24.
    pub pm_timer_32: bool,
    /// What to write where to restart the machine.
    pub reset: Option<(Gas, u8)>,
    /// `IAPC_BOOT_ARCH`. Bit 1 says that there is an 8042.
    pub boot: u16,
    /// Hardware-reduced ACPI: none of the ports above exist.
    pub reduced: bool,
}
impl Fadt {
    /// linux: `acpi_parse_fadt`, `acpi_reset`. Old tables end earlier, and
    /// have no reset register then.
    pub fn parse(t: Table<'_>) -> Result<Self, Error> {
        let b = t.of(*b"FACP")?;
        let flags = u32_at(b, 112)?;
        let reset = Gas::at(b, 116).ok().zip(b.get(128).copied());
        Ok(Self {
            sci: u16_at(b, 46)?,
            pm_timer: u32_at(b, 76)?,
            pm_timer_32: flags & 1 << 8 != 0,
            reset: reset.filter(|(gas, _)| flags & 1 << 10 != 0 && gas.address != 0),
            boot: u16_at(b, 109)?,
            reduced: flags & 1 << 20 != 0,
        })
    }
}

/// How to talk to the TPM 2.0 (TCG ACPI Specification §8; Linux
/// `struct acpi_table_tpm2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tpm2 {
    /// Address of the control area, zero for a TIS.
    pub control: u64,
    /// `ACPI_TPM2_*`: 6 is a TIS, 7 a CRB.
    pub start: u32,
    /// Address and length of the area for the firmware's event log.
    pub log: Option<(u64, u32)>,
}
impl Tpm2 {
    /// linux: `check_acpi_tpm2`, `tpm_read_log_acpi`.
    pub fn parse(t: Table<'_>) -> Result<Self, Error> {
        let b = t.of(*b"TPM2")?;
        // Behind 12 bytes for the start method, if the table is that long.
        let log = u32_at(b, 64).ok().zip(u64_at(b, 68).ok());
        let log = log.filter(|(len, at)| *len > 0 && *at > 0);
        Ok(Self {
            control: u64_at(b, 40)?,
            start: u32_at(b, 48)?,
            log: log.map(|(len, at)| (at, len)),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::table;
    use std::{vec, vec::Vec};

    #[test]
    fn ecam() {
        let mut b = vec![0; 8];
        b.extend(0xf000_0000u64.to_le_bytes());
        b.extend([0, 0, 0, 0x3f, 0, 0, 0, 0]);
        let v = table(*b"MCFG", &b);
        let m = Mcfg::parse(Table::parse(&v).unwrap()).unwrap();
        let want = Ecam {
            address: 0xf000_0000,
            segment: 0,
            first: 0,
            last: 0x3f,
        };
        assert_eq!(m.windows().collect::<Vec<_>>(), [want]);
    }
    #[test]
    fn tpm() {
        let mut b = vec![0; 4];
        b.extend(0u64.to_le_bytes());
        b.extend(6u32.to_le_bytes());
        let v = table(*b"TPM2", &b);
        let t = Tpm2::parse(Table::parse(&v).unwrap()).unwrap();
        assert_eq!((t.start, t.control, t.log), (6, 0, None));
        b.extend([0; 12]);
        b.extend(0x1_0000u32.to_le_bytes());
        b.extend(0x7000_0000u64.to_le_bytes());
        let v = table(*b"TPM2", &b);
        let t = Tpm2::parse(Table::parse(&v).unwrap()).unwrap();
        assert_eq!(t.log, Some((0x7000_0000, 0x1_0000)));
        let other = Hpet::parse(Table::parse(&v).unwrap());
        assert_eq!(other, Err(Error::Signature(*b"TPM2")));
    }
    #[test]
    fn fixed_hardware() {
        let mut b = vec![0; 129 - HEADER_LEN];
        let mut put = |at: usize, v: &[u8]| {
            b[at - HEADER_LEN..at - HEADER_LEN + v.len()].copy_from_slice(v);
        };
        put(46, &[9]);
        put(76, &0x1808u32.to_le_bytes());
        put(109, &[2]);
        put(112, &(1u32 << 8 | 1 << 10).to_le_bytes());
        put(116, &[1]);
        put(120, &0xcf9u64.to_le_bytes());
        put(128, &[6]);
        let v = table(*b"FACP", &b);
        let f = Fadt::parse(Table::parse(&v).unwrap()).unwrap();
        let port = Gas {
            space: 1,
            address: 0xcf9,
        };
        assert_eq!(f.reset, Some((port, 6)));
        assert_eq!((f.sci, f.pm_timer, f.pm_timer_32), (9, 0x1808, true));
        assert!(!f.reduced && f.boot & 2 != 0);
    }
}
