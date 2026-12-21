//! Host capabilities and per-transfer metadata.
//!
//! linux: `ufshcd_hba_init_crypto_qti_spec()`,
//! `cqhci_crypto_qti_keyslot_program()`, `get_data_unit_size_mask()`.

use crate::{Invalid, Result, Unsupported, read, regs};
use hw::Mmio;

/// Index into the host's AES-XTS-256 capability table and its supported
/// data unit size bit. Pass both to the external provisioning service.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Binding {
    /// Zero-based logical keyslot.
    pub slot: u8,
    /// Crypto capability index (not a keyslot).
    pub capability: u8,
    /// One bit for the requested data-unit size.
    pub size_mask: u8,
}

/// Metadata for an encrypted I/O. The caller guarantees that this slot
/// is provisioned and stays live until completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Context {
    /// Logical keyslot.
    pub slot: u8,
    /// Size in bytes as supplied to the provisioning service.
    pub data_unit: u32,
    /// First logical data-unit number.
    pub dun: u64,
}

/// Encode one of the eight legal sizes, 512 B through 64 KiB.
#[inline]
pub const fn size_mask(bytes: u32) -> Option<u8> {
    if bytes >= 512 && bytes <= 65_536 && bytes.is_power_of_two() {
        Some((bytes >> 9) as u8)
    } else {
        None
    }
}

/// Summary of the host's CCAP and CRYPTOCAP array. Each supported
/// data-unit size selects its first matching AES-XTS-256 capability.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile {
    slots: u16,
    address: u16,
    indices: [u8; 8],
}

impl Profile {
    /// Read the capability array after testing CAP.CS on the host.
    /// Map through offset 0x4ff to accommodate the maximum array.
    pub fn discover<M: Mmio>(host: &M) -> Result<Self> {
        let ccap = read(host, regs::CCAP)?;
        let mut p = Self::new(ccap);
        for index in 0..ccap as u8 {
            let r = regs::CRYPTOCAP.at(usize::from(index), 4);
            p.include(index, read(host, r)?);
        }
        if p.indices == [u8::MAX; 8] {
            return Err(Unsupported::Algorithm.into());
        }
        Ok(p)
    }

    pub(crate) const fn new(ccap: u32) -> Self {
        Self {
            slots: 1 + ((ccap >> 8) & 0xff) as u16,
            address: ((ccap >> 24) << 8) as u16,
            indices: [u8::MAX; 8],
        }
    }

    pub(crate) fn include(&mut self, index: u8, cap: u32) {
        // AES-XTS (algorithm 0), 256-bit key size (3).
        if cap & 0x00ff_00ff == 0x0003_0000 {
            for (i, entry) in self.indices.iter_mut().enumerate() {
                if *entry == u8::MAX && cap & (1 << (8 + i)) != 0 {
                    *entry = index;
                }
            }
        }
    }

    /// Logical slots advertised by the controller (one through 256).
    pub const fn slots(self) -> u16 {
        self.slots
    }
    /// Byte offset of the configuration table for the secure provider.
    pub const fn table_offset(self) -> u16 {
        self.address
    }

    /// Describe a slot for the external key manager.
    #[inline]
    pub fn binding(&self, slot: u8, data_unit: u32) -> Result<Binding> {
        if u16::from(slot) >= self.slots {
            return Err(Invalid::Slot(slot).into());
        }
        let mask = size_mask(data_unit).ok_or(Invalid::DataUnit(data_unit))?;
        let capability = self.indices[mask.trailing_zeros() as usize];
        if capability == u8::MAX {
            return Err(Invalid::DataUnit(data_unit).into());
        }
        Ok(Binding {
            slot,
            capability,
            size_mask: mask,
        })
    }

    /// Check the entire DUN range before publishing a descriptor. UFS
    /// accepts 64-bit DUNs, CQHCI permits 32 bits.
    #[inline]
    pub fn check_io(&self, context: Context, length: u32, max_dun: u64) -> Result<()> {
        self.binding(context.slot, context.data_unit)?;
        // binding established that data_unit is a nonzero power of two.
        if length == 0 || length & (context.data_unit - 1) != 0 {
            return Err(Invalid::Length(length).into());
        }
        let units = length >> context.data_unit.trailing_zeros();
        if context
            .dun
            .checked_add(u64::from(units - 1))
            .is_none_or(|end| end > max_dun)
        {
            return Err(Invalid::Dun.into());
        }
        Ok(())
    }
}
