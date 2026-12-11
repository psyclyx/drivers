//! What the ID registers say the SMMU can do, decoded once at attach
//! (Linux `arm_smmu_device_hw_probe()`, `arm_smmu_get_httu()`, then
//! `arm_smmu_device_iidr_probe()`).
//!
//! A pure function of `IDR0`, `IDR1`, `IDR3`, `IDR5`, `IIDR` and the
//! firmware's word, so a caller can decode a captured register dump, and a
//! proof can cover every value.

use crate::error::Unsupported;
use crate::quirks::{Firmware, Options, apply_iidr_errata};
use crate::regs::{
    IDR0_HTTU_ACCESS, IDR0_HTTU_ACCESS_DIRTY, IDR0_HTTU_ACCESS_DIRTY_HAFT, IDR0_ST_LVL_2LVL,
    IDR0_STALL_MODEL_FORCE, IDR0_STALL_MODEL_STALL, IDR0_TTENDIAN_LE, IDR0_TTENDIAN_MIXED,
    IDR0_TTF_AARCH64, IDR5_VAX_52_BIT, Idr0, Idr1, Idr3, Idr5, Iidr,
};
use crate::wire::ste::{STRTAB_SPLIT, StreamOpts};

hw::flags! {
    /// What the SMMU offers (`ARM_SMMU_FEAT_*`, bit-compatible).
    pub struct Features(u32) {
        /// Two-level stream tables.
        TWO_LVL_STRTAB = 0, "ARM_SMMU_FEAT_2_LVL_STRTAB";
        /// Two-level CD tables.
        TWO_LVL_CDTAB = 1, "ARM_SMMU_FEAT_2_LVL_CDTAB";
        /// Little-endian translation tables.
        TT_LE = 2, "ARM_SMMU_FEAT_TT_LE";
        /// Big-endian translation tables.
        TT_BE = 3, "ARM_SMMU_FEAT_TT_BE";
        /// PCIe Page Request Interface (the PRI queue).
        PRI = 4, "ARM_SMMU_FEAT_PRI";
        /// PCIe Address Translation Services.
        ATS = 5, "ARM_SMMU_FEAT_ATS";
        /// `CMD_SYNC` can send a wake-up event.
        SEV = 6, "ARM_SMMU_FEAT_SEV";
        /// MSIs.
        MSI = 7, "ARM_SMMU_FEAT_MSI";
        /// Coherent table walks and queue accesses (from firmware).
        COHERENCY = 8, "ARM_SMMU_FEAT_COHERENCY";
        /// Stage-1 translation.
        TRANS_S1 = 9, "ARM_SMMU_FEAT_TRANS_S1";
        /// Stage-2 translation.
        TRANS_S2 = 10, "ARM_SMMU_FEAT_TRANS_S2";
        /// Stalling faults.
        STALLS = 11, "ARM_SMMU_FEAT_STALLS";
        /// Hypervisor stage 1 (EL2) contexts.
        HYP = 12, "ARM_SMMU_FEAT_HYP";
        /// Stalls are forced on.
        STALL_FORCE = 13, "ARM_SMMU_FEAT_STALL_FORCE";
        /// 52-bit virtual addresses.
        VAX = 14, "ARM_SMMU_FEAT_VAX";
        /// Range invalidation (`IDR3.RIL`).
        RANGE_INV = 15, "ARM_SMMU_FEAT_RANGE_INV";
        /// Broadcast TLB maintenance.
        BTM = 16, "ARM_SMMU_FEAT_BTM";
        /// Shared virtual addressing.
        SVA = 17, "ARM_SMMU_FEAT_SVA";
        /// The EL2-E2H stream world.
        E2H = 18, "ARM_SMMU_FEAT_E2H";
        /// Nested (stage 1 + stage 2) translation.
        NESTING = 19, "ARM_SMMU_FEAT_NESTING";
        /// `SHCFG` override (`IDR1.ATTR_TYPES_OVR`).
        ATTR_TYPES_OVR = 20, "ARM_SMMU_FEAT_ATTR_TYPES_OVR";
        /// Hardware access flag updates.
        HA = 21, "ARM_SMMU_FEAT_HA";
        /// Hardware dirty state updates.
        HD = 22, "ARM_SMMU_FEAT_HD";
        /// Stage-2 forced write-back.
        S2FWB = 23, "ARM_SMMU_FEAT_S2FWB";
        /// Break-before-make level 2.
        BBML2 = 24, "ARM_SMMU_FEAT_BBML2";
        /// Hardware access flag for table descriptors.
        HAFT = 25, "ARM_SMMU_FEAT_HAFT";
        /// 52-bit addresses with 4K/16K granules.
        DS = 26, "ARM_SMMU_FEAT_DS";
    }
}

/// `SZ_4K | SZ_2M | SZ_1G`: what a 4 KiB granule can map.
pub const PGSIZE_4K: u64 = (1 << 12) | (1 << 21) | (1 << 30);
/// `SZ_16K | SZ_32M`.
pub const PGSIZE_16K: u64 = (1 << 14) | (1 << 25);
/// `SZ_64K | SZ_512M`.
pub const PGSIZE_64K: u64 = (1 << 16) | (1 << 29);

/// The SMMU's capabilities.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Caps {
    /// Features, after the `IIDR` errata.
    pub features: Features,
    /// Options (firmware's plus the `IIDR` errata's).
    pub options: Options,
    /// ASID bits (8 or 16).
    pub asid_bits: u8,
    /// VMID bits (8 or 16).
    pub vmid_bits: u8,
    /// StreamID bits (`IDR1.SIDSIZE`).
    pub sid_bits: u8,
    /// SubstreamID bits (`IDR1.SSIDSIZE`).
    pub ssid_bits: u8,
    /// log2 of the largest command queue (`IDR1.CMDQS`).
    pub cmdq_shift: u8,
    /// log2 of the largest event queue (`IDR1.EVTQS`).
    pub evtq_shift: u8,
    /// log2 of the largest PRI queue (`IDR1.PRIQS`).
    pub priq_shift: u8,
    /// Output address bits (`IDR5.OAS`; 48 when unknown).
    pub oas: u8,
    /// Mappable page sizes (`smmu->pgsize_bitmap`).
    pub pgsize_bitmap: u64,
    /// Outstanding stalls (`IDR5.STALL_MAX`).
    pub stall_max: u16,
    /// The raw `IIDR`.
    pub iidr: u32,
}

/// The ID registers `Caps::decode` reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IdRegs {
    /// `IDR0`.
    pub idr0: u32,
    /// `IDR1`.
    pub idr1: u32,
    /// `IDR3`.
    pub idr3: u32,
    /// `IDR5`.
    pub idr5: u32,
    /// `IIDR`.
    pub iidr: u32,
}

impl Caps {
    /// `arm_smmu_device_hw_probe()` over register values, for an SMMU
    /// whose firmware says `fw` and whose options are `options`.
    pub fn decode(id: IdRegs, fw: &Firmware<'_>, options: Options) -> Result<Self, Unsupported> {
        let idr0 = Idr0(id.idr0);
        let mut f = Features::NONE;
        if fw.coherent {
            f = f.with(Features::COHERENCY);
        }

        // 2-level structures
        if idr0.get(Idr0::ST_LVL) == IDR0_ST_LVL_2LVL {
            f = f.with(Features::TWO_LVL_STRTAB);
        }
        if idr0.is_set(Idr0::CD2L) {
            f = f.with(Features::TWO_LVL_CDTAB);
        }
        // "We currently require the same endianness as the CPU"
        match idr0.get(Idr0::TTENDIAN) {
            IDR0_TTENDIAN_MIXED => f = f.with(Features::TT_LE).with(Features::TT_BE),
            IDR0_TTENDIAN_LE => f = f.with(Features::TT_LE),
            e => return Err(Unsupported::Endianness { ttendian: e }),
        }
        for (bit, feat) in [
            (Idr0::PRI, Features::PRI),
            (Idr0::ATS, Features::ATS),
            (Idr0::SEV, Features::SEV),
            (Idr0::MSI, Features::MSI),
            (Idr0::S1P, Features::TRANS_S1),
            (Idr0::S2P, Features::TRANS_S2),
        ] {
            if idr0.is_set(bit) {
                f = f.with(feat);
            }
        }
        if idr0.is_set(Idr0::HYP) {
            f = f.with(Features::HYP);
            if fw.host_vhe {
                f = f.with(Features::E2H);
            }
        }
        // arm_smmu_get_httu(): the hardware's word (DT); IORT's override
        // would only warn on a mismatch.
        match idr0.get(Idr0::HTTU) {
            IDR0_HTTU_ACCESS_DIRTY_HAFT => {
                f = f.with(Features::HAFT).with(Features::HD).with(Features::HA);
            }
            IDR0_HTTU_ACCESS_DIRTY => f = f.with(Features::HD).with(Features::HA),
            IDR0_HTTU_ACCESS => f = f.with(Features::HA),
            _ => {}
        }
        match idr0.get(Idr0::STALL_MODEL) {
            IDR0_STALL_MODEL_FORCE => f = f.with(Features::STALL_FORCE).with(Features::STALLS),
            IDR0_STALL_MODEL_STALL => f = f.with(Features::STALLS),
            _ => {}
        }
        if !idr0.is_set(Idr0::S1P) && !idr0.is_set(Idr0::S2P) {
            return Err(Unsupported::NoTranslation);
        }
        // "We only support the AArch64 table format at present"
        if idr0.get(Idr0::TTF) & IDR0_TTF_AARCH64 == 0 {
            return Err(Unsupported::TableFormat);
        }
        let asid_bits = if idr0.is_set(Idr0::ASID16) { 16 } else { 8 };
        let vmid_bits = if idr0.is_set(Idr0::VMID16) { 16 } else { 8 };

        let idr1 = Idr1(id.idr1);
        if idr1.is_set(Idr1::TABLES_PRESET)
            || idr1.is_set(Idr1::QUEUES_PRESET)
            || idr1.is_set(Idr1::REL)
        {
            return Err(Unsupported::Embedded);
        }
        if idr1.is_set(Idr1::ATTR_TYPES_OVR) {
            f = f.with(Features::ATTR_TYPES_OVR);
        }
        if options.contains(Options::OVR_INSTCFG_DATA) && !idr1.is_set(Idr1::ATTR_PERMS_OVR) {
            return Err(Unsupported::InstcfgOverride);
        }
        let sid_bits = idr1.get(Idr1::SIDSIZE) as u8;
        // "If the SMMU supports fewer bits than would fill a single L2
        // stream table, use a linear table instead."
        if sid_bits <= STRTAB_SPLIT {
            f = f.without(Features::TWO_LVL_STRTAB);
        }

        let idr3 = Idr3(id.idr3);
        if idr3.is_set(Idr3::RIL) {
            f = f.with(Features::RANGE_INV);
        }
        if idr3.is_set(Idr3::FWB) {
            f = f.with(Features::S2FWB);
        }
        if idr3.get(Idr3::BBM) == 2 {
            f = f.with(Features::BBML2);
        }

        let idr5 = Idr5(id.idr5);
        if idr5.is_set(Idr5::DS) {
            f = f.with(Features::DS);
        }
        let mut pgsize_bitmap = 0;
        if idr5.is_set(Idr5::GRAN64K) {
            pgsize_bitmap |= PGSIZE_64K;
        }
        if idr5.is_set(Idr5::GRAN16K) {
            pgsize_bitmap |= PGSIZE_16K;
        }
        if idr5.is_set(Idr5::GRAN4K) {
            pgsize_bitmap |= PGSIZE_4K;
        }
        if idr5.get(Idr5::VAX) == IDR5_VAX_52_BIT {
            f = f.with(Features::VAX);
        }
        let oas = match idr5.get(Idr5::OAS) {
            0 => 32,
            1 => 36,
            2 => 40,
            3 => 42,
            4 => 44,
            6 => {
                pgsize_bitmap |= 1 << 42;
                52
            }
            // "unknown output address size. Truncating to 48-bit"
            _ => 48,
        };
        if f.contains(Features::TRANS_S1) && f.contains(Features::TRANS_S2) {
            f = f.with(Features::NESTING);
        }

        let iidr = Iidr(id.iidr);
        let (features, options) = apply_iidr_errata(iidr, f, options);
        Ok(Self {
            features,
            options,
            asid_bits,
            vmid_bits,
            sid_bits,
            ssid_bits: idr1.get(Idr1::SSIDSIZE) as u8,
            cmdq_shift: idr1.get(Idr1::CMDQS) as u8,
            evtq_shift: idr1.get(Idr1::EVTQS) as u8,
            priq_shift: idr1.get(Idr1::PRIQS) as u8,
            oas,
            pgsize_bitmap,
            stall_max: idr5.get(Idr5::STALL_MAX) as u16,
            iidr: id.iidr,
        })
    }

    /// The feature bits an STE's encoding depends on (for a master
    /// without stalls enabled, as every master here is).
    #[must_use]
    pub const fn stream_opts(&self) -> StreamOpts {
        StreamOpts {
            attr_types_ovr: self.features.contains(Features::ATTR_TYPES_OVR),
            s1stalld: self.features.contains(Features::STALLS),
            instcfg_data: self.options.contains(Options::OVR_INSTCFG_DATA),
            e2h: self.features.contains(Features::E2H),
        }
    }

    /// The input address size of a stage-1 domain with a 4 KiB granule:
    /// Linux's `min(48 or 52 with VAX, VA_BITS)`, held at 48 because 52-bit
    /// input needs `DS`, which this driver does not use.
    #[must_use]
    pub const fn s1_ias(&self) -> u8 {
        48
    }

    /// The output address size a stage-1 domain uses (`smmu->oas`), held
    /// at 48 for the same reason.
    #[must_use]
    pub const fn s1_oas(&self) -> u8 {
        if self.oas > 48 { 48 } else { self.oas }
    }

    /// Is the page-1 register block in page 0?
    #[must_use]
    pub const fn page1(&self) -> usize {
        crate::regs::page1(self.options.contains(Options::PAGE0_REGS_ONLY))
    }

    /// Is there a 4 KiB granule?
    #[must_use]
    pub const fn has_4k(&self) -> bool {
        self.pgsize_bitmap & (1 << 12) != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// What QEMU 11's `-M virt,iommu=smmuv3` reports (read by the
    /// `smmu_v3_translate_nvme` scenario).
    pub(crate) const QEMU: IdRegs = IdRegs {
        idr0: 0x0d44_101b,
        idr1: 0x0273_0010,
        idr3: 0x0000_1414,
        idr5: 0x0000_0074,
        iidr: 0,
    };

    #[test]
    fn decodes_qemu() {
        let c = Caps::decode(QEMU, &Firmware::default(), Options::NONE).unwrap();
        for f in [
            Features::TWO_LVL_STRTAB,
            Features::TT_LE,
            Features::TRANS_S1,
            Features::TRANS_S2,
            Features::NESTING,
            Features::RANGE_INV,
        ] {
            assert!(c.features.contains(f), "{f:?}");
        }
        assert!(!c.features.contains(Features::STALLS));
        assert_eq!(
            (c.sid_bits, c.cmdq_shift, c.evtq_shift, c.oas, c.asid_bits),
            (16, 19, 19, 44, 16)
        );
        assert!(c.has_4k());
        assert_eq!(c.page1(), 0x1_0000);
        assert!(!c.stream_opts().s1stalld);
    }

    #[test]
    fn linux_refusals() {
        let fw = Firmware::default();
        let no_trans = IdRegs {
            idr0: QEMU.idr0 & !3,
            ..QEMU
        };
        assert_eq!(
            Caps::decode(no_trans, &fw, Options::NONE),
            Err(Unsupported::NoTranslation)
        );
        let be = IdRegs {
            idr0: QEMU.idr0 | (3 << 21),
            ..QEMU
        };
        assert_eq!(
            Caps::decode(be, &fw, Options::NONE),
            Err(Unsupported::Endianness { ttendian: 3 })
        );
        let aa32 = IdRegs {
            idr0: QEMU.idr0 & !(3 << 2),
            ..QEMU
        };
        assert_eq!(
            Caps::decode(aa32, &fw, Options::NONE),
            Err(Unsupported::TableFormat)
        );
        let preset = IdRegs {
            idr1: QEMU.idr1 | (1 << 29),
            ..QEMU
        };
        assert_eq!(
            Caps::decode(preset, &fw, Options::NONE),
            Err(Unsupported::Embedded)
        );
        assert_eq!(
            Caps::decode(QEMU, &fw, Options::OVR_INSTCFG_DATA),
            Err(Unsupported::InstcfgOverride)
        );
        let small = IdRegs {
            idr1: (QEMU.idr1 & !0x3f) | 8,
            ..QEMU
        };
        let c = Caps::decode(small, &fw, Options::NONE).unwrap();
        assert!(!c.features.contains(Features::TWO_LVL_STRTAB));
    }

    proptest! {
        /// Any register values decode without panicking, and what decodes
        /// keeps Linux's invariants.
        #[test]
        fn decode_is_total(idr0 in any::<u32>(), idr1 in any::<u32>(), idr3 in any::<u32>(), idr5 in any::<u32>(), iidr in any::<u32>()) {
            let id = IdRegs { idr0, idr1, idr3, idr5, iidr };
            if let Ok(c) = Caps::decode(id, &Firmware::default(), Options::NONE) {
                prop_assert!(c.features.intersects(Features::TRANS_S1 | Features::TRANS_S2));
                prop_assert!(c.features.contains(Features::TT_LE));
                prop_assert!(!c.features.contains(Features::TWO_LVL_STRTAB) || c.sid_bits > STRTAB_SPLIT);
                prop_assert!([32, 36, 40, 42, 44, 48, 52].contains(&c.oas));
                prop_assert!(c.s1_oas() <= 48);
            }
        }
    }
}
