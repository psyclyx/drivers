//! Linux's device table as data: `megasas_pci_table[]`, the adapter type
//! of `megasas_set_adapter_type()`, the instance template
//! `megasas_init_fw()` picks per device id, and the few id-keyed
//! decisions scattered through `megaraid_sas_base.c`.
//!
//! The four MFI chips (xscale, ppc, gen2, skinny) drive one register set
//! with different constants: which register holds the firmware status,
//! how a frame address is posted, which bits mean "reply" and how they
//! are acknowledged. Those are rows of [`CHIPS`], one per Linux
//! `megasas_instance_template_*`, resolved once at attach.

use hw::{Mmio, PciId, PciKey, Reg};

use crate::regs::{
    DIAG_WRITE_SEQUENCE, DOORBELL, FUSION_HOST_DIAG, FUSION_SEQ_OFFSET, FwStatus, HOST_DIAG,
    HostDiag, INBOUND_DOORBELL, MFI_FUSION_ENABLE_INTERRUPT_MASK,
    MFI_G2_OUTBOUND_DOORBELL_CHANGE_INTERRUPT, MFI_GEN2_ENABLE_INTERRUPT_MASK,
    MFI_INTR_FLAG_FIRMWARE_STATE_CHANGE, MFI_INTR_FLAG_REPLY_MESSAGE, MFI_OB_INTR_STATUS_MASK,
    MFI_REPLY_1078_MESSAGE_INTERRUPT, MFI_SKINNY_ENABLE_INTERRUPT_MASK,
    MFI_XSCALE_OMR0_CHANGE_INTERRUPT, MPI2_WRITE_SEQUENCE, OUTBOUND_DOORBELL_CLEAR,
    OUTBOUND_INTR_STATUS, OUTBOUND_MSG_0, OUTBOUND_SCRATCH_PAD_0, SEQ_OFFSET,
};

/// `PCI_VENDOR_ID_LSI_LOGIC`.
pub const LSI_LOGIC: u16 = 0x1000;

/// Device ids (`megaraid_sas.h`, `pci_ids.h`).
pub mod id {
    /// `PCI_DEVICE_ID_LSI_SAS1064R`.
    pub const SAS1064R: u16 = 0x0411;
    /// `PCI_DEVICE_ID_LSI_SAS1078R`.
    pub const SAS1078R: u16 = 0x0060;
    /// `PCI_DEVICE_ID_LSI_SAS1078DE`.
    pub const SAS1078DE: u16 = 0x007c;
    /// `PCI_DEVICE_ID_LSI_VERDE_ZCR`.
    pub const VERDE_ZCR: u16 = 0x0413;
    /// `PCI_DEVICE_ID_LSI_SAS1078GEN2`.
    pub const SAS1078GEN2: u16 = 0x0078;
    /// `PCI_DEVICE_ID_LSI_SAS0079GEN2` (QEMU's `megasas-gen2`).
    pub const SAS0079GEN2: u16 = 0x0079;
    /// `PCI_DEVICE_ID_LSI_SAS0073SKINNY`.
    pub const SAS0073SKINNY: u16 = 0x0073;
    /// `PCI_DEVICE_ID_LSI_SAS0071SKINNY`.
    pub const SAS0071SKINNY: u16 = 0x0071;
    /// `PCI_DEVICE_ID_DELL_PERC5` (vendor Dell).
    pub const DELL_PERC5: u16 = 0x0015;
    /// `PCI_DEVICE_ID_LSI_FUSION`.
    pub const FUSION: u16 = 0x005b;
    /// `PCI_DEVICE_ID_LSI_PLASMA`.
    pub const PLASMA: u16 = 0x002f;
    /// `PCI_DEVICE_ID_LSI_INVADER`.
    pub const INVADER: u16 = 0x005d;
    /// `PCI_DEVICE_ID_LSI_FURY`.
    pub const FURY: u16 = 0x005f;
    /// `PCI_DEVICE_ID_LSI_INTRUDER`.
    pub const INTRUDER: u16 = 0x00ce;
    /// `PCI_DEVICE_ID_LSI_INTRUDER_24`.
    pub const INTRUDER_24: u16 = 0x00cf;
    /// `PCI_DEVICE_ID_LSI_CUTLASS_52`.
    pub const CUTLASS_52: u16 = 0x0052;
    /// `PCI_DEVICE_ID_LSI_CUTLASS_53`.
    pub const CUTLASS_53: u16 = 0x0053;
    /// `PCI_DEVICE_ID_LSI_VENTURA`.
    pub const VENTURA: u16 = 0x0014;
    /// `PCI_DEVICE_ID_LSI_CRUSADER`.
    pub const CRUSADER: u16 = 0x0015;
    /// `PCI_DEVICE_ID_LSI_HARPOON`.
    pub const HARPOON: u16 = 0x0016;
    /// `PCI_DEVICE_ID_LSI_TOMCAT`.
    pub const TOMCAT: u16 = 0x0017;
    /// `PCI_DEVICE_ID_LSI_VENTURA_4PORT`.
    pub const VENTURA_4PORT: u16 = 0x001b;
    /// `PCI_DEVICE_ID_LSI_CRUSADER_4PORT`.
    pub const CRUSADER_4PORT: u16 = 0x001c;
    /// `PCI_DEVICE_ID_LSI_AERO_10E0`..`10E7`.
    pub const AERO: [u16; 8] = [
        0x10e0, 0x10e1, 0x10e2, 0x10e3, 0x10e4, 0x10e5, 0x10e6, 0x10e7,
    ];
}

/// `enum MR_ADAPTER_TYPE` (`megasas_set_adapter_type()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AdapterType {
    /// `MFI_SERIES`: the frame interface this crate drives.
    Mfi,
    /// `THUNDERBOLT_SERIES` (Fusion, Plasma).
    Thunderbolt,
    /// `INVADER_SERIES`.
    Invader,
    /// `VENTURA_SERIES`.
    Ventura,
    /// `AERO_SERIES`.
    Aero,
}

/// Which `megasas_instance_template_*` drives the chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Chip {
    /// `megasas_instance_template_xscale` (1064R, PERC5, VERDE_ZCR).
    Xscale,
    /// `megasas_instance_template_ppc` (1078R, 1078DE).
    Ppc,
    /// `megasas_instance_template_gen2` (1078GEN2, 0079GEN2).
    Gen2,
    /// `megasas_instance_template_skinny` (0073, 0071).
    Skinny,
    /// `megasas_instance_template_fusion` (Thunderbolt and later): MPT
    /// request descriptors instead of MFI frame posts.
    Fusion,
}

hw::flags! {
    /// Device-id-keyed decisions outside the instance template.
    pub struct Quirks(u8) {
        /// `instance->pd_list_not_supported = 1`: the xscale default; the
        /// PD list DCMD is not sent.
        PD_LIST_NOT_SUPPORTED = 0, "pd_list_not_supported";
        /// The consumer index carries `MEGASAS_ADPRESET_INPROG_SIGN` while
        /// an adapter reset runs (1064R, PERC5, VERDE_ZCR), and the reset
        /// leaves consumer = producer instead of zeroing both.
        ADPRESET_INPROG_SIGN = 1, "MEGASAS_ADPRESET_INPROG_SIGN";
    }
}

/// A `megasas_pci_table[]` row resolved: what the driver needs to know
/// about a device id.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    /// The adapter generation.
    pub adapter: AdapterType,
    /// The register template.
    pub chip: Chip,
    /// Id-keyed decisions.
    pub quirks: Quirks,
}

/// `megasas_pci_table[]` with `megasas_set_adapter_type()` and
/// `megasas_init_fw()`'s template choice. `None` if Linux would not bind.
#[must_use]
pub fn board_for(key: PciKey) -> Option<Board> {
    let PciId { vendor, device } = key.id;
    let mfi = |chip, quirks| Board {
        adapter: AdapterType::Mfi,
        chip,
        quirks,
    };
    let fusion = |adapter| Board {
        adapter,
        chip: Chip::Fusion,
        quirks: Quirks::NONE,
    };
    let xscale = Quirks(Quirks::PD_LIST_NOT_SUPPORTED.0 | Quirks::ADPRESET_INPROG_SIGN.0);
    if vendor == hw::pci::vendor::DELL {
        return (device == id::DELL_PERC5).then(|| mfi(Chip::Xscale, xscale));
    }
    if vendor != LSI_LOGIC {
        return None;
    }
    Some(match device {
        id::SAS1064R | id::VERDE_ZCR => mfi(Chip::Xscale, xscale),
        id::SAS1078R | id::SAS1078DE => mfi(Chip::Ppc, Quirks::NONE),
        id::SAS1078GEN2 | id::SAS0079GEN2 => mfi(Chip::Gen2, Quirks::NONE),
        id::SAS0073SKINNY | id::SAS0071SKINNY => mfi(Chip::Skinny, Quirks::NONE),
        id::FUSION | id::PLASMA => fusion(AdapterType::Thunderbolt),
        id::INVADER
        | id::FURY
        | id::INTRUDER
        | id::INTRUDER_24
        | id::CUTLASS_52
        | id::CUTLASS_53 => fusion(AdapterType::Invader),
        id::VENTURA
        | id::CRUSADER
        | id::HARPOON
        | id::TOMCAT
        | id::VENTURA_4PORT
        | id::CRUSADER_4PORT => fusion(AdapterType::Ventura),
        // linux: megasas_probe_one(): 10E0/3/4/7 are "in non secure mode"
        // and refused; megasas_set_adapter_type(): 10E1/2/5/6 are Aero.
        0x10e1 | 0x10e2 | 0x10e5 | 0x10e6 => fusion(AdapterType::Aero),
        _ => return None,
    })
}

/// How a chip takes a frame address (`fire_cmd`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fire {
    /// `megasas_fire_cmd_xscale()`: `(addr >> 3) | count` to
    /// `inbound_queue_port`.
    Shifted,
    /// `megasas_fire_cmd_ppc()`/`_gen2()`: `addr | (count << 1) | 1` to
    /// `inbound_queue_port`.
    Tagged,
    /// `megasas_fire_cmd_skinny()`: the upper half to
    /// `inbound_high_queue_port`, then `low | (count << 1) | 1` to
    /// `inbound_low_queue_port`.
    Split,
    /// Fusion: an MFA request descriptor (`MEGASAS_REQ_DESCRIPT_FLAGS_MFA`
    /// in the low byte of the frame address) written as one 64-bit store
    /// to `inbound_low_queue_port` (`megasas_write_64bit_req_desc()`):
    /// how `megasas_ioc_init_fusion()` posts its INIT frame.
    Descriptor,
}

/// How a chip's interrupt status is read and acknowledged (`clear_intr`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ack {
    /// xscale: write the status back to `outbound_intr_status` if ours.
    StatusIfOurs,
    /// ppc: write the status to `outbound_doorbell_clear`, always.
    DoorbellClearAlways,
    /// gen2: write the status to `outbound_doorbell_clear` if ours.
    DoorbellClearIfOurs,
    /// skinny: write the status back to `outbound_intr_status` if ours.
    SkinnyStatus,
    /// Fusion (`megasas_clear_intr_fusion()`): bit 0 is written back;
    /// any bit of `MFI_FUSION_ENABLE_INTERRUPT_MASK` is ours.
    Fusion,
}

/// How a chip is reset (`adp_reset`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AdpReset {
    /// `megasas_adp_reset_gen2()` through these sequence and diagnostic
    /// registers (gen2: `seq_offset`/`host_diag`; skinny: the Fusion pair).
    Diag {
        /// The write sequence register.
        seq: Reg<u32>,
        /// The diagnostic register.
        diag: Reg<HostDiag>,
        /// The unlock keys written to `seq`.
        keys: &'static [u32],
        /// `megasas_adp_reset_fusion()`'s timing: no pause after the keys,
        /// [`Timeouts::fusion_reset_settle`](crate::ctrl::Timeouts::fusion_reset_settle)
        /// after the reset bit, then a wait for the firmware to pass
        /// `FW_INIT`; otherwise `megasas_adp_reset_gen2()`'s.
        fusion: bool,
    },
    /// `megasas_adp_reset_xscale()`: a doorbell write and a handshake in
    /// configuration space (`MFI_1068_PCSR_OFFSET`); not implemented.
    ConfigSpace,
}

/// One `megasas_instance_template_*` as data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChipInfo {
    /// The template.
    pub chip: Chip,
    /// `read_fw_status_reg`.
    pub status: Reg<FwStatus>,
    /// Where `megasas_transition_to_ready()` writes the MFI_INIT_* flags
    /// (skinny: `doorbell`, the rest: `inbound_doorbell`).
    pub init_doorbell: Reg<u32>,
    /// `fire_cmd`.
    pub fire: Fire,
    /// `enable_intr`: clear the outbound doorbell first (ppc, gen2).
    pub enable_clears_doorbell: bool,
    /// `enable_intr`: mask everything first (skinny).
    pub enable_masks_first: bool,
    /// `enable_intr`: write all ones to `outbound_intr_status` first
    /// (Fusion: "also clear intr on enable").
    pub enable_clears_status: bool,
    /// `enable_intr`: the mask written (set bits mask).
    pub enable_mask: u32,
    /// `disable_intr`: the mask written.
    pub disable_mask: u32,
    /// `clear_intr`.
    pub ack: Ack,
    /// `adp_reset`.
    pub reset: AdpReset,
}

/// The four MFI templates.
pub const CHIPS: [ChipInfo; 4] = [
    ChipInfo {
        chip: Chip::Xscale,
        status: OUTBOUND_MSG_0,
        init_doorbell: INBOUND_DOORBELL,
        fire: Fire::Shifted,
        enable_clears_doorbell: false,
        enable_masks_first: false,
        enable_clears_status: false,
        enable_mask: 0,
        disable_mask: 0x1f,
        ack: Ack::StatusIfOurs,
        reset: AdpReset::ConfigSpace,
    },
    ChipInfo {
        chip: Chip::Ppc,
        status: OUTBOUND_SCRATCH_PAD_0,
        init_doorbell: INBOUND_DOORBELL,
        fire: Fire::Tagged,
        enable_clears_doorbell: true,
        enable_masks_first: false,
        enable_clears_status: false,
        enable_mask: !0x8000_0000,
        disable_mask: 0xffff_ffff,
        ack: Ack::DoorbellClearAlways,
        // linux: the ppc template's adp_reset is megasas_adp_reset_xscale.
        reset: AdpReset::ConfigSpace,
    },
    ChipInfo {
        chip: Chip::Gen2,
        status: OUTBOUND_SCRATCH_PAD_0,
        init_doorbell: INBOUND_DOORBELL,
        fire: Fire::Tagged,
        enable_clears_doorbell: true,
        enable_masks_first: false,
        enable_clears_status: false,
        enable_mask: !MFI_GEN2_ENABLE_INTERRUPT_MASK,
        disable_mask: 0xffff_ffff,
        ack: Ack::DoorbellClearIfOurs,
        reset: AdpReset::Diag {
            seq: SEQ_OFFSET,
            diag: HOST_DIAG,
            keys: &DIAG_WRITE_SEQUENCE,
            fusion: false,
        },
    },
    ChipInfo {
        chip: Chip::Skinny,
        status: OUTBOUND_SCRATCH_PAD_0,
        init_doorbell: DOORBELL,
        fire: Fire::Split,
        enable_clears_doorbell: false,
        enable_masks_first: true,
        enable_clears_status: false,
        enable_mask: !MFI_SKINNY_ENABLE_INTERRUPT_MASK,
        disable_mask: 0xffff_ffff,
        ack: Ack::SkinnyStatus,
        reset: AdpReset::Diag {
            seq: FUSION_SEQ_OFFSET,
            diag: FUSION_HOST_DIAG,
            keys: &DIAG_WRITE_SEQUENCE,
            fusion: false,
        },
    },
];

/// `megasas_instance_template_fusion`.
pub const FUSION_CHIP: ChipInfo = ChipInfo {
    chip: Chip::Fusion,
    // linux: megasas_read_fw_status_reg_fusion()
    status: OUTBOUND_SCRATCH_PAD_0,
    // linux: megasas_transition_to_ready(): adapter_type != MFI_SERIES
    init_doorbell: DOORBELL,
    fire: Fire::Descriptor,
    enable_clears_doorbell: false,
    enable_masks_first: false,
    enable_clears_status: true,
    enable_mask: !MFI_FUSION_ENABLE_INTERRUPT_MASK,
    disable_mask: 0xffff_ffff,
    ack: Ack::Fusion,
    reset: AdpReset::Diag {
        seq: FUSION_SEQ_OFFSET,
        diag: FUSION_HOST_DIAG,
        keys: &MPI2_WRITE_SEQUENCE,
        fusion: true,
    },
};

impl ChipInfo {
    /// The row for `chip`.
    #[must_use]
    pub const fn of(chip: Chip) -> Option<Self> {
        match chip {
            Chip::Xscale => Some(CHIPS[0]),
            Chip::Ppc => Some(CHIPS[1]),
            Chip::Gen2 => Some(CHIPS[2]),
            Chip::Skinny => Some(CHIPS[3]),
            Chip::Fusion => Some(FUSION_CHIP),
        }
    }

    /// The `MFI_INTR_FLAG_*` bits `clear_intr` derives from an
    /// `outbound_intr_status` value. Skinny's state-change decision needs
    /// the firmware state too (`fw_fault`).
    #[inline]
    #[must_use]
    pub const fn decode(&self, status: u32, fw_fault: bool) -> u32 {
        match self.ack {
            Ack::StatusIfOurs => {
                let mut f = 0;
                if status & MFI_OB_INTR_STATUS_MASK != 0 {
                    f = MFI_INTR_FLAG_REPLY_MESSAGE;
                }
                if status & MFI_XSCALE_OMR0_CHANGE_INTERRUPT != 0 {
                    f |= MFI_INTR_FLAG_FIRMWARE_STATE_CHANGE;
                }
                f
            }
            Ack::DoorbellClearAlways => {
                let mut f = 0;
                if status & MFI_REPLY_1078_MESSAGE_INTERRUPT != 0 {
                    f = MFI_INTR_FLAG_REPLY_MESSAGE;
                }
                if status & MFI_G2_OUTBOUND_DOORBELL_CHANGE_INTERRUPT != 0 {
                    f |= MFI_INTR_FLAG_FIRMWARE_STATE_CHANGE;
                }
                f
            }
            Ack::DoorbellClearIfOurs => {
                let mut f = 0;
                if status & MFI_INTR_FLAG_REPLY_MESSAGE != 0 {
                    f = MFI_INTR_FLAG_REPLY_MESSAGE;
                }
                if status & MFI_G2_OUTBOUND_DOORBELL_CHANGE_INTERRUPT != 0 {
                    f |= MFI_INTR_FLAG_FIRMWARE_STATE_CHANGE;
                }
                f
            }
            Ack::SkinnyStatus => {
                if status & MFI_SKINNY_ENABLE_INTERRUPT_MASK == 0 {
                    0
                } else if fw_fault {
                    MFI_INTR_FLAG_FIRMWARE_STATE_CHANGE
                } else {
                    MFI_INTR_FLAG_REPLY_MESSAGE
                }
            }
            // linux: megasas_clear_intr_fusion(): bit 0, or any enabled bit, is
            // ours; Fusion reports no state change by interrupt (the fault
            // watchdog polls).
            Ack::Fusion => {
                if status & MFI_FUSION_ENABLE_INTERRUPT_MASK != 0 {
                    MFI_INTR_FLAG_REPLY_MESSAGE
                } else {
                    0
                }
            }
        }
    }

    /// Acknowledge `status` (whose decoded flags are `flags`) and flush,
    /// as `clear_intr` does.
    #[inline]
    pub fn acknowledge<M: Mmio>(&self, regs: &M, status: u32, flags: u32) {
        match self.ack {
            Ack::StatusIfOurs => {
                if flags != 0 {
                    regs.write(OUTBOUND_INTR_STATUS, status);
                }
                let _flush: u32 = regs.read(OUTBOUND_INTR_STATUS);
            }
            Ack::DoorbellClearAlways => {
                regs.write(OUTBOUND_DOORBELL_CLEAR, status);
                let _flush: u32 = regs.read(OUTBOUND_DOORBELL_CLEAR);
            }
            Ack::DoorbellClearIfOurs => {
                if flags != 0 {
                    regs.write(OUTBOUND_DOORBELL_CLEAR, status);
                }
                let _flush: u32 = regs.read(OUTBOUND_INTR_STATUS);
            }
            Ack::SkinnyStatus => {
                if status & MFI_SKINNY_ENABLE_INTERRUPT_MASK != 0 {
                    regs.write(OUTBOUND_INTR_STATUS, status);
                    let _flush: u32 = regs.read(OUTBOUND_INTR_STATUS);
                }
            }
            Ack::Fusion => {
                if status & 1 != 0 {
                    regs.write(OUTBOUND_INTR_STATUS, status);
                    let _flush: u32 = regs.read(OUTBOUND_INTR_STATUS);
                }
            }
        }
    }

    /// The value(s) `fire_cmd` writes for a frame at `addr` with
    /// `extra` frames after the first: `(high, low)`, `high` written only
    /// for [`Fire::Split`].
    #[inline]
    #[must_use]
    pub const fn fire_words(&self, addr: u64, extra: u8) -> (u32, u32) {
        let extra = (extra & 7) as u32;
        match self.fire {
            Fire::Shifted => (0, ((addr >> 3) as u32) | extra),
            Fire::Tagged => (0, (addr as u32) | (extra << 1) | 1),
            Fire::Split => ((addr >> 32) as u32, (addr as u32) | (extra << 1) | 1),
            // linux: megasas_ioc_init_fusion(): MFAIo.RequestFlags = MFA << 1
            // over the low byte of the (aligned) frame address.
            Fire::Descriptor => (
                (addr >> 32) as u32,
                (addr as u32 & !0xff)
                    | (crate::wire::mpt::MEGASAS_REQ_DESCRIPT_FLAGS_MFA as u32) << 1,
            ),
        }
    }
}

/// The RAID context a Fusion generation's I/O frames carry at `0x60`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RaidContext {
    /// `struct RAID_CONTEXT` (Thunderbolt, Invader).
    V1,
    /// `struct RAID_CONTEXT_G35` (Ventura, Aero).
    V2,
}

/// One Fusion generation as data: every `adapter_type >= X` test of
/// `megaraid_sas_fusion.c` that this driver follows, resolved once.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FusionInfo {
    /// The generation.
    pub adapter: AdapterType,
    /// Reply queue count from `MR_MAX_REPLY_QUEUES_EXT_OFFSET` (Invader
    /// and later) rather than `MR_MAX_REPLY_QUEUES_OFFSET`.
    pub ext_reply_queues: bool,
    /// More reply queues than this means combined reply queue mode
    /// (`msix_combined`: Invader > 8, Ventura and Aero > 16); `0` never.
    pub combined_above: u8,
    /// The RAID context layout.
    pub raid_context: RaidContext,
    /// Invader and later: IEEE `END_OF_LIST` on the last SGE, the
    /// fast-path `IoFlags`, CUDA RAID context fields, `NO_LOCK` LD
    /// descriptors, `support_additional_msix`.
    pub invader: bool,
    /// The current queue depth is in `outbound_scratch_pad_2` (before
    /// Ventura: "ventura FW does not fill outbound_scratch_pad_2").
    pub scratch_pad2_depth: bool,
    /// Control memory may sit anywhere (`megasas_set_dma_mask()`: a 63-bit
    /// coherent mask from Ventura on; 32-bit before).
    pub control_64bit: bool,
    /// The firmware may report atomic request descriptors after IOC INIT
    /// (`adapter_type >= AERO_SERIES`).
    pub atomic_capable: bool,
}

/// The four Fusion generations.
pub const FUSION_GENERATIONS: [FusionInfo; 4] = [
    FusionInfo {
        adapter: AdapterType::Thunderbolt,
        ext_reply_queues: false,
        combined_above: 0,
        raid_context: RaidContext::V1,
        invader: false,
        scratch_pad2_depth: true,
        control_64bit: false,
        atomic_capable: false,
    },
    FusionInfo {
        adapter: AdapterType::Invader,
        ext_reply_queues: true,
        combined_above: 8,
        raid_context: RaidContext::V1,
        invader: true,
        scratch_pad2_depth: true,
        control_64bit: false,
        atomic_capable: false,
    },
    FusionInfo {
        adapter: AdapterType::Ventura,
        ext_reply_queues: true,
        combined_above: 16,
        raid_context: RaidContext::V2,
        invader: true,
        scratch_pad2_depth: false,
        control_64bit: true,
        atomic_capable: false,
    },
    FusionInfo {
        adapter: AdapterType::Aero,
        ext_reply_queues: true,
        combined_above: 16,
        raid_context: RaidContext::V2,
        invader: true,
        scratch_pad2_depth: false,
        control_64bit: true,
        atomic_capable: true,
    },
];

impl FusionInfo {
    /// The row for a Fusion generation; `None` for [`AdapterType::Mfi`].
    #[must_use]
    pub const fn of(adapter: AdapterType) -> Option<Self> {
        match adapter {
            AdapterType::Mfi => None,
            AdapterType::Thunderbolt => Some(FUSION_GENERATIONS[0]),
            AdapterType::Invader => Some(FUSION_GENERATIONS[1]),
            AdapterType::Ventura => Some(FUSION_GENERATIONS[2]),
            AdapterType::Aero => Some(FUSION_GENERATIONS[3]),
        }
    }

    /// The firmware's reply queue count while READY (`megasas_init_fw()`):
    /// the scratch pad field plus one.
    #[inline]
    #[must_use]
    pub const fn reply_queues(&self, sp1: crate::regs::ScratchPad1) -> u16 {
        let n = if self.ext_reply_queues {
            sp1.get(crate::regs::ScratchPad1::MAX_REPLY_QUEUES_EXT)
        } else {
            sp1.get(crate::regs::ScratchPad1::MAX_REPLY_QUEUES)
        };
        n as u16 + 1
    }

    /// `msix_combined`: `vectors` reply queues need the combined index
    /// registers.
    #[inline]
    #[must_use]
    pub const fn combined(&self, vectors: u16) -> bool {
        self.combined_above != 0 && vectors > self.combined_above as u16
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_rows() {
        let gen2 = board_for(PciKey::new(PciId::new(LSI_LOGIC, id::SAS0079GEN2))).unwrap();
        assert_eq!(gen2.chip, Chip::Gen2);
        assert_eq!(gen2.adapter, AdapterType::Mfi);
        let perc5 = board_for(PciKey::new(PciId::new(
            hw::pci::vendor::DELL,
            id::DELL_PERC5,
        )))
        .unwrap();
        assert_eq!(perc5.chip, Chip::Xscale);
        assert!(perc5.quirks.contains(Quirks::PD_LIST_NOT_SUPPORTED));
        let inv = board_for(PciKey::new(PciId::new(LSI_LOGIC, id::INVADER))).unwrap();
        assert_eq!(inv.chip, Chip::Fusion);
        assert_eq!(inv.adapter, AdapterType::Invader);
        // CRUSADER shares 0x0015 with Dell's PERC5 id; the vendor decides.
        let cru = board_for(PciKey::new(PciId::new(LSI_LOGIC, id::CRUSADER))).unwrap();
        assert_eq!(cru.adapter, AdapterType::Ventura);
        assert!(board_for(PciKey::new(PciId::new(LSI_LOGIC, 0x1234))).is_none());
        assert!(board_for(PciKey::new(PciId::new(0x8086, id::SAS0079GEN2))).is_none());
    }

    #[test]
    fn fire_encodings() {
        let gen2 = ChipInfo::of(Chip::Gen2).unwrap();
        assert_eq!(gen2.fire_words(0x1234_5600, 3), (0, 0x1234_5607));
        let x = ChipInfo::of(Chip::Xscale).unwrap();
        assert_eq!(x.fire_words(0x1000, 2), (0, 0x202));
        let s = ChipInfo::of(Chip::Skinny).unwrap();
        assert_eq!(s.fire_words(0x1_0000_0100, 0), (1, 0x101));
    }

    #[test]
    fn interrupt_decoding() {
        let gen2 = ChipInfo::of(Chip::Gen2).unwrap();
        assert_eq!(gen2.decode(0, false), 0);
        assert_eq!(gen2.decode(1, false), MFI_INTR_FLAG_REPLY_MESSAGE);
        assert_eq!(
            gen2.decode(5, false),
            MFI_INTR_FLAG_REPLY_MESSAGE | MFI_INTR_FLAG_FIRMWARE_STATE_CHANGE
        );
        let s = ChipInfo::of(Chip::Skinny).unwrap();
        assert_eq!(s.decode(1, true), MFI_INTR_FLAG_FIRMWARE_STATE_CHANGE);
        assert_eq!(s.decode(2, true), 0);
    }
}
