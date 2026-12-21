//! Hardware event number spaces in the Google LWIS Zuma bindings,
//! `dt-bindings/lwis/platform/zuma/*.h`. Each engine has a separate
//! event namespace. The owner, bank wiring, policy and enabled subset
//! come from the caller. Group instances are contexts or logical
//! channels, with 32 codes reserved per instance.
pub mod capture;
pub mod map;
mod pointer;
pub mod processing;
#[cfg(kani)]
mod proofs;
mod transfer;
use crate::{Bank, Invalid, Mapping, Register, Registers, Result};
use lwis::EventId;
pub use pointer::Pointer;
pub use transfer::{Completion, Frame, State};

/// Contiguous family of interrupt banks with identical event numbering.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Group {
    first: u32,
    count: u8,
    bits: u32,
}
impl Group {
    const fn new(first: u32, count: u8, bits: u32) -> Self {
        Self { first, count, bits }
    }
    /// Number of contexts or logical channels.
    #[must_use]
    pub const fn count(self) -> u8 {
        self.count
    }
    /// Named event bits, excluding reserved holes.
    #[must_use]
    pub const fn bits(self) -> u32 {
        self.bits
    }
    /// Event code assigned to bit zero, even when that bit is reserved.
    #[must_use]
    pub const fn base(self, index: u8) -> Option<u32> {
        if index < self.count {
            Some(self.first + 32 * index as u32)
        } else {
            None
        }
    }
    /// All defined bits in one instance.
    #[must_use]
    pub fn mapping(self, index: u8) -> Option<Mapping<'static>> {
        self.select(index, self.bits, 0)
    }
    /// Check an owned subset and optional critical conditions.
    #[must_use]
    pub fn select(self, index: u8, bits: u32, critical: u32) -> Option<Mapping<'static>> {
        if bits == 0 || bits & !self.bits != 0 || critical & !bits != 0 {
            return None;
        }
        Some(Mapping::Linear {
            base: self.base(index)?,
            bits: u64::from(bits),
            critical: u64::from(critical),
        })
    }
    /// Construct a hardware ID for a defined bit.
    #[inline]
    #[must_use]
    pub fn event(self, owner: u16, index: u8, bit: u8) -> Option<EventId> {
        let mask = 1u32.checked_shl(u32::from(bit))?;
        if self.bits & mask == 0 {
            return None;
        }
        Some(EventId::irq(owner, self.base(index)? + u32::from(bit)))
    }
}

/// Back-end processors.
pub mod be_core {
    use super::Group;
    /// RGB processing.
    pub const RGBP_INT0: Group = Group::new(0, 1, 0x18e1_ffff);
    /// RGB path diagnostics.
    pub const RGBP_INT1: Group = Group::new(32, 1, 0x0000_7fff);
    /// RGB command queue.
    pub const RGBP_CMDQ_INT: Group = Group::new(64, 1, 0x0000_00ff);
    /// Multi-frame processing.
    pub const MCFP_INT0: Group = Group::new(96, 1, 0x3fff_ffff);
    /// Multi-frame path diagnostics.
    pub const MCFP_INT1: Group = Group::new(128, 1, 0x0dff_fffe);
    /// Multi-frame command queue.
    pub const MCFP_CMDQ_INT: Group = Group::new(160, 1, 0x0000_0007);
    /// YUV processing.
    pub const YUVP_INT0: Group = Group::new(192, 1, 0x3fe1_ffff);
    /// YUV path diagnostics.
    pub const YUVP_INT1: Group = Group::new(224, 1, 0x01ff_ffff);
    /// YUV command queue.
    pub const YUVP_CMDQ_INT: Group = Group::new(256, 1, 0x0000_00ff);
    /// Register groups in event code order.
    pub const GROUPS: &[Group] = &[
        RGBP_INT0,
        RGBP_INT1,
        RGBP_CMDQ_INT,
        MCFP_INT0,
        MCFP_INT1,
        MCFP_CMDQ_INT,
        YUVP_INT0,
        YUVP_INT1,
        YUVP_CMDQ_INT,
    ];
}

/// Geometric distortion correction.
pub mod gdc {
    use super::Group;
    /// Pipeline control and faults.
    pub const INT0: Group = Group::new(0, 1, 0x3fff_ffff);
    /// VOTF lost flush.
    pub const INT1: Group = Group::new(32, 1, 0x0000_0001);
    /// Command queue.
    pub const CMDQ_INT: Group = Group::new(64, 1, 0x0000_00ff);
    /// Register groups in event code order.
    pub const GROUPS: &[Group] = &[INT0, INT1, CMDQ_INT];
}

/// GSE imaging engine.
pub mod gse {
    use super::Group;
    /// Pipeline.
    pub const IRQ: Group = Group::new(0, 1, 0x1fff_ffff);
    /// Secure engine.
    pub const SEC_IRQ: Group = Group::new(32, 1, 0x0000_1fff);
    /// Program DMA.
    pub const PDMA: Group = Group::new(64, 1, 0x0000_0003);
    /// Program DMA errors.
    pub const PDMA_ERR: Group = Group::new(96, 1, 0x0000_001f);
    /// Program DMA reset.
    pub const PDMA_RSTCTL: Group = Group::new(128, 1, 0x0000_001f);
    /// ISP reset.
    pub const ISP_RSTCTL: Group = Group::new(160, 1, 0x0000_001f);
    /// Control bus.
    pub const CSR_BUS_WRAP: Group = Group::new(192, 1, 0x0000_01ff);
    /// Register groups in event code order.
    pub const GROUPS: &[Group] = &[
        IRQ,
        SEC_IRQ,
        PDMA,
        PDMA_ERR,
        PDMA_RSTCTL,
        ISP_RSTCTL,
        CSR_BUS_WRAP,
    ];
}

/// Temporal noise reduction alignment.
pub mod gtnr_align {
    use super::Group;
    /// Alignment.
    pub const INT: Group = Group::new(0, 1, 0x0000_0007);
    /// Mute.
    pub const SECU_INT_MUTE: Group = Group::new(32, 1, 0x0000_0003);
    /// Security flags.
    pub const SECU_INT_SECU_FLG: Group = Group::new(64, 1, 0x0000_0003);
    /// Register groups in event code order.
    pub const GROUPS: &[Group] = &[INT, SECU_INT_MUTE, SECU_INT_SECU_FLG];
}

/// Temporal noise reduction merge.
pub mod gtnr_merge {
    use super::Group;
    /// Pipeline control and faults.
    pub const INT0: Group = Group::new(0, 1, 0x3fff_ffff);
    /// Path diagnostics.
    pub const INT1: Group = Group::new(32, 1, 0x0000_001f);
    /// Command queue.
    pub const CMDQ_INT: Group = Group::new(64, 1, 0x0000_0007);
    /// Register groups in event code order.
    pub const GROUPS: &[Group] = &[INT0, INT1, CMDQ_INT];
}

/// ISP front end.
pub mod isp_fe {
    use super::Group;
    /// Bayer frame controller.
    pub const FC_BAYER: Group = Group::new(0, 5, 0x0000_07ff);
    /// Phase-detection frame controller.
    pub const FC_PDAF: Group = Group::new(160, 4, 0x0000_0003);
    /// Program DMA.
    pub const PDMA: Group = Group::new(288, 5, 0x0000_0003);
    /// Program DMA errors.
    pub const PDMA_ERR: Group = Group::new(448, 5, 0x0000_001f);
    /// Program DMA reset.
    pub const PDMA_RSTCTL: Group = Group::new(608, 5, 0x0000_001f);
    /// Bayer local processor.
    pub const LMP_BAYER: Group = Group::new(768, 5, 0x3fff_ffff);
    /// Phase-detection local processor.
    pub const LMP_PDAF: Group = Group::new(928, 4, 0x0000_03ff);
    /// Local processor debug.
    pub const LMP_DEBUG: Group = Group::new(1056, 1, 0x0000_0fff);
    /// CSI common control.
    pub const CSIS_CORE_CMN_CTL: Group = Group::new(1088, 1, 0x3fff_ffff);
    /// CSI elastic buffer control.
    pub const CSIS_CORE_EBUF_CTL: Group = Group::new(1120, 1, 0x0000_0001);
    /// CSI image channel abort completion.
    pub const CSIS_CORE_IMG_ABORT_DONE: Group = Group::new(1152, 7, 0x0000_0007);
    /// CSI image processing.
    pub const CSIS_CORE_IMG_PROC: Group = Group::new(1376, 7, 0x0000_003f);
    /// CSI image channel faults.
    pub const CSIS_CORE_IMG_ERR: Group = Group::new(1600, 7, 0x0000_3fff);
    /// CSI image channel mute.
    pub const CSIS_CORE_IMG_MUTE: Group = Group::new(1824, 7, 0x0000_0003);
    /// CSI phase-detection channel abort completion.
    pub const CSIS_CORE_PD_ABORT_DONE: Group = Group::new(2048, 7, 0x0000_0007);
    /// CSI phase-detection processing.
    pub const CSIS_CORE_PD_PROC: Group = Group::new(2272, 7, 0x0000_003f);
    /// CSI phase-detection channel faults.
    pub const CSIS_CORE_PD_ERR: Group = Group::new(2496, 7, 0x0000_3fff);
    /// CSI phase-detection channel mute.
    pub const CSIS_CORE_PD_MUTE: Group = Group::new(2720, 7, 0x0000_0003);
    /// CSI virtual channel abort completion.
    pub const CSIS_CORE_VC_ABORT_DONE: Group = Group::new(2944, 14, 0x0000_0007);
    /// CSI virtual channel processing.
    pub const CSIS_CORE_VC_PROC: Group = Group::new(3392, 14, 0x0000_003f);
    /// CSI virtual channel faults.
    pub const CSIS_CORE_VC_ERR: Group = Group::new(3840, 14, 0x0000_3fff);
    /// CSI virtual channel mute.
    pub const CSIS_CORE_VC_MUTE: Group = Group::new(4288, 14, 0x0000_0003);
    /// Read DMA abort completion.
    pub const CSIS_CORE_RDMA_ABORT_DONE: Group = Group::new(4736, 2, 0x0000_0007);
    /// Read DMA processing.
    pub const CSIS_CORE_RDMA_PROC: Group = Group::new(4800, 2, 0x0000_0007);
    /// Read DMA faults.
    pub const CSIS_CORE_RDMA_ERR: Group = Group::new(4864, 2, 0x0000_0007);
    /// Receiver faults.
    pub const CSIS_INT0: Group = Group::new(4928, 12, 0x01ff_f1ff);
    /// Receiver channel summary.
    pub const CSIS_INT1: Group = Group::new(5312, 12, 0x0000_007f);
    /// Frame starts by channel.
    pub const CSIS_FS_INT: Group = Group::new(5696, 12, 0xffff_ffff);
    /// Frame ends by channel.
    pub const CSIS_FE_INT: Group = Group::new(6080, 12, 0xffff_ffff);
    /// Register groups in event code order.
    pub const GROUPS: &[Group] = &[
        FC_BAYER,
        FC_PDAF,
        PDMA,
        PDMA_ERR,
        PDMA_RSTCTL,
        LMP_BAYER,
        LMP_PDAF,
        LMP_DEBUG,
        CSIS_CORE_CMN_CTL,
        CSIS_CORE_EBUF_CTL,
        CSIS_CORE_IMG_ABORT_DONE,
        CSIS_CORE_IMG_PROC,
        CSIS_CORE_IMG_ERR,
        CSIS_CORE_IMG_MUTE,
        CSIS_CORE_PD_ABORT_DONE,
        CSIS_CORE_PD_PROC,
        CSIS_CORE_PD_ERR,
        CSIS_CORE_PD_MUTE,
        CSIS_CORE_VC_ABORT_DONE,
        CSIS_CORE_VC_PROC,
        CSIS_CORE_VC_ERR,
        CSIS_CORE_VC_MUTE,
        CSIS_CORE_RDMA_ABORT_DONE,
        CSIS_CORE_RDMA_PROC,
        CSIS_CORE_RDMA_ERR,
        CSIS_INT0,
        CSIS_INT1,
        CSIS_FS_INT,
        CSIS_FE_INT,
    ];
}

/// Local motion estimation.
pub mod lme {
    use super::Group;
    /// Pipeline.
    pub const INT1: Group = Group::new(0, 1, 0x0000_ffff);
    /// Register groups in event code order.
    pub const GROUPS: &[Group] = &[INT1];
}

/// Multi-channel scaler.
pub mod mcsc {
    use super::Group;
    /// Pipeline control and faults.
    pub const INT0: Group = Group::new(0, 1, 0x3fff_ffff);
    /// Path diagnostics.
    pub const INT1: Group = Group::new(32, 1, 0xffff_fdff);
    /// Command queue.
    pub const CMDQ_INT: Group = Group::new(64, 1, 0x0000_0007);
    /// Register groups in event code order.
    pub const GROUPS: &[Group] = &[INT0, INT1, CMDQ_INT];
}

/// Time of flight.
pub mod tof {
    use super::Group;
    /// Sensor event.
    pub const IRQ: Group = Group::new(0, 1, 0x0000_0001);
    /// Register groups in event code order.
    pub const GROUPS: &[Group] = &[IRQ];
}

/// Four CSIS receiver banks, in receiver-error, channel-summary,
/// frame-start, frame-end order. Select the caller's context and
/// relative start of its CSIS link register window. This helper
/// assumes the Samsung CSIS 8.0 status/mask pairs and W1C semantics.
/// Use only one owner for the interrupt masks of a link.
pub fn csis(context: u8, block: u8, offset: usize) -> Result<[Bank<'static>; 4]> {
    if !offset.is_multiple_of(4) || offset.checked_add(0x30).is_none() {
        return Err(Invalid::Offset(offset).into());
    }
    let bank = |group: Group, mask: usize| -> Result<Bank<'static>> {
        let mapping = group
            .mapping(context)
            .ok_or(Invalid::Bank(usize::from(context)))?;
        let source = Register::dword(block, offset + mask + 4);
        Ok(Bank::regular(
            Registers::w1c(source, offset + mask),
            mapping,
        ))
    };
    Ok([
        bank(isp_fe::CSIS_INT0, 0x10)?,
        bank(isp_fe::CSIS_INT1, 0x18)?,
        bank(isp_fe::CSIS_FS_INT, 0x20)?,
        bank(isp_fe::CSIS_FE_INT, 0x28)?,
    ])
}
