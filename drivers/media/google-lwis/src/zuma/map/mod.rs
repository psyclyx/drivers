//! Image-processing interrupt layouts for Google LWIS.
//!
//! linux: `zuma-isp-event-info.dtsi` provides relative status,
//! overflow, acknowledgement, enable and polarity for each IP. Groups
//! refer to `dt-bindings/lwis/platform/zuma/*.h`. Every returned [Bank]
//! can be bound to a [crate::Controller] and selectively subscribed via
//! a [lwis::Broker]. Use only one consumer of each W1C register,
//! especially when integrating a native scaler or processing driver.

use super::{Group, be_core, gdc, gse, gtnr_align, gtnr_merge, isp_fe, lme, mcsc};
use crate::{Bank, Invalid, Register, Registers, Result};
use hw::Reg;

pub mod regs;

/// One subwindow within a caller-provided LWIS aperture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    /// Index in the controller's block array.
    pub block: u8,
    /// Relative byte displacement of the IP.
    pub origin: usize,
}

/// Processing IP using the common three-bank command interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Queue {
    /// Geometric distortion correction.
    Gdc,
    /// Multichannel scaling.
    Mcsc,
    /// Bayer to YUV processing.
    Rgbp,
    /// Temporal mixing.
    Mcfp,
    /// YUV post-processing.
    Yuvp,
    /// Temporal noise-reduction merge.
    Merge,
}

impl Queue {
    const fn groups(self) -> [Group; 3] {
        match self {
            Self::Gdc => [gdc::INT0, gdc::INT1, gdc::CMDQ_INT],
            Self::Mcsc => [mcsc::INT0, mcsc::INT1, mcsc::CMDQ_INT],
            Self::Rgbp => [
                be_core::RGBP_INT0,
                be_core::RGBP_INT1,
                be_core::RGBP_CMDQ_INT,
            ],
            Self::Mcfp => [
                be_core::MCFP_INT0,
                be_core::MCFP_INT1,
                be_core::MCFP_CMDQ_INT,
            ],
            Self::Yuvp => [
                be_core::YUVP_INT0,
                be_core::YUVP_INT1,
                be_core::YUVP_CMDQ_INT,
            ],
            Self::Merge => [gtnr_merge::INT0, gtnr_merge::INT1, gtnr_merge::CMDQ_INT],
        }
    }
}

/// One front-end packet DMA context. Both register areas have their
/// own published offsets. The caller chooses the corresponding context.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pdma {
    /// Packet DMA register area.
    pub core: Region,
    /// Packet DMA wrapper register area.
    pub wrapper: Region,
    /// Independent command context, from zero through four.
    pub context: u8,
}
impl Pdma {
    /// Command progress, command errors and reset status.
    pub fn banks(self) -> Result<[Bank<'static>; 3]> {
        use regs::{pdma as p, wrapper as w};
        Ok([
            self.core.repeated(
                isp_fe::PDMA,
                self.context,
                [p::EVENT_STATUS, p::EVENT_MASK, p::EVENT_OVERFLOW],
                0x1000,
            )?,
            self.core.repeated(
                isp_fe::PDMA_ERR,
                self.context,
                [p::ERROR_STATUS, p::ERROR_MASK, p::ERROR_OVERFLOW],
                0x1000,
            )?,
            self.wrapper.repeated(
                isp_fe::PDMA_RSTCTL,
                self.context,
                [w::RESET_STATUS, w::RESET_MASK, w::RESET_OVERFLOW],
                0x100,
            )?,
        ])
    }
}

impl Region {
    /// An IP at the start of a mapped block.
    #[must_use]
    pub const fn block(block: u8) -> Self {
        Self { block, origin: 0 }
    }

    fn offset(self, reg: Reg<u32>) -> Result<usize> {
        if !self.origin.is_multiple_of(4) {
            return Err(Invalid::Offset(self.origin).into());
        }
        self.origin
            .checked_add(reg.offset)
            .ok_or_else(|| Invalid::Offset(self.origin).into())
    }

    fn repeated(
        self,
        group: Group,
        context: u8,
        [status, mask, overflow]: [Reg<u32>; 3],
        stride: usize,
    ) -> Result<Bank<'static>> {
        let mapping = group
            .mapping(context)
            .ok_or(Invalid::Bank(usize::from(context)))?;
        let at = |reg: Reg<u32>| self.offset(reg.at(usize::from(context), stride));
        let source = Register::dword(self.block, at(status)?);
        let registers = Registers {
            overflow: Some(at(overflow)?),
            ..Registers::w1c(source, at(mask)?)
        };
        Ok(Bank::regular(registers, mapping))
    }

    fn simple(
        self,
        group: Group,
        source: Reg<u32>,
        mask: Reg<u32>,
        reset: Reg<u32>,
        inverted: bool,
    ) -> Result<Bank<'static>> {
        let registers = Registers {
            source: Register::dword(self.block, self.offset(source)?),
            mask: self.offset(mask)?,
            reset: Some(self.offset(reset)?),
            overflow: None,
            inverted,
        };
        Ok(Bank::regular(
            registers,
            group.mapping(0).ok_or(Invalid::Bank(0))?,
        ))
    }

    /// Bayer frame controller and LMP banks for one of five contexts.
    pub fn bayer(self, context: u8) -> Result<[Bank<'static>; 2]> {
        use regs::front as r;
        Ok([
            self.repeated(
                isp_fe::FC_BAYER,
                context,
                [r::FC_BAYER_STATUS, r::FC_BAYER_MASK, r::FC_BAYER_OVERFLOW],
                0x2000,
            )?,
            self.repeated(
                isp_fe::LMP_BAYER,
                context,
                [
                    r::LMP_BAYER_STATUS,
                    r::LMP_BAYER_MASK,
                    r::LMP_BAYER_OVERFLOW,
                ],
                0x30,
            )?,
        ])
    }

    /// Phase-detection frame controller and LMP banks for one of four contexts.
    pub fn phase(self, context: u8) -> Result<[Bank<'static>; 2]> {
        use regs::front as r;
        Ok([
            self.repeated(
                isp_fe::FC_PDAF,
                context,
                [r::FC_PDAF_STATUS, r::FC_PDAF_MASK, r::FC_PDAF_OVERFLOW],
                0x1000,
            )?,
            self.repeated(
                isp_fe::LMP_PDAF,
                context,
                [r::LMP_PDAF_STATUS, r::LMP_PDAF_MASK, r::LMP_PDAF_OVERFLOW],
                0x18,
            )?,
        ])
    }

    /// Shared front-end diagnostics, claimed once across every LMP user.
    pub fn debug(self) -> Result<Bank<'static>> {
        use regs::front as r;
        self.simple(
            isp_fe::LMP_DEBUG,
            r::LMP_DEBUG_STATUS,
            r::LMP_DEBUG_MASK,
            r::LMP_DEBUG_STATUS,
            false,
        )
    }

    /// Main path, auxiliary and command banks for the selected processor.
    pub fn queue(self, queue: Queue) -> Result<[Bank<'static>; 3]> {
        use regs::queue as r;
        let [a, b, c] = queue.groups();
        Ok([
            self.simple(
                a,
                r::PIPELINE_STATUS,
                r::PIPELINE_MASK,
                r::PIPELINE_CLEAR,
                false,
            )?,
            self.simple(
                b,
                r::AUXILIARY_STATUS,
                r::AUXILIARY_MASK,
                r::AUXILIARY_CLEAR,
                false,
            )?,
            self.simple(
                c,
                r::COMMAND_STATUS,
                r::COMMAND_MASK,
                r::COMMAND_CLEAR,
                false,
            )?,
        ])
    }

    /// Local motion estimation, with a distinct clear port.
    pub fn lme(self) -> Result<Bank<'static>> {
        use regs::motion as r;
        self.simple(lme::INT1, r::LME_STATUS, r::LME_MASK, r::LME_CLEAR, false)
    }

    /// Temporal alignment completion, mute and access-fault banks.
    /// Only the first mask has inverted polarity.
    pub fn align(self) -> Result<[Bank<'static>; 3]> {
        use regs::align as r;
        Ok([
            self.simple(
                gtnr_align::INT,
                r::FRAME_STATUS,
                r::FRAME_MASK,
                r::FRAME_STATUS,
                true,
            )?,
            self.simple(
                gtnr_align::SECU_INT_MUTE,
                r::MUTE_STATUS,
                r::MUTE_MASK,
                r::MUTE_CLEAR,
                false,
            )?,
            self.simple(
                gtnr_align::SECU_INT_SECU_FLG,
                r::SECURITY_STATUS,
                r::SECURITY_MASK,
                r::SECURITY_CLEAR,
                false,
            )?,
        ])
    }
    /// GSE frame and security banks followed by PDMA, both reset
    /// controllers and the register bus wrapper.
    pub fn gse(self) -> Result<[Bank<'static>; 7]> {
        use regs::gse as r;
        let bank = |g, s, m, o| self.repeated(g, 0, [s, m, o], 0);
        Ok([
            bank(gse::IRQ, r::IMAGE_STATUS, r::IMAGE_MASK, r::IMAGE_OVERFLOW)?,
            bank(
                gse::SEC_IRQ,
                r::SECURITY_STATUS,
                r::SECURITY_MASK,
                r::SECURITY_OVERFLOW,
            )?,
            bank(gse::PDMA, r::PDMA_STATUS, r::PDMA_MASK, r::PDMA_OVERFLOW)?,
            bank(
                gse::PDMA_ERR,
                r::PDMA_ERR_STATUS,
                r::PDMA_ERR_MASK,
                r::PDMA_ERR_OVERFLOW,
            )?,
            bank(
                gse::PDMA_RSTCTL,
                r::PDMA_RSTCTL_STATUS,
                r::PDMA_RSTCTL_MASK,
                r::PDMA_RSTCTL_OVERFLOW,
            )?,
            bank(
                gse::ISP_RSTCTL,
                r::ISP_RSTCTL_STATUS,
                r::ISP_RSTCTL_MASK,
                r::ISP_RSTCTL_OVERFLOW,
            )?,
            bank(
                gse::CSR_BUS_WRAP,
                r::CSR_BUS_WRAP_STATUS,
                r::CSR_BUS_WRAP_MASK,
                r::CSR_BUS_WRAP_OVERFLOW,
            )?,
        ])
    }
}
