//! Validate latched SSPP domains independently of plane construction.
use crate::{BUS, Display};
use blit_model::Domains;
use hw::DmaBuffer;
use qcom_sde::regs as r;

/// A source protection error at the latch boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Violation {
    /// A blocked XIN client attempted to read.
    Halted,
    /// A single rectangle must use all four bits. Pairs use odd and even addresses.
    Selectors,
    /// The live address did not belong to the selected domain.
    Mapping,
    /// A UI transfer bypassed its dedicated DMA stage or mixer signature.
    Interlock,
}
impl Display {
    /// Register a mapping and enable strict domain checks at all subsequent
    /// frame boundaries. Register ordinary overlays as well.
    pub fn map(&mut self, d: &impl DmaBuffer, protected: bool) -> blit_model::Result<()> {
        self.maps
            .get_or_insert_with(Domains::default)
            .map(d, protected)
    }
    /// Security errors observed on live frames.
    #[must_use]
    pub fn violations(&self) -> &[Violation] {
        &self.violations
    }

    pub(super) fn check_fetches(&self) -> Result<(), Violation> {
        let active = self.active(r::CTL_FETCH_PIPE_ACTIVE);
        let blocked = self.reg(r::VBIF_XIN_HALT_CTRL1.at(1, BUS)) >> 16;
        for (i, enable) in [1 << 16, 1].into_iter().enumerate() {
            if active & enable == 0 {
                continue;
            }
            if blocked & (1 << i) != 0 {
                return Err(Violation::Halted);
            }
            let reg = |r: hw::Reg<u32>| self.active(r.at(i, 0x20000));
            let paired = reg(r::SSPP_MULTIRECT_OPMODE) != 0;
            let bits = reg(r::SSPP_SRC_ADDR_SW_STATUS) & 15;
            if !(matches!(bits, 0 | 15) || paired && matches!(bits, 5 | 10)) {
                return Err(Violation::Selectors);
            }
            if let Some(maps) = &self.maps {
                for (j, r) in [
                    r::SSPP_SRC0_ADDR,
                    r::SSPP_SRC1_ADDR,
                    r::SSPP_SRC2_ADDR,
                    r::SSPP_SRC3_ADDR,
                ]
                .into_iter()
                .enumerate()
                {
                    let addr = u64::from(reg(r));
                    if addr == 0 && j > 0 {
                        continue;
                    }
                    maps.image(bits & (1 << j) != 0)
                        .range(addr, 1)
                        .map_err(|_| Violation::Mapping)?;
                }
            }
            if blocked & 0xc01 == 0xc01
                && (active != 1
                    || paired
                    || bits != 15
                    || self.active(r::CTL_LAYER) >> 18 & 7 != 4
                    || self.reg(r::LM_MISR_CTRL) & 0x8000_01ff != 0x8000_0101)
            {
                return Err(Violation::Interlock);
            }
        }
        Ok(())
    }
}
