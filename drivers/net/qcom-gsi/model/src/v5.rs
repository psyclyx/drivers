//! GSI 5.x bus view. The engine keeps one register file in the 2.11 layout.
//! This module moves each 5.x access to it and re-packs the words whose
//! fields changed, so a driver using the wrong offset or field fails.
use super::Model;
use hw::Reg;
use qcom_gsi::regs::{self, v5};
/// Relocated registers, one per direct word.
const DIRECT: [(Reg<u32>, Reg<u32>); 32] = [
    (v5::INTER_EE_SRC_CH_IRQ_MSK, regs::INTER_EE_SRC_CH_IRQ_MSK),
    (
        v5::INTER_EE_SRC_EV_CH_IRQ_MSK,
        regs::INTER_EE_SRC_EV_CH_IRQ_MSK,
    ),
    (v5::GSI_STATUS, regs::GSI_STATUS),
    (v5::CH_CMD, regs::CH_CMD),
    (v5::EV_CH_CMD, regs::EV_CH_CMD),
    (v5::GENERIC_CMD, regs::GENERIC_CMD),
    (v5::HW_PARAM_2, regs::HW_PARAM_2),
    (v5::GSI_SW_VERSION, regs::GSI_SW_VERSION),
    (v5::CNTXT_TYPE_IRQ, regs::CNTXT_TYPE_IRQ),
    (v5::CNTXT_TYPE_IRQ_MSK, regs::CNTXT_TYPE_IRQ_MSK),
    (v5::CNTXT_SRC_CH_IRQ, regs::CNTXT_SRC_CH_IRQ),
    (v5::CNTXT_SRC_CH_IRQ_MSK, regs::CNTXT_SRC_CH_IRQ_MSK),
    (v5::CNTXT_SRC_CH_IRQ_CLR, regs::CNTXT_SRC_CH_IRQ_CLR),
    (v5::CNTXT_SRC_EV_CH_IRQ, regs::CNTXT_SRC_EV_CH_IRQ),
    (v5::CNTXT_SRC_EV_CH_IRQ_MSK, regs::CNTXT_SRC_EV_CH_IRQ_MSK),
    (v5::CNTXT_SRC_EV_CH_IRQ_CLR, regs::CNTXT_SRC_EV_CH_IRQ_CLR),
    (v5::CNTXT_SRC_IEOB_IRQ, regs::CNTXT_SRC_IEOB_IRQ),
    (v5::CNTXT_SRC_IEOB_IRQ_MSK, regs::CNTXT_SRC_IEOB_IRQ_MSK),
    (v5::CNTXT_SRC_IEOB_IRQ_CLR, regs::CNTXT_SRC_IEOB_IRQ_CLR),
    (v5::CNTXT_GLOB_IRQ_STTS, regs::CNTXT_GLOB_IRQ_STTS),
    (v5::CNTXT_GLOB_IRQ_EN, regs::CNTXT_GLOB_IRQ_EN),
    (v5::CNTXT_GLOB_IRQ_CLR, regs::CNTXT_GLOB_IRQ_CLR),
    (v5::CNTXT_GSI_IRQ_STTS, regs::CNTXT_GSI_IRQ_STTS),
    (v5::CNTXT_GSI_IRQ_EN, regs::CNTXT_GSI_IRQ_EN),
    (v5::CNTXT_GSI_IRQ_CLR, regs::CNTXT_GSI_IRQ_CLR),
    (v5::CNTXT_INTSET, regs::CNTXT_INTSET),
    (v5::ERROR_LOG, regs::ERROR_LOG),
    (v5::ERROR_LOG_CLR, regs::ERROR_LOG_CLR),
    (v5::CNTXT_SCRATCH_0, regs::CNTXT_SCRATCH_0),
    (regs::GSI_CFG, regs::GSI_CFG),
    (regs::GSI_MCS_CFG, regs::GSI_MCS_CFG),
    (
        regs::GSI_PERIPH_BASE_ADDR_LSB,
        regs::GSI_PERIPH_BASE_ADDR_LSB,
    ),
];
/// Context and doorbell windows as (5.x, 2.11, bytes, stride).
const WINDOWS: [(usize, usize, usize, usize); 9] = [
    (0x1c, 0x1c, 4, 4),
    (0xa0, 0xa0, 88, 8),
    (0x400, 0x400, 0x50, 4),
    // Contexts 0 to 7 stay in place, QOS and scratch moved down.
    (0x14000, 0xf000, 0x20, 128),
    (0x14048, 0xf05c, 0x14, 128),
    (0x1c000, 0x10000, 0x38, 128),
    (0x1c048, 0x10048, 8, 128),
    (0x24000, 0x11000, 8, 8),
    (0x24800, 0x11100, 8, 8),
];
/// Position of a 5.x register in the engine's register file.
pub(super) fn locate(offset: usize) -> Option<usize> {
    if let Some((_, to)) = DIRECT.iter().find(|(from, _)| from.offset == offset) {
        return Some(to.offset);
    }
    WINDOWS.iter().find_map(|&(from, to, bytes, stride)| {
        let at = offset.checked_sub(from)?;
        let (index, rest) = (at / stride, at % stride);
        let (rows, inner) = if stride > bytes {
            (32, bytes)
        } else if stride == 8 && from >= 0x24000 {
            (32, 8)
        } else {
            (bytes / stride, stride)
        };
        (index < rows && rest < inner).then_some(to + at)
    })
}
const CHANNELS: usize = 0x14000;
const EVENTS: usize = 0x1c000;
impl Model {
    /// Last word the host stored at a 5.x address, before translation.
    #[must_use]
    pub fn wide(&self, reg: Reg<u32>) -> Option<u32> {
        self.wide.as_ref()?.get(&reg.offset).copied()
    }
    /// Translate one store. None drops a store with no engine equivalent.
    pub(super) fn store(&mut self, offset: usize, value: u32) -> Option<(usize, u32)> {
        self.wide.as_mut()?.insert(offset, value);
        let to = locate(offset)?;
        let row = |base: usize| {
            offset
                .checked_sub(base)
                .filter(|v| *v < 32 * 128)
                .map(|v| (v / 128, v % 128))
        };
        let word = if let Some((id, 0)) = row(CHANNELS) {
            // The event index arrives with the length word.
            let event = self.get(regs::CH_C_CNTXT_0.at(id, 128)) & (31 << 14);
            let kind = value & 0x7f;
            assert!(kind < 16, "protocol {kind}");
            value & 0xff00_0000 | event | kind & 7 | (kind >> 3) << 13 | (value >> 7 & 1) << 3
        } else if let Some((id, 4)) = row(CHANNELS) {
            let event = value >> 24;
            assert!(event < 32, "event ring {event}");
            let context = regs::CH_C_CNTXT_0.at(id, 128);
            let old = self.get(context) & !(31 << 14);
            self.set(context, old | event << 14);
            value & 0xff_ffff
        } else if let Some((_, 0)) = row(EVENTS) {
            value & 0xff00_0000 | value & 15 | (value >> 7 & 1) << 16
        } else if offset == v5::GENERIC_CMD.offset {
            let channel = value >> 5 & 0xff;
            assert!(channel < 32, "channel {channel}");
            value & 0xff00_001f | channel << 5 | (value >> 13 & 15) << 10
        } else {
            value
        };
        Some((to, word))
    }
    pub(super) fn limit(&self, offset: usize) -> Option<u32> {
        if offset == v5::HW_PARAM_2.offset {
            Some(u32::from(self.cfg.channels))
        } else if offset == v5::HW_PARAM_4.offset {
            Some(u32::from(self.cfg.events))
        } else {
            None
        }
    }
}
