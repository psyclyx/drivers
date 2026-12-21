//! MDSS parent. The SDE contributes its live, locally enabled sources.
use crate::Display;
use qcom_sde::{mdss::Sources, regs::HW_INTR_STATUS};
impl Display {
    /// Drive external child wires. Changes to the MDP bit are ignored.
    pub fn external(&mut self, lines: Sources, high: bool) {
        let old = Sources(self.reg(HW_INTR_STATUS));
        let new = if high {
            old.with(lines)
        } else {
            old.without(lines)
        };
        self.set(HW_INTR_STATUS, new.without(Sources::MDP).0);
    }
    pub(super) fn summary(&self, raw: u32) -> u32 {
        (raw & !1) | u32::from(self.irq())
    }
}
