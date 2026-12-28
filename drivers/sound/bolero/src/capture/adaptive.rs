//! Adaptive block behind the TX decimators of codec 2.8.
//! linux: lpass-cdc-tx-macro.c lpass_cdc_tx_macro_enable_dec.
use super::{Capture, Input};
use crate::{
    Error, Invalid, Result, Windows,
    regs::{ADAPT_PDM, PATH, TX_ADPT0_ADPT_CTRL, TX0_TX_PATH_CFG2},
};
use core::time::Duration;
use hw::{Mmio, Reg, time::ms};
/// Settle time of the microphone clock before the decimator runs.
pub(super) const SETTLE: Duration = ms(5);
/// One tuning register of the first decimator's block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tuning {
    /// Offset in the TX window, 0x800 to 0x87c.
    pub offset: u16,
    /// Value for ordinary microphones.
    pub value: u8,
    /// Value while a button current source runs.
    pub headset: u8,
}
/// Adaptive block values, `qcom,adapt-tuning-regs` in the device tree.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Adaptive {
    /// Registers to write after enabling the block.
    pub tuning: &'static [Tuning],
}
impl Adaptive {
    pub(crate) fn check(self) -> Result<()> {
        let ok = |t: &Tuning| t.offset.is_multiple_of(4) && (0x800..0x880).contains(&t.offset);
        if self.tuning.is_empty() || !self.tuning.iter().all(ok) {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(())
    }
}
impl<M: Mmio> Windows<M> {
    /// Turn the block of a TX decimator on, or off without tuning.
    pub(super) fn adapt(&self, c: Capture, adaptive: Option<Adaptive>) -> Result<()> {
        let i = usize::from(c.path.index);
        let control = TX_ADPT0_ADPT_CTRL.at(i, PATH);
        let Some(adaptive) = adaptive else {
            return self.set(control, 0xff, 0);
        };
        self.set(control.at(1, ADAPT_PDM), 0xff, 0x59)?;
        self.set(control.at(1, ADAPT_PDM + 4), 0xff, 0x06)?;
        self.set(c.path.regs().cfg, 0xff, 0)?;
        self.set(control, 0xff, 0x41)?;
        if matches!(c.input, Input::SoundWire(0..=3)) {
            // Active detection for analog microphones.
            self.set(TX0_TX_PATH_CFG2.at(i, PATH), 0xff, 1)?;
        }
        for t in adaptive.tuning {
            let reg = Reg::new(usize::from(t.offset)).at(i, PATH);
            self.set(reg, 0xff, if c.bcs.is_some() { t.headset } else { t.value })?;
        }
        Ok(())
    }
    /// Bypass the active detection of a stopped decimator.
    pub(super) fn bypass(&self, c: Capture) -> Result<()> {
        self.set(
            TX0_TX_PATH_CFG2.at(usize::from(c.path.index), PATH),
            0xff,
            3,
        )
    }
}
