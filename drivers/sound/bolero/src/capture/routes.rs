//! Shared microphone clock and bias current state.
//! linux: bolero_dmic_clk_enable, tx_macro_put_dec_enum,
//! va_macro_clk_div_get, tx_macro_enable_dec.
use super::{Capture, Input, Paths};
use crate::{
    Bank, Config, Controller, Divider, Result, Version, Windows,
    regs::{
        TX_TOP_CSR_SWR_CTRL, TX_TOP_CSR_SWR_MIC0_CTL, TX_TOP_CSR_SWR_MIC2_CTL, TX0_TX_PATH_SEC7,
        VA_TOP_CSR_DMIC_CFG, VA_TOP_CSR_DMIC0_CTL, VA_TOP_CSR_SWR_CTRL,
    },
};
use hw::Mmio;
#[derive(Clone, Copy, Default)]
pub(super) struct Mics {
    local: [Option<Divider>; 4],
    wire: [Option<Divider>; 4],
    on_wire: bool,
    bcs: Option<u8>,
}
impl Mics {
    pub(super) fn add(&mut self, cfg: Config, version: Version, c: Capture) {
        let div = match c.path.bank {
            Bank::Tx => cfg.tx_dmic,
            Bank::Va if c.rate > 16000 && cfg.va_dmic == Divider::Div16 => Divider::Div8,
            Bank::Va => cfg.va_dmic,
        };
        let pair = match c.input {
            Input::Dmic(n) => &mut self.local[usize::from(n / 2)],
            Input::SoundWire(n) => {
                self.on_wire = true;
                self.bcs = self.bcs.or(c.bcs);
                if n < 4 {
                    return;
                }
                // linux: lpass_cdc_tx_macro_enable_dec counts from one and
                // has three dividers for the twelve channels.
                &mut self.wire[usize::from(match (version, n) {
                    (Version::V2p8, 4..=6) => 1,
                    (Version::V2p8, _) => 2,
                    _ => (n - 4) / 2,
                })]
            }
        };
        *pair = Some(pair.map_or(div, |old| old.min(div)));
    }
}
impl Paths {
    pub(super) fn mics(&self, cfg: Config, version: Version) -> Mics {
        let mut mics = Mics::default();
        for a in self.slots.iter().flatten() {
            mics.add(cfg, version, a.settings);
        }
        mics
    }
}
impl<M: Mmio> Windows<M> {
    fn dmic(&self, pair: usize, old: Option<Divider>, next: Option<Divider>) -> Result<()> {
        if old == next {
            return Ok(());
        }
        let reg = VA_TOP_CSR_DMIC0_CTL.at(pair, 4);
        let cfg = VA_TOP_CSR_DMIC_CFG;
        if let Some(div) = next {
            let flag = 1 << pair;
            if old.is_some() {
                self.bits(cfg, flag, true)?;
            } else {
                self.bits(cfg, 0x80, false)?;
            }
            self.set(reg, 0xe, (div as u8) << 1)?;
            if old.is_some() {
                self.bits(cfg, flag, false)
            } else {
                self.bits(reg, 1, true)
            }
        } else {
            self.bits(reg, 1, false)?;
            self.bits(reg, 0xe, false)
        }
    }
    pub(super) fn microphones(
        &self,
        old: Mics,
        next: Mics,
        version: Version,
        ready: bool,
    ) -> Result<()> {
        let first = version == Version::V2p0 && !old.on_wire && next.on_wire;
        if version == Version::V2p0 && old.on_wire != next.on_wire {
            self.bits(TX_TOP_CSR_SWR_CTRL, 1, next.on_wire)?;
            if first {
                for i in 0..2 {
                    self.set(TX_TOP_CSR_SWR_MIC0_CTL.at(i, 4), 0xe, 0xc)?;
                }
            }
        }
        for i in 0..4 {
            self.dmic(i, old.local[i], next.local[i])?;
            if first || old.wire[i] != next.wire[i] {
                if next.wire[i].is_some() {
                    self.bits(VA_TOP_CSR_DMIC_CFG, 0x80, false)?;
                }
                self.set(
                    match (version, i) {
                        (Version::V2p8, 0 | 1) => TX_TOP_CSR_SWR_MIC0_CTL.at(i, 4),
                        (Version::V2p8, _) => TX_TOP_CSR_SWR_MIC2_CTL.at(i - 2, 4),
                        _ => TX_TOP_CSR_SWR_MIC2_CTL.at(i, 4),
                    },
                    0xe,
                    next.wire[i].map_or(0, |d| (d as u8) << 1),
                )?;
            }
        }
        if old.bcs != next.bcs {
            let ch = next.bcs.unwrap_or(0);
            match version {
                Version::V2p0 => self.latch(TX_TOP_CSR_SWR_CTRL, 0xf0, ch << 4)?,
                Version::V2p1 | Version::V2p8 => self.latch(VA_TOP_CSR_SWR_CTRL, 0xf, ch)?,
            }
            self.latch(
                TX0_TX_PATH_SEC7,
                0x40,
                if next.bcs.is_some() && ready { 0x40 } else { 0 },
            )?;
        }
        Ok(())
    }
}
impl<M: Mmio> Controller<M> {
    /// Notify completion or removal of a slow headset insertion.
    /// Only an active button current source receives the ready signal.
    pub fn headset_ready(&mut self, ready: bool) -> Result<()> {
        self.running()?;
        if self
            .capture
            .slots
            .iter()
            .flatten()
            .any(|a| a.settings.bcs.is_some())
        {
            self.io
                .latch(TX0_TX_PATH_SEC7, 0x40, if ready { 0x40 } else { 0 })?;
        }
        self.capture.ready = ready;
        Ok(())
    }
}
