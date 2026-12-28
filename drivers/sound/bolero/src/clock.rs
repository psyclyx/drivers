//! Bound LPASS resources to active routes, including the VA to TX
//! migration. linux: bolero-clk-rsc.c bolero_clk_rsc_mux1_clk_request
//! and bolero_clk_rsc_check_and_update_va_clk, rx_macro_mclk_enable,
//! tx_macro_mclk_enable and va_macro_tx_va_mclk_enable.
use crate::{
    Bank, Config, Controller, Error, Family, Fault, Invalid, Result, Root, Unsupported, Version,
    Windows,
    error::{BUSY, LINK, STATE},
    regs::{
        RX_CLK_RST_CTRL_FS_CNT_CONTROL, RX_CLK_RST_CTRL_MCLK_CONTROL, RX_CLK_RST_CTRL_SWR_CONTROL,
        TX_CLK_RST_CTRL_FS_CNT_CONTROL, TX_CLK_RST_CTRL_MCLK_CONTROL, TX_CLK_RST_CTRL_SWR_CONTROL,
        TX_TOP_CSR_FREQ_MCLK, VA_CLK_RST_CTRL_FS_CNT_CONTROL, VA_CLK_RST_CTRL_MCLK_CONTROL,
        VA_CLK_RST_CTRL_SWR_CONTROL, VA_TOP_CSR_TOP_CFG0,
    },
};
use hw::{Diag, Mmio, Reg, Sleep};
use lpass_clock::{Clocks, Mask};
mod haptics;
pub(crate) async fn vote<C: Clocks + ?Sized, H: Sleep + Diag + ?Sized>(
    c: &mut C,
    h: &H,
    mask: Mask,
) -> Result<()> {
    c.request(h, mask).await.map_err(|e| match e {
        lpass_clock::Error::Gone => Error::Gone,
        lpass_clock::Error::Device(lpass_clock::Fault::Gate(r)) => {
            Error::Device(Fault::Clock(r.kind))
        }
        other => Error::Device(Fault::Clock(other.kind())),
    })
}
fn votes(cfg: Config, cores: Mask) -> Mask {
    let npl = Mask((cores.0 << 1) & cfg.npl.0);
    cfg.hardware | cores | npl
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Demand {
    pub(crate) rx: Option<Family>,
    pub(crate) link: Option<Bank>,
    pub(crate) tx: bool,
    pub(crate) va: bool,
    pub(crate) haptics: bool,
}
impl Demand {
    pub(crate) const IDLE: Self = Self {
        rx: None,
        link: None,
        tx: false,
        va: false,
        haptics: false,
    };
    fn native(self, cfg: Config) -> bool {
        cfg.rx_root != Root::Dedicated && self.rx == Some(Family::Native)
    }
    fn tx_mclk(self, cfg: Config) -> bool {
        self.tx || (self.link.is_some() && cfg.capture_bus == Bank::Tx)
    }
    pub(crate) fn clocks(self, cfg: Config) -> Mask {
        let mut cores = Mask::NONE;
        if self.rx.is_some() {
            cores |= if self.native(cfg) {
                Mask::RX
            } else {
                cfg.rx_root.receive()
            };
        }
        if self.tx || self.link == Some(Bank::Tx) {
            cores |= Mask::TX;
        }
        if (self.va || self.link == Some(Bank::Va)) && !cores.contains(Mask::TX) {
            cores |= if cfg.va_root == Root::Dedicated {
                Mask::VA
            } else {
                Mask::TX
            };
        }
        if self.haptics {
            cores |= Mask::WSA2_TX;
        }
        votes(cfg, cores)
    }
}
impl<M: Mmio> Windows<M> {
    // linux: lpass-va-macro.c va_clk_rsc_fs_gen_request.
    fn frame(&self, on: bool) -> Result<()> {
        self.bits(VA_CLK_RST_CTRL_MCLK_CONTROL, 1, on)?;
        if on {
            self.set(VA_CLK_RST_CTRL_FS_CNT_CONTROL, 3, 3)?;
            self.set(VA_CLK_RST_CTRL_FS_CNT_CONTROL, 3, 1)?;
        } else {
            self.bits(VA_CLK_RST_CTRL_FS_CNT_CONTROL, 1, false)?;
        }
        self.bits(VA_TOP_CSR_TOP_CFG0, 2, on)
    }
    fn tx_clock(&self, on: bool, version: Version) -> Result<()> {
        if on {
            // Codec 2.8 has no frequency selector here.
            if version != Version::V2p8 {
                self.bits(TX_TOP_CSR_FREQ_MCLK, 1, true)?;
            }
            self.steps(&[
                (TX_CLK_RST_CTRL_MCLK_CONTROL, 1, 1),
                (TX_CLK_RST_CTRL_FS_CNT_CONTROL, 1, 1),
            ])
        } else {
            self.steps(&[
                (TX_CLK_RST_CTRL_FS_CNT_CONTROL, 1, 0),
                (TX_CLK_RST_CTRL_MCLK_CONTROL, 1, 0),
            ])
        }
    }
    fn rx_clock(&self, on: bool) -> Result<()> {
        let mclk = RX_CLK_RST_CTRL_MCLK_CONTROL;
        let fs = RX_CLK_RST_CTRL_FS_CNT_CONTROL;
        if on {
            self.steps(&[(mclk, 1, 1), (mclk, 2, 2), (fs, 2, 0), (fs, 1, 1)])
        } else {
            self.steps(&[(fs, 1, 0), (fs, 2, 2), (mclk, 2, 0), (mclk, 1, 0)])
        }
    }
    fn link(&self, reg: Reg<u32>, on: bool, reset: bool) -> Result<()> {
        if on && reset {
            self.steps(&[(reg, 2, 2), (reg, 1, 1), (reg, 2, 0)])
        } else {
            self.bits(reg, 1, on)
        }
    }
}
impl<M: Mmio> Controller<M> {
    pub(crate) fn check_slot<C: Clocks + ?Sized>(&self, c: &C) -> Result<()> {
        if self.demand.clocks(self.cfg) != c.requested() {
            return Err(Error::Invalid(Invalid::Slot));
        }
        Ok(())
    }
    pub(crate) async fn reset_mux<C: Clocks + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut C,
        h: &H,
    ) -> Result<()> {
        vote(c, h, votes(self.cfg, Mask::RX | self.cfg.rx_root.receive())).await?;
        self.io.source(true)?;
        self.io.source(false)?;
        vote(c, h, self.cfg.hardware).await
    }
    fn gate(&mut self, next: Demand) -> Result<()> {
        let cfg = self.cfg;
        let version = self.chip.ok_or(STATE)?.version;
        let old = self.demand;
        if old == Demand::IDLE && cfg.frame_sync {
            self.io.frame(true)?;
        }
        let tx = next.tx_mclk(cfg);
        let rx = next.rx.is_some();
        let cap = next.link.is_some();
        if !old.tx_mclk(cfg) && tx {
            self.io.tx_clock(true, version)?;
        }
        if old.rx.is_none() && rx {
            self.io.rx_clock(true)?;
        }
        if old.rx.is_some() != rx {
            self.io
                .link(RX_CLK_RST_CTRL_SWR_CONTROL, rx, self.reset & 1 != 0)?;
            self.reset &= !1;
        }
        if old.link.is_some() != cap {
            let reg = match cfg.capture_bus {
                Bank::Tx => TX_CLK_RST_CTRL_SWR_CONTROL,
                Bank::Va => VA_CLK_RST_CTRL_SWR_CONTROL,
            };
            self.io.link(reg, cap, self.reset & 2 != 0)?;
            self.reset &= !2;
        }
        if old.rx.is_some() && !rx {
            self.io.rx_clock(false)?;
        }
        if old.tx_mclk(cfg) && !tx {
            self.io.tx_clock(false, version)?;
        }
        if old.haptics != next.haptics {
            let io = self.haptics.as_ref().ok_or(LINK)?;
            haptics::link(io, next.haptics, self.reset & 4 != 0)?;
            self.reset &= !4;
        }
        if next == Demand::IDLE && cfg.frame_sync {
            self.io.frame(false)?;
        }
        Ok(())
    }
    pub(crate) async fn transition<C: Clocks + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
        next: Demand,
    ) -> Result<()> {
        let old = self.demand;
        if old == next {
            return Ok(());
        }
        let cfg = self.cfg;
        let change = old.native(cfg) != next.native(cfg);
        let desired = next.clocks(cfg);
        let mut bridge = old.clocks(cfg) | desired;
        if change {
            bridge |= votes(cfg, cfg.rx_root.receive());
        }
        if cfg.capture_bus == Bank::Va && old.link != next.link {
            bridge |= votes(cfg, Mask::TX);
        }
        // Both inputs must be running during a GFMUX switch. Keep
        // old clocks until their last local client is off.
        vote(c, h, bridge).await?;
        if change && next.native(cfg) {
            self.io.source(true)?;
        }
        self.gate(next)?;
        if change && old.native(cfg) {
            self.io.source(false)?;
        }
        vote(c, h, desired).await?;
        self.demand = next;
        Ok(())
    }
    /// Whether the link of the haptic amplifier runs.
    pub const fn haptic_source(&self) -> bool {
        self.demand.haptics
    }
    /// Run or release the SoundWire link of the second speaker macro. Stop
    /// its manager before the release.
    pub async fn haptic_link<C: Clocks + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
        on: bool,
    ) -> Result<()> {
        self.running()?;
        self.check_slot(c)?;
        if self.haptics.is_none() {
            return Err(LINK);
        }
        if on == self.demand.haptics {
            return Ok(());
        }
        let next = Demand {
            haptics: on,
            ..self.demand
        };
        self.begin(h);
        let res = self.transition(c, h, next).await;
        self.finish(h, res)
    }
    /// Clock family held for the receive SoundWire host.
    pub const fn receive_family(&self) -> Option<Family> {
        self.demand.rx
    }
    /// Run the receive link with the chosen clock family or release it
    /// with `None`. Drain streams and the manager before changing families.
    pub async fn receive_link<C: Clocks + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
        family: Option<Family>,
    ) -> Result<()> {
        self.running()?;
        self.check_slot(c)?;
        let old = self.demand.rx;
        if old == family {
            return Ok(());
        }
        if old.is_some()
            && (family.is_some()
                || self.playback.iter().any(Option::is_some)
                || !self.filters.idle())
        {
            return Err(BUSY);
        }
        let next = Demand {
            rx: family,
            ..self.demand
        };
        if next.native(self.cfg) && self.io.rx_mux.is_none() {
            return Err(Error::Unsupported(Unsupported::Mux));
        }
        self.begin(h);
        let res = self.transition(c, h, next).await;
        self.finish(h, res)
    }
    /// Capture SoundWire clock request. A voice request migrates to
    /// the transmit core automatically while that core is active.
    pub const fn capture_source(&self) -> Option<Bank> {
        self.demand.link
    }
    /// Keep the capture host powered for control or recording. A TX-hosted
    /// link requires the transmit source. Pass `None` to power down.
    pub async fn capture_link<C: Clocks + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
        source: Option<Bank>,
    ) -> Result<()> {
        self.running()?;
        self.check_slot(c)?;
        if source == self.demand.link {
            return Ok(());
        }
        if source == Some(Bank::Va) && self.cfg.capture_bus == Bank::Tx {
            return Err(LINK);
        }
        if source.is_none() && self.capture.on_wire() {
            return Err(BUSY);
        }
        let next = Demand {
            link: source,
            ..self.demand
        };
        self.begin(h);
        let res = self.transition(c, h, next).await;
        self.finish(h, res)
    }
}
