//! External effects owned by the caller. No clock, supply or reset
//! provider is selected by the UFS driver. An absent optional property
//! (a muxed TX1 clock, for example) is a successful request in that
//! caller's implementation.

use super::{Qcom, Rates};
use crate::{Result, wire::uic::PaLayerAttr};
use hw::{Barrier, Hal, Mmio, wait};

/// Reset lines outside the host mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reset {
    /// External device reset, expressed as logical assertion.
    Device,
    /// UFS host reset provided by the clock controller.
    Host,
}

/// Switchable PHY resources, in dependency order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Gate {
    /// VDDA_PHY analogue power.
    Analog,
    /// VDDA_PLL, also supplying the reference LDOs.
    Pll,
    /// PHY interface clock.
    Interface,
    /// Input reference source.
    ReferenceSource,
    /// Optional intermediate reference parent.
    ReferenceParent,
    /// PHY reference clock.
    Reference,
    /// AUX reference clock.
    Auxiliary,
    /// Optional VDDP_REF_CLK. For a host-side vote that must persist
    /// during analogue collapse, select [super::RuntimePhy::CollapseKeepPad].
    Pad,
    /// RX symbol clock for the indicated physical lane.
    Rx(u8),
    /// TX symbol clock for the indicated physical lane.
    Tx(u8),
}

impl Gate {
    /// QMP v3 active supply constraints with the caller's load in µA.
    /// Clock gates return `None`. Use separate consumer slots even if
    /// the PLL and reference pads share one physical supply.
    ///
    /// linux: phy-qcom-ufs.c ufs_qcom_phy_init_vreg and
    /// ufs-qcom.c ufs_qcom_parse_reg_info.
    #[must_use]
    pub const fn supply(self, load_ua: u32) -> Option<regulator::demand::Demand> {
        let voltage = match self {
            Self::Analog => (800_000, 925_000),
            Self::Pll => (1_200_000, 1_800_000),
            Self::Pad => (1_200_000, 1_200_000),
            _ => return None,
        };
        Some(regulator::demand::Demand {
            enabled: true,
            voltage: Some(voltage),
            load_ua: Some(load_ua),
        })
    }
}

/// Effects in the platform's clock, power and interconnect domains.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Assert (true) or release (false) a reset.
    Reset(Reset, bool),
    /// Acquire (true) or release (false) one clock or supply.
    Gate(Gate, bool),
    /// Change both core clock rates. On error leave both unchanged or
    /// mark the pair for [Resources::recover].
    Rates(Rates),
    /// Restore slots through the external secure provider after each
    /// successful HCE, or revoke them before power removal (None).
    /// The provider owns all key material and slot lifetimes.
    Ice(Option<qcom_ice::Profile>),
    /// Request interconnect bandwidth for the negotiated mode. `None`
    /// releases this host's vote at runtime suspend or shutdown. [`super::bandwidth`]
    /// resolves the corresponding pair of interconnect votes.
    Bandwidth(Option<PaLayerAttr>),
}

pub use crate::platform::Resources;

// linux: ufs_qcom_phy_power_on(), ufs_qcom_phy_enable_ref_clk(),
// ufs_qcom_enable_lane_clks(). The lane clocks are sourced by the PHY.
const GATES: &[Gate] = &[
    Gate::Analog,
    Gate::Pll,
    Gate::Interface,
    Gate::ReferenceSource,
    Gate::ReferenceParent,
    Gate::Reference,
    Gate::Auxiliary,
    Gate::Pad,
    Gate::Rx(0),
    Gate::Tx(0),
    Gate::Rx(1),
    Gate::Tx(1),
];
pub(super) const BASE: usize = 8;

impl<P: Mmio, R: Resources<Action>> Qcom<P, R> {
    // The live resources are a prefix plus an optional retained pad.
    // A failed request leaves the prefix at the last confirmed edge.
    pub(super) async fn gates<B: Barrier + ?Sized>(&mut self, b: &B, target: usize) -> Result<()> {
        // Recover a previous shutdown that stopped part way through the
        // base clocks, with the analogue rail still live. Requests for
        // symbol clocks always follow a powered base. Do not rewrite
        // power control after PCS lock, or on a retained wake.
        if self.live != 0 && self.live <= BASE && target == BASE {
            self.phy.power(b, true)?;
        }
        for (i, &g) in GATES.iter().enumerate().take(target).skip(self.live) {
            if g == Gate::Pad && self.pad_held {
                self.pad_held = false;
            } else {
                self.resources.apply(Action::Gate(g, true)).await?;
            }
            self.live = i + 1;
            if g == Gate::Analog {
                self.phy.power(b, true)?;
            }
        }
        self.lower(target.max(BASE), false).await?;
        if target == 0 {
            // Cold shutdown releases external resources even on removal.
            let power = if self.live == 0 {
                Ok(())
            } else {
                self.phy.power(b, false)
            };
            self.lower(0, false).await?;
            return power;
        }
        Ok(())
    }

    // linux: ufs_qcom_setup_clocks, ufs_qcom_phy_power_off and
    // ufs_qcom_phy_qmp_v3_power_control. Keep all remaining supplies
    // for retry if the analogue collapse cannot be confirmed.
    pub(super) async fn collapse<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        keep_pad: bool,
    ) -> Result<()> {
        if self.live != 0 {
            self.phy.power(b, false)?;
        }
        self.lower(0, keep_pad).await
    }

    async fn lower(&mut self, target: usize, keep_pad: bool) -> Result<()> {
        // Cold shutdown can follow a partially completed runtime park.
        if target == 0 && self.pad_held && !keep_pad {
            self.resources.apply(Action::Gate(Gate::Pad, false)).await?;
            self.pad_held = false;
        }
        while self.live > target {
            let g = GATES[self.live - 1];
            if g == Gate::Pad && keep_pad {
                self.pad_held = true;
            } else {
                self.resources.apply(Action::Gate(g, false)).await?;
            }
            self.live -= 1;
        }
        Ok(())
    }

    /// linux: `ufs_qcom_device_reset()`, `ufs_qcom_host_reset()`.
    /// The host reset spans at least four sleep clock cycles.
    pub(super) async fn reset<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        let t = self.timeouts;
        for (line, hold, release) in [
            (Reset::Device, t.device_reset, t.device_reset),
            (Reset::Host, t.host_reset, t.host_release),
        ] {
            self.resources.apply(Action::Reset(line, true)).await?;
            wait::delay(h, hold).await;
            self.resources.apply(Action::Reset(line, false)).await?;
            wait::delay(h, release).await;
        }
        Ok(())
    }
}
