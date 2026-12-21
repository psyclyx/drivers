//! Root-port link power management. The USB core determines whether
//! the device can participate and supplies exit latencies from the BOS.
//! Program the slot's maximum exit latency before enabling a deeper state.
//! Disable the port timeout first when reducing the slot allowance.
//!
//! linux: `xhci.c xhci_set_usb2_hardware_lpm`, `xhci_enable_usb3_lpm_timeout`
//! and `xhci-hub.c xhci_hub_control`.
use crate::{
    Error, Fault, Invalid, Port, Quirks, Result,
    regs::{Hcsparams3, PortRegs, Porthlpmc, PortpmscUsb2 as P2, PortpmscUsb3 as P3, ProtocolCap2},
    wire::usb::{EndpointDescriptor, TransferKind},
};
use hw::{Diag, Mmio, Sleep};

/// Best effort service latency table, microseconds by 4-bit BESL.
/// linux: `xhci_besl_encoding`.
pub const BESL_US: [u16; 16] = [
    125, 150, 200, 300, 400, 500, 1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000, 9000, 10000,
];

/// USB 2 L1 policy for an LPM-capable device directly on the root hub.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Usb2Lpm {
    /// Device advertises BESL support.
    pub besl: bool,
    /// Valid baseline BESL if present.
    pub baseline: Option<u8>,
    /// Valid deep BESL if present.
    pub deep: Option<u8>,
    /// Default HIRD/BESL on a BLC host.
    pub fallback: u8,
    /// L1 timeout in microseconds.
    pub timeout_us: u16,
}
impl Usb2Lpm {
    /// Linux defaults for a HIRD device. Fill the BESL fields from BOS.
    pub const LINUX: Self = Self {
        besl: false,
        baseline: None,
        deep: None,
        fallback: 4,
        timeout_us: 128,
    };

    /// Build from the USB core's validated extension.
    #[cfg(feature = "usb")]
    #[must_use]
    pub fn from_bos(ext: usb::wire::Usb2Extension) -> Option<Self> {
        ext.lpm_support().then_some(Self {
            besl: ext.besl_support(),
            baseline: ext.besl_baseline(),
            deep: ext.besl_deep(),
            ..Self::LINUX
        })
    }

    /// Encode HIRD or BESL using the host's U2 device exit latency.
    /// linux: `xhci_calculate_hird_besl` and `xhci_calculate_usb2_hw_lpm_params`.
    pub fn plan(self, slot: u8, blc: bool, host_delay_us: u16) -> Result<Usb2Plan> {
        if slot == 0
            || self.fallback > 15
            || self.baseline.is_some_and(|v| v > 15)
            || self.deep.is_some_and(|v| v > 15)
        {
            return Err(Invalid::LinkPower.into());
        }
        let (hird, control, mel) = if blc {
            let hird = if self.besl {
                self.baseline.unwrap_or(self.fallback)
            } else {
                self.fallback
            };
            let ctl = Porthlpmc(0)
                .with(Porthlpmc::HIRDM, u32::from(self.deep.is_some()))
                .with(Porthlpmc::L1_TIMEOUT, u32::from(self.timeout_us / 256))
                .with(Porthlpmc::BESLD, u32::from(self.deep.unwrap_or(0)));
            (hird, Some(ctl), BESL_US[usize::from(hird)])
        } else {
            let hird = if self.besl {
                let host = BESL_US
                    .iter()
                    .position(|&v| v >= host_delay_us)
                    .unwrap_or(16) as u8;
                host + self.baseline.or(self.deep).unwrap_or(0)
            } else {
                host_delay_us.saturating_sub(50).div_ceil(75).min(15) as u8
            };
            (hird.min(15), None, 0)
        };
        Ok(Usb2Plan {
            slot,
            hird,
            control,
            mel,
        })
    }
}

/// Encoded USB 2 hardware LPM settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Usb2Plan {
    slot: u8,
    hird: u8,
    control: Option<Porthlpmc>,
    mel: u16,
}
impl Usb2Plan {
    /// HIRD/BESL field.
    #[must_use]
    pub const fn hird(self) -> u8 {
        self.hird
    }
    /// Optional PORTHLPMC value.
    #[must_use]
    pub const fn control(self) -> Option<Porthlpmc> {
        self.control
    }
    /// Required slot maximum exit latency in microseconds.
    #[must_use]
    pub const fn max_exit_latency(self) -> u16 {
        self.mel
    }
}

/// USB 3 LPM parameters for one low-power state in nanoseconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Latency {
    /// Maximum exit latency.
    pub mel: u32,
    /// Path exit latency.
    pub pel: u32,
    /// System exit latency.
    pub sel: u32,
}
#[cfg(feature = "usb")]
impl From<usb::lpm::LpmParams> for Latency {
    fn from(p: usb::lpm::LpmParams) -> Self {
        Self {
            mel: p.mel,
            pel: p.pel,
            sel: p.sel,
        }
    }
}

/// USB 3 LPM policy. A missing state is disabled.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Usb3Lpm {
    /// U1 parameters.
    pub u1: Option<Latency>,
    /// U2 parameters.
    pub u2: Option<Latency>,
    /// The USB class requires the device to initiate LPM.
    pub device_only: bool,
    /// Device U2 exit latency in microseconds from the SuperSpeed BOS capability.
    pub u2_exit_us: u16,
}

/// USB 3 hub timeout bytes and xHCI slot maximum exit latency.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Usb3Plan {
    u1: u8,
    u2: u8,
    mel: u16,
}
impl Usb3Plan {
    /// Zero disables U1, FF permits device initiation only, otherwise µs.
    #[must_use]
    pub const fn u1(self) -> u8 {
        self.u1
    }
    /// Zero disables U2, FF permits device initiation only, otherwise units of 256 µs.
    #[must_use]
    pub const fn u2(self) -> u8 {
        self.u2
    }
    /// Maximum enabled exit latency rounded up to whole microseconds.
    #[must_use]
    pub const fn max_exit_latency(self) -> u16 {
        self.mel
    }
}

fn encoded(p: Latency, ns: u64, u1: bool, device_only: bool) -> u8 {
    let (unit, max, limit) = if u1 {
        (1000, 127, 255_000)
    } else {
        (256_000, 254, 65_535_000)
    };
    let timeout = ns.max(u64::from(u1)).div_ceil(unit);
    if !device_only && timeout <= max {
        return timeout as u8;
    }
    if p.pel <= limit && p.sel <= limit {
        255
    } else {
        0
    }
}

impl Usb3Lpm {
    /// Derive timeout fields for the active endpoints, including EP0.
    /// `tier` is two for directly attached devices. The normal policy
    /// uses SEL. Intel and Zhaoxin hosts also constrain timeouts by
    /// endpoint type, service interval and topology depth.
    /// linux: `xhci_calculate_u1_timeout`, `xhci_calculate_u2_timeout`,
    /// `xhci_check_tier_policy`, `calculate_max_exit_latency`.
    #[must_use]
    pub fn plan(
        self,
        q: Quirks,
        tier: u8,
        endpoints: impl IntoIterator<Item = EndpointDescriptor>,
    ) -> Usb3Plan {
        let intel = q.contains(Quirks::INTEL_HOST);
        let zhaoxin = q.contains(Quirks::ZHAOXIN_HOST);
        if !q.contains(Quirks::LPM_SUPPORT) || tier < 2 || intel && tier > 3 || zhaoxin && tier > 2
        {
            return Usb3Plan::default();
        }
        let (p1, p2) = (self.u1.unwrap_or_default(), self.u2.unwrap_or_default());
        let sel = u64::from(p1.sel);
        let (mut t1, mut t2) = (sel, u64::from(p2.sel));
        if intel || zhaoxin {
            t1 = 3 * sel; // control endpoint
            t2 = 10_000_000u64.max(u64::from(self.u2_exit_us) * 1000);
        }
        let mut shortest = u64::MAX;
        for ep in endpoints {
            let kind = ep.kind();
            let interval = if matches!(kind, TransferKind::Interrupt | TransferKind::Isochronous) {
                if !(1..=16).contains(&ep.interval) {
                    return Usb3Plan::default();
                }
                let ns = 125_000_u64 << (ep.interval - 1);
                shortest = shortest.min(ns);
                ns
            } else {
                0
            };
            if intel || zhaoxin {
                t1 = t1.max(match kind {
                    TransferKind::Bulk => 5 * sel,
                    TransferKind::Control => 3 * sel,
                    TransferKind::Interrupt if ep.attributes & 0x30 == 0x10 => 3 * sel,
                    _ => (interval * 105).div_ceil(100).max(2 * sel),
                });
                t2 = t2.max(interval);
            }
        }
        let enable = |p: Option<Latency>, ns, u1| {
            let Some(p) = p else {
                return 0;
            };
            if shortest <= u64::from(p.mel) || p.mel > 65_535_000 {
                return 0;
            }
            encoded(p, ns, u1, self.device_only)
        };
        let u1 = enable(self.u1, t1, true);
        let u2 = enable(self.u2, t2, false);
        let mel1 = if u1 == 0 { 0 } else { p1.mel };
        let mel2 = if u2 == 0 { 0 } else { p2.mel };
        Usb3Plan {
            u1,
            u2,
            mel: mel1.max(mel2).div_ceil(1000) as u16,
        }
    }
}

impl<M: Mmio> Port<'_, M> {
    fn checked_pm(&self) -> Result<u32> {
        let v = self.portpmsc();
        if v == u32::MAX {
            Err(Error::Gone)
        } else {
            Ok(v)
        }
    }
    fn set_pm(&self, word: u32, mask: u32) -> Result<u32> {
        self.regs.write(PortRegs::PORTPMSC, word);
        let got = self.checked_pm()?;
        if (got ^ word) & mask != 0 {
            return Err(Fault::LinkPower.into());
        }
        Ok(got)
    }

    /// Check the port HLC/BLC capabilities, host quirks and slot range.
    pub fn usb2_plan(&self, slot: u8, policy: Usb2Lpm) -> Result<Usb2Plan> {
        let Some(cap) = self.ctrl.port_map().protocol(self.id()) else {
            return Err(Invalid::LinkPower.into());
        };
        if self.is_usb3()
            || !cap.hardware_lpm()
            || self.ctrl.quirks().contains(Quirks::HW_LPM_DISABLE)
            || slot > self.ctrl.capabilities().max_slots()
        {
            return Err(Invalid::LinkPower.into());
        }
        let delay = self
            .ctrl
            .capabilities()
            .hcsparams3
            .get(Hcsparams3::U2_LATENCY);
        policy.plan(slot, cap.dword2.0 & ProtocolCap2::BLC != 0, delay as u16)
    }

    /// Enable hardware USB 2 L1 with the selected plan, or disable and
    /// wait for U0. For BLC update the slot MEL around this operation.
    pub async fn set_usb2_lpm(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        plan: Option<Usb2Plan>,
    ) -> Result<()> {
        if self.is_usb3() {
            return Err(Invalid::LinkPower.into());
        }
        let mask = P2::RWE.mask() | P2::BESL.mask() | P2::L1_DEVICE_SLOT.mask() | P2::HLE.mask();
        let old = self.checked_pm()?;
        let disabled = old & !mask;
        if let Some(p) = plan {
            if self.usb2_plan(p.slot, Usb2Lpm::LINUX)?.control.is_some() != p.control.is_some() {
                return Err(Invalid::LinkPower.into());
            }
            if old & P2::HLE.mask() != 0 {
                self.set_pm(disabled, mask)?;
            }
            if let Some(ctl) = p.control {
                self.regs.write(PortRegs::PORTHLPMC, ctl);
                let got = self.regs.read(PortRegs::PORTHLPMC);
                if got.0 == u32::MAX {
                    return Err(Error::Gone);
                }
                if got != ctl {
                    return Err(Fault::LinkPower.into());
                }
            }
            let fields = P2(disabled)
                .with(P2::RWE, 1)
                .with(P2::BESL, u32::from(p.hird))
                .with(P2::L1_DEVICE_SLOT, u32::from(p.slot));
            let staged = self.set_pm(fields.0, mask)?;
            self.set_pm(staged | P2::HLE.mask(), mask)?;
        } else {
            self.set_pm(disabled, mask)?;
            self.wait_active(h).await?;
        }
        Ok(())
    }

    /// Write both SuperSpeed hub timeouts preserving Force LinkPM Accept.
    pub fn set_usb3_lpm(&self, plan: Usb3Plan) -> Result<()> {
        if !self.is_usb3()
            || plan != Usb3Plan::default() && !self.ctrl.quirks().contains(Quirks::LPM_SUPPORT)
        {
            return Err(Invalid::LinkPower.into());
        }
        let pm = P3(self.checked_pm()?)
            .with(P3::U1_TIMEOUT, u32::from(plan.u1))
            .with(P3::U2_TIMEOUT, u32::from(plan.u2));
        self.set_pm(pm.0, P3::U1_TIMEOUT.mask() | P3::U2_TIMEOUT.mask())?;
        Ok(())
    }
}
