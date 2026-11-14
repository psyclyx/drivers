//! Controller quirks, from Linux `xhci_pci_quirks()` in
//! `drivers/usb/host/xhci-pci.c` and the `XHCI_*` flags in `xhci.h`.
//!
//! [`Quirks`] uses the same bit numbers as Linux so a value printed by
//! either can be read against the other. [`pci_quirks`] is the table,
//! keyed on PCI vendor/device/revision plus the interface version, as a
//! pure function. Each flag's doc comment says what it changes *in this
//! crate*; flags that only affect Linux's PCI glue, power management or
//! features this crate does not implement are kept for completeness and
//! marked "not applicable here" so the caller's glue can act on them.

use core::ops::{BitOr, BitOrAssign};

use crate::wire::context::IntervalLimits;

/// A set of quirk flags, bit-compatible with Linux `xhci->quirks`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct Quirks(pub u64);

impl Quirks {
    /// No quirks.
    pub const NONE: Self = Self(0);

    /// Bit 0: never clear the chain bit on Link TRBs (xHCI 0.95 hosts).
    /// Here: `TrbRing` is built with `chain_links = true`.
    pub const LINK_TRB_QUIRK: Self = Self(1 << 0);
    /// Bit 1: deprecated Fresco Logic evaluation hardware flag. No effect.
    pub const RESET_EP_QUIRK: Self = Self(1 << 1);
    /// Bit 2: NEC hosts. Here: vendor event type 48 is decoded as a
    /// Command Completion Event, and the command doorbell is rung after
    /// start (`xhci_run_finished`).
    pub const NEC_HOST: Self = Self(1 << 2);
    /// Bit 3: AMD PLL workaround in `pci-quirks.c` (isoch only). Not
    /// applicable here.
    pub const AMD_PLL_FIX: Self = Self(1 << 3);
    /// Bit 4: ignore a Success Transfer Event that follows a Short Packet
    /// event for the same TD. Set for every host above 0.96 in
    /// `xhci_gen_setup`; here `TransferRing::complete` applies it whenever
    /// set.
    pub const SPURIOUS_SUCCESS: Self = Self(1 << 4);
    /// Bit 5: Intel Panther Point can only handle 64 active endpoint
    /// contexts and does not say so. Here: [`Quirks::endpoint_limit`]
    /// returns the limit; the caller's USB core must count.
    pub const EP_LIMIT_QUIRK: Self = Self(1 << 5);
    /// Bit 6: Fresco Logic advertises MSI but never raises it. For the
    /// caller's interrupt setup; not applicable here.
    pub const BROKEN_MSI: Self = Self(1 << 6);
    /// Bit 7: controller loses state over suspend; reset on resume. Power
    /// management is the caller's; not applicable here.
    pub const RESET_ON_RESUME: Self = Self(1 << 7);
    /// Bit 8: software bandwidth checking (Panther Point). Not implemented
    /// (this crate has no bandwidth tables); the caller must not
    /// over-subscribe periodic bandwidth.
    pub const SW_BW_CHECKING: Self = Self(1 << 8);
    /// Bit 9: AMD 0.96 hosts chain isoch Link TRBs. Isoch is not
    /// implemented here; for bulk rings it has no effect, as in Linux.
    pub const AMD_0X96_HOST: Self = Self(1 << 9);
    /// Bit 10: deprecated. No effect.
    pub const TRUST_TX_LENGTH: Self = Self(1 << 10);
    /// Bit 11: USB 3 LPM supported. Link power management is not
    /// implemented here.
    pub const LPM_SUPPORT: Self = Self(1 << 11);
    /// Bit 12: Intel host. Here: a 1 ms delay after setting HCRST before
    /// touching registers (`xhci_reset`).
    pub const INTEL_HOST: Self = Self(1 << 12);
    /// Bit 13: Panther Point / Lynx Point reboot workaround (switch ports
    /// to EHCI on shutdown). PCI glue; not applicable here.
    pub const SPURIOUS_REBOOT: Self = Self(1 << 13);
    /// Bit 14: compliance mode recovery timer (DMI-matched). Not
    /// implemented.
    pub const COMP_MODE_QUIRK: Self = Self(1 << 14);
    /// Bit 15: avoid Block Event Interrupt on isoch TRBs (Intel). Isoch
    /// is not implemented here.
    pub const AVOID_BEI: Self = Self(1 << 15);
    /// Bit 16: deprecated platform flag.
    pub const PLAT: Self = Self(1 << 16);
    /// Bit 17: slow suspend. Not applicable here.
    pub const SLOW_SUSPEND: Self = Self(1 << 17);
    /// Bit 18: spurious wakeup. Not applicable here.
    pub const SPURIOUS_WAKEUP: Self = Self(1 << 18);
    /// Bit 19: streams are broken. Streams are not implemented here.
    pub const BROKEN_STREAMS: Self = Self(1 << 19);
    /// Bit 20: Intel PME stuck. Suspend/resume MMIO poke; not applicable.
    pub const PME_STUCK_QUIRK: Self = Self(1 << 20);
    /// Bit 21: MediaTek host: 0.96 with 1.0 features. Here: TD Size and
    /// Setup Stage TRT use the 1.0 rules (`td_size`, `queue_control`).
    pub const MTK_HOST: Self = Self(1 << 21);
    /// Bit 22: Intel SSIC ports unused (Cherryview). Not applicable here.
    pub const SSIC_PORT_UNUSED: Self = Self(1 << 22);
    /// Bit 23: AC64 is set but 64-bit DMA does not work. Here:
    /// `Controller::ac64` reports false; the caller must hand out 32-bit
    /// bus addresses.
    pub const NO_64BIT_SUPPORT: Self = Self(1 << 23);
    /// Bit 24: Cold Attach Status missing on some Intel ports; resume path.
    /// Not applicable here.
    pub const MISSING_CAS: Self = Self(1 << 24);
    /// Bit 25: PORTSC.PED write does not disable the port. Here:
    /// `Port::disable` is a no-op.
    pub const BROKEN_PORT_PED: Self = Self(1 << 25);
    /// Bit 26: clamp periodic endpoint intervals at 7 (TI TUSB73x0). Here:
    /// `EndpointContext::from_descriptor` via [`Quirks::interval_limits`].
    pub const LIMIT_ENDPOINT_INTERVAL_7: Self = Self(1 << 26);
    /// Bit 27: disable U2 wake on AMD Promontory. Suspend path; not
    /// applicable here.
    pub const U2_DISABLE_WAKE: Self = Self(1 << 27);
    /// Bit 28: ASMedia 1042A flow control fix via PCI config space. The
    /// caller's PCI glue; not applicable here.
    pub const ASMEDIA_MODIFY_FLOWCONTROL: Self = Self(1 << 28);
    /// Bit 29: hardware LPM disabled. Not applicable here.
    pub const HW_LPM_DISABLE: Self = Self(1 << 29);
    /// Bit 30: suspend delay. Not applicable here.
    pub const SUSPEND_DELAY: Self = Self(1 << 30);
    /// Bit 31: Intel USB role switch. Not applicable here.
    pub const INTEL_USB_ROLE_SW: Self = Self(1 << 31);
    /// Bit 32: Renesas keeps the upper half of 64-bit registers across a
    /// reset. Here: `Controller::zero_64b_regs` implements the workaround;
    /// the caller invokes it only when the device is behind an IOMMU
    /// (Linux checks the IOMMU domain, which this crate cannot see).
    pub const ZERO_64B_REGS: Self = Self(1 << 32);
    /// Bit 33: allow runtime PM by default. Not applicable here.
    pub const DEFAULT_PM_RUNTIME_ALLOW: Self = Self(1 << 33);
    /// Bit 34: Cavium/Broadcom PHY PLL reset on disconnect. Not applicable
    /// here (vendor-specific registers).
    pub const RESET_PLL_ON_DISCONNECT: Self = Self(1 << 34);
    /// Bit 35: Synopsys broken suspend. Not applicable here.
    pub const SNPS_BROKEN_SUSPEND: Self = Self(1 << 35);
    /// Bit 37: skip PHY init (platform). Not applicable here.
    pub const SKIP_PHY_INIT: Self = Self(1 << 37);
    /// Bit 38: AMD "sparse" control register poke on suspend. Not
    /// applicable here.
    pub const DISABLE_SPARSE: Self = Self(1 << 38);
    /// Bit 39: scatter-gather TRB cache size limit (bounce buffers in the
    /// URB mapping path). Payload mapping is the caller's; not applicable.
    pub const SG_TRB_CACHE_SIZE_QUIRK: Self = Self(1 << 39);
    /// Bit 40: never soft-retry (Reset Endpoint with TSP) after a USB
    /// Transaction Error. Here: `TransferRing::complete` reports
    /// `Recovery::HardReset` instead of `SoftRetry`.
    pub const NO_SOFT_RETRY: Self = Self(1 << 40);
    /// Bit 41: broken D3cold suspend-to-idle. Not applicable here.
    pub const BROKEN_D3COLD_S2I: Self = Self(1 << 41);
    /// Bit 42: endpoint context DCS unreliable (platform hosts). Not
    /// applicable here (we never read DCS from the output context).
    pub const EP_CTX_BROKEN_DCS: Self = Self(1 << 42);
    /// Bit 43: clocks over suspend/resume. Not applicable here.
    pub const SUSPEND_RESUME_CLKS: Self = Self(1 << 43);
    /// Bit 44: Intel firmware expects the controller reset to defaults at
    /// shutdown. Here: `Controller::shutdown` resets when set.
    pub const RESET_TO_DEFAULT: Self = Self(1 << 44);
    /// Bit 45: the controller prefetches TRBs past the end of a segment.
    /// Here: [`Quirks::trb_overfetch`]; the caller allocates ring buffers
    /// with a segment of slack after the end (Linux doubles the segment
    /// pool element size).
    pub const TRB_OVERFETCH: Self = Self(1 << 45);
    /// Bit 46: Zhaoxin host. Here: protocol capability minor revision
    /// fix-up in `ProtocolCap::read`.
    pub const ZHAOXIN_HOST: Self = Self(1 << 46);
    /// Bit 47: 64-bit registers must be written high dword first. Here:
    /// `Controller::write64` honours it.
    pub const WRITE_64_HI_LO: Self = Self(1 << 47);
    /// Bit 48: Cadence stream context Rsvd0 clearing. Streams not
    /// implemented here.
    pub const CDNS_SCTX_QUIRK: Self = Self(1 << 48);
    /// Bit 49: Etron host. Here: a No Op TRB is inserted before a Setup
    /// Stage TRB that would otherwise sit right before a Link TRB on a
    /// SuperSpeed device's control ring (`xhci_queue_ctrl_tx`), and
    /// Reset Device is replaced by Disable Slot + Enable Slot
    /// (`xhci_discover_or_reset_device`).
    pub const ETRON_HOST: Self = Self(1 << 49);
    /// Bit 50: clamp periodic endpoint intervals at 9 (AMD, ATI Navi).
    /// Here: via [`Quirks::interval_limits`].
    pub const LIMIT_ENDPOINT_INTERVAL_9: Self = Self(1 << 50);

    /// Does the set contain every bit of `q`?
    #[inline(always)]
    #[must_use]
    pub const fn has(self, q: Self) -> bool {
        self.0 & q.0 == q.0
    }
    /// Does the set contain any bit of `q`?
    #[inline(always)]
    #[must_use]
    pub const fn any(self, q: Self) -> bool {
        self.0 & q.0 != 0
    }
    /// Union.
    #[inline(always)]
    #[must_use]
    pub const fn with(self, q: Self) -> Self {
        Self(self.0 | q.0)
    }

    /// The endpoint interval clamps for `EndpointContext::from_descriptor`.
    #[inline]
    #[must_use]
    pub const fn interval_limits(self) -> IntervalLimits {
        IntervalLimits {
            limit_9: self.has(Self::LIMIT_ENDPOINT_INTERVAL_9),
            limit_7: self.has(Self::LIMIT_ENDPOINT_INTERVAL_7),
        }
    }
    /// Active endpoint context limit the caller must enforce, if any
    /// (`xhci->limit_active_eps = 64` for Panther Point).
    #[inline]
    #[must_use]
    pub const fn endpoint_limit(self) -> Option<u32> {
        if self.has(Self::EP_LIMIT_QUIRK) {
            Some(64)
        } else {
            None
        }
    }
    /// Does the caller need to leave a segment of slack after every ring
    /// buffer?
    #[inline]
    #[must_use]
    pub const fn trb_overfetch(self) -> bool {
        self.has(Self::TRB_OVERFETCH)
    }
    /// Should Link TRBs always carry the chain bit?
    #[inline]
    #[must_use]
    pub const fn chain_links(self) -> bool {
        self.has(Self::LINK_TRB_QUIRK)
    }
}

impl BitOr for Quirks {
    type Output = Self;
    #[inline(always)]
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}
impl BitOrAssign for Quirks {
    #[inline(always)]
    fn bitor_assign(&mut self, rhs: Self) {
        self.0 |= rhs.0;
    }
}

/// PCI vendor IDs (Linux `include/linux/pci_ids.h`).
pub mod vendor {
    /// Fresco Logic.
    pub const FRESCO_LOGIC: u16 = 0x1b73;
    /// Etron.
    pub const ETRON: u16 = 0x1b6f;
    /// NEC.
    pub const NEC: u16 = 0x1033;
    /// AMD.
    pub const AMD: u16 = 0x1022;
    /// ATI.
    pub const ATI: u16 = 0x1002;
    /// Intel.
    pub const INTEL: u16 = 0x8086;
    /// Renesas.
    pub const RENESAS: u16 = 0x1912;
    /// VIA.
    pub const VIA: u16 = 0x1106;
    /// Phytium.
    pub const PHYTIUM: u16 = 0x1db7;
    /// ASMedia.
    pub const ASMEDIA: u16 = 0x1b21;
    /// Texas Instruments.
    pub const TI: u16 = 0x104c;
    /// Broadcom.
    pub const BROADCOM: u16 = 0x14e4;
    /// Cavium.
    pub const CAVIUM: u16 = 0x177d;
    /// Zhaoxin.
    pub const ZHAOXIN: u16 = 0x1d17;
    /// Cadence.
    pub const CDNS: u16 = 0x17cd;
}

/// PCI device IDs named in `xhci-pci.c`.
pub mod device {
    /// Fresco Logic PDK.
    pub const FRESCO_LOGIC_PDK: u16 = 0x1000;
    /// Fresco Logic FL1009.
    pub const FRESCO_LOGIC_FL1009: u16 = 0x1009;
    /// Fresco Logic FL1100.
    pub const FRESCO_LOGIC_FL1100: u16 = 0x1100;
    /// Fresco Logic FL1400.
    pub const FRESCO_LOGIC_FL1400: u16 = 0x1400;
    /// Etron EJ168.
    pub const ETRON_EJ168: u16 = 0x7023;
    /// Etron EJ188.
    pub const ETRON_EJ188: u16 = 0x7052;
    /// VIA VL805.
    pub const VIA_VL805: u16 = 0x3483;
    /// Intel Panther Point.
    pub const INTEL_PANTHERPOINT: u16 = 0x1e31;
    /// Intel Lynx Point.
    pub const INTEL_LYNXPOINT: u16 = 0x8c31;
    /// Intel Lynx Point LP.
    pub const INTEL_LYNXPOINT_LP: u16 = 0x9c31;
    /// Intel Wildcat Point LP.
    pub const INTEL_WILDCATPOINT_LP: u16 = 0x9cb1;
    /// Intel Cherryview.
    pub const INTEL_CHERRYVIEW: u16 = 0x22b5;
    /// Intel Sunrise Point H.
    pub const INTEL_SUNRISEPOINT_H: u16 = 0xa12f;
    /// Intel Sunrise Point LP.
    pub const INTEL_SUNRISEPOINT_LP: u16 = 0x9d2f;
    /// Intel Broxton M.
    pub const INTEL_BROXTON_M: u16 = 0x0aa8;
    /// Intel Broxton B.
    pub const INTEL_BROXTON_B: u16 = 0x1aa8;
    /// Intel Apollo Lake.
    pub const INTEL_APOLLO_LAKE: u16 = 0x5aa8;
    /// Intel Denverton.
    pub const INTEL_DENVERTON: u16 = 0x19d0;
    /// Intel Ice Lake.
    pub const INTEL_ICE_LAKE: u16 = 0x8a13;
    /// Intel Tiger Lake.
    pub const INTEL_TIGER_LAKE: u16 = 0x9a13;
    /// Intel Tiger Lake PCH.
    pub const INTEL_TIGER_LAKE_PCH: u16 = 0xa0ed;
    /// Intel Comet Lake.
    pub const INTEL_COMET_LAKE: u16 = 0xa3af;
    /// Intel Alder Lake PCH.
    pub const INTEL_ALDER_LAKE_PCH: u16 = 0x51ed;
    /// Intel Alder Lake N PCH.
    pub const INTEL_ALDER_LAKE_N_PCH: u16 = 0x54ed;
    /// Intel Maple Ridge (Thunderbolt).
    pub const INTEL_MAPLE_RIDGE: u16 = 0x1138;
    /// Intel Alpine Ridge 2C.
    pub const INTEL_ALPINE_RIDGE_2C: u16 = 0x15b5;
    /// Intel Alpine Ridge 4C.
    pub const INTEL_ALPINE_RIDGE_4C: u16 = 0x15b6;
    /// Intel Alpine Ridge LP.
    pub const INTEL_ALPINE_RIDGE_LP: u16 = 0x15c1;
    /// Intel Alpine Ridge C 2C.
    pub const INTEL_ALPINE_RIDGE_C_2C: u16 = 0x15db;
    /// Intel Alpine Ridge C 4C.
    pub const INTEL_ALPINE_RIDGE_C_4C: u16 = 0x15d4;
    /// Intel Titan Ridge 2C.
    pub const INTEL_TITAN_RIDGE_2C: u16 = 0x15e9;
    /// Intel Titan Ridge 4C.
    pub const INTEL_TITAN_RIDGE_4C: u16 = 0x15ec;
    /// Intel Titan Ridge DD.
    pub const INTEL_TITAN_RIDGE_DD: u16 = 0x15f0;
    /// Phytium.
    pub const PHYTIUM_XHCI: u16 = 0xdc27;
    /// AMD Ariel Type-C.
    pub const AMD_ARIEL_TYPEC: u16 = 0x13ed;
    /// AMD Ariel Type-A.
    pub const AMD_ARIEL_TYPEA: u16 = 0x13ee;
    /// AMD Starship.
    pub const AMD_STARSHIP: u16 = 0x148c;
    /// AMD Fireflight 15d4.
    pub const AMD_FIREFLIGHT_15D4: u16 = 0x15d4;
    /// AMD Fireflight 15d5.
    pub const AMD_FIREFLIGHT_15D5: u16 = 0x15d5;
    /// AMD Raven 15e0.
    pub const AMD_RAVEN_15E0: u16 = 0x15e0;
    /// AMD Raven 15e1.
    pub const AMD_RAVEN_15E1: u16 = 0x15e1;
    /// AMD Raven2.
    pub const AMD_RAVEN2: u16 = 0x15e5;
    /// AMD Renoir.
    pub const AMD_RENOIR: u16 = 0x1639;
    /// AMD Promontory A 4.
    pub const AMD_PROMONTORYA_4: u16 = 0x43b9;
    /// AMD Promontory A 3.
    pub const AMD_PROMONTORYA_3: u16 = 0x43ba;
    /// AMD Promontory A 2.
    pub const AMD_PROMONTORYA_2: u16 = 0x43bb;
    /// AMD Promontory A 1.
    pub const AMD_PROMONTORYA_1: u16 = 0x43bc;
    /// ATI Navi10 7316.
    pub const ATI_NAVI10_7316: u16 = 0x7316;
    /// ASMedia 1042.
    pub const ASMEDIA_1042: u16 = 0x1042;
    /// ASMedia 1042A.
    pub const ASMEDIA_1042A: u16 = 0x1142;
    /// ASMedia 1142.
    pub const ASMEDIA_1142: u16 = 0x1242;
    /// ASMedia 2142.
    pub const ASMEDIA_2142: u16 = 0x2142;
    /// ASMedia 3042.
    pub const ASMEDIA_3042: u16 = 0x3042;
    /// ASMedia 3242.
    pub const ASMEDIA_3242: u16 = 0x3242;
    /// TI TUSB73x0.
    pub const TI_TUSB73X0: u16 = 0x8241;
    /// Cadence USBSSP.
    pub const CDNS_USBSSP: u16 = 0x0200;
}

/// The quirk set Linux `xhci_pci_quirks()` computes for a PCI controller,
/// plus the version-derived flags from `xhci_gen_setup()`
/// (`SPURIOUS_SUCCESS` above 0.96, `DEFAULT_PM_RUNTIME_ALLOW` at 1.2+).
///
/// `AMD_PLL_FIX` depends on a chipset probe (`usb_amd_quirk_pll_check`)
/// and `COMP_MODE_QUIRK` on DMI data; neither is derivable from IDs, so
/// the caller ors them in if it knows.
#[must_use]
pub const fn pci_quirks(vendor_id: u16, device_id: u16, revision: u8, hci_version: u16) -> Quirks {
    use device as d;
    use vendor as v;
    let mut q = Quirks::NONE;

    if vendor_id == v::FRESCO_LOGIC
        && (device_id == d::FRESCO_LOGIC_PDK || device_id == d::FRESCO_LOGIC_FL1400)
    {
        if device_id == d::FRESCO_LOGIC_PDK && revision == 0x0 {
            q = q.with(Quirks::RESET_EP_QUIRK);
        }
        if device_id == d::FRESCO_LOGIC_PDK && revision == 0x4 {
            q = q.with(Quirks::SLOW_SUSPEND);
        }
        if device_id == d::FRESCO_LOGIC_PDK {
            q = q.with(Quirks::BROKEN_STREAMS);
        }
        q = q.with(Quirks::BROKEN_MSI);
    }
    if vendor_id == v::FRESCO_LOGIC && device_id == d::FRESCO_LOGIC_FL1009 {
        q = q.with(Quirks::BROKEN_STREAMS);
    }
    if vendor_id == v::NEC {
        q = q.with(Quirks::NEC_HOST);
    }
    if vendor_id == v::AMD
        && matches!(
            device_id,
            d::AMD_ARIEL_TYPEC
                | d::AMD_ARIEL_TYPEA
                | d::AMD_STARSHIP
                | d::AMD_FIREFLIGHT_15D4
                | d::AMD_FIREFLIGHT_15D5
                | d::AMD_RAVEN_15E0
                | d::AMD_RAVEN_15E1
                | d::AMD_RAVEN2
        )
    {
        q = q.with(Quirks::LIMIT_ENDPOINT_INTERVAL_9);
    }
    if vendor_id == v::ATI && device_id == d::ATI_NAVI10_7316 {
        q = q.with(Quirks::LIMIT_ENDPOINT_INTERVAL_9);
    }
    if vendor_id == v::AMD && hci_version == 0x96 {
        q = q.with(Quirks::AMD_0X96_HOST);
    }
    if vendor_id == v::AMD && matches!(device_id, 0x145c | 0x15e0 | 0x15e1 | 0x43bb) {
        q = q.with(Quirks::SUSPEND_DELAY);
    }
    if vendor_id == v::AMD && matches!(device_id, 0x15e0 | 0x15e1) {
        q = q.with(Quirks::SNPS_BROKEN_SUSPEND);
    }
    if vendor_id == v::AMD && device_id == 0x15e5 {
        q = q.with(Quirks::DISABLE_SPARSE).with(Quirks::RESET_ON_RESUME);
    }
    if vendor_id == v::AMD && device_id == 0x43f7 {
        q = q.with(Quirks::DEFAULT_PM_RUNTIME_ALLOW);
    }
    if vendor_id == v::AMD
        && matches!(
            device_id,
            d::AMD_PROMONTORYA_4
                | d::AMD_PROMONTORYA_3
                | d::AMD_PROMONTORYA_2
                | d::AMD_PROMONTORYA_1
        )
    {
        q = q.with(Quirks::U2_DISABLE_WAKE);
    }
    if vendor_id == v::AMD && device_id == d::AMD_RENOIR {
        q = q.with(Quirks::BROKEN_D3COLD_S2I);
    }
    if vendor_id == v::INTEL {
        q = q
            .with(Quirks::LPM_SUPPORT)
            .with(Quirks::INTEL_HOST)
            .with(Quirks::AVOID_BEI);
    }
    if vendor_id == v::INTEL && device_id == d::INTEL_PANTHERPOINT {
        q = q
            .with(Quirks::EP_LIMIT_QUIRK)
            .with(Quirks::SW_BW_CHECKING)
            .with(Quirks::SPURIOUS_REBOOT);
    }
    if vendor_id == v::INTEL
        && matches!(device_id, d::INTEL_LYNXPOINT_LP | d::INTEL_WILDCATPOINT_LP)
    {
        q = q
            .with(Quirks::SPURIOUS_REBOOT)
            .with(Quirks::SPURIOUS_WAKEUP);
    }
    if vendor_id == v::INTEL
        && matches!(
            device_id,
            d::INTEL_SUNRISEPOINT_LP
                | d::INTEL_SUNRISEPOINT_H
                | d::INTEL_CHERRYVIEW
                | d::INTEL_BROXTON_M
                | d::INTEL_BROXTON_B
                | d::INTEL_APOLLO_LAKE
                | d::INTEL_DENVERTON
                | d::INTEL_COMET_LAKE
        )
    {
        q = q.with(Quirks::PME_STUCK_QUIRK);
    }
    if vendor_id == v::INTEL && device_id == d::INTEL_CHERRYVIEW {
        q = q.with(Quirks::SSIC_PORT_UNUSED);
    }
    if vendor_id == v::INTEL
        && matches!(
            device_id,
            d::INTEL_CHERRYVIEW | d::INTEL_SUNRISEPOINT_LP | d::INTEL_APOLLO_LAKE
        )
    {
        q = q.with(Quirks::INTEL_USB_ROLE_SW);
    }
    if vendor_id == v::INTEL
        && matches!(
            device_id,
            d::INTEL_CHERRYVIEW
                | d::INTEL_SUNRISEPOINT_LP
                | d::INTEL_SUNRISEPOINT_H
                | d::INTEL_APOLLO_LAKE
                | d::INTEL_DENVERTON
        )
    {
        q = q.with(Quirks::MISSING_CAS);
    }
    if vendor_id == v::INTEL
        && matches!(
            device_id,
            d::INTEL_TIGER_LAKE_PCH | d::INTEL_ALDER_LAKE_PCH | d::INTEL_ALDER_LAKE_N_PCH
        )
    {
        q = q.with(Quirks::RESET_TO_DEFAULT);
    }
    if vendor_id == v::INTEL
        && matches!(
            device_id,
            d::INTEL_ALPINE_RIDGE_2C
                | d::INTEL_ALPINE_RIDGE_4C
                | d::INTEL_ALPINE_RIDGE_LP
                | d::INTEL_ALPINE_RIDGE_C_2C
                | d::INTEL_ALPINE_RIDGE_C_4C
                | d::INTEL_TITAN_RIDGE_2C
                | d::INTEL_TITAN_RIDGE_4C
                | d::INTEL_TITAN_RIDGE_DD
                | d::INTEL_ICE_LAKE
                | d::INTEL_TIGER_LAKE
                | d::INTEL_MAPLE_RIDGE
        )
    {
        q = q.with(Quirks::DEFAULT_PM_RUNTIME_ALLOW);
    }
    if vendor_id == v::ETRON && matches!(device_id, d::ETRON_EJ168 | d::ETRON_EJ188) {
        q = q
            .with(Quirks::ETRON_HOST)
            .with(Quirks::RESET_ON_RESUME)
            .with(Quirks::BROKEN_STREAMS)
            .with(Quirks::NO_SOFT_RETRY);
    }
    if vendor_id == v::RENESAS && device_id == 0x0014 {
        q = q.with(Quirks::ZERO_64B_REGS);
    }
    if vendor_id == v::RENESAS && device_id == 0x0015 {
        q = q.with(Quirks::RESET_ON_RESUME).with(Quirks::ZERO_64B_REGS);
    }
    if vendor_id == v::VIA {
        q = q.with(Quirks::RESET_ON_RESUME);
    }
    if vendor_id == v::PHYTIUM && device_id == d::PHYTIUM_XHCI {
        q = q.with(Quirks::RESET_ON_RESUME);
    }
    if vendor_id == v::VIA && device_id == 0x3432 {
        q = q.with(Quirks::BROKEN_STREAMS);
    }
    if vendor_id == v::VIA && device_id == d::VIA_VL805 {
        // Linux also limits the DMA mask to 36 bits here: see `dma_mask_bits`.
        q = q.with(Quirks::LPM_SUPPORT).with(Quirks::TRB_OVERFETCH);
    }
    if vendor_id == v::ASMEDIA && device_id == d::ASMEDIA_1042 {
        q = q
            .with(Quirks::SPURIOUS_SUCCESS)
            .with(Quirks::BROKEN_STREAMS);
    }
    if vendor_id == v::ASMEDIA && device_id == d::ASMEDIA_1042A {
        q = q
            .with(Quirks::NO_64BIT_SUPPORT)
            .with(Quirks::ASMEDIA_MODIFY_FLOWCONTROL);
    }
    if vendor_id == v::ASMEDIA
        && matches!(
            device_id,
            d::ASMEDIA_1142 | d::ASMEDIA_2142 | d::ASMEDIA_3242
        )
    {
        q = q.with(Quirks::NO_64BIT_SUPPORT);
    }
    if vendor_id == v::ASMEDIA && device_id == d::ASMEDIA_3042 {
        q = q.with(Quirks::RESET_ON_RESUME);
    }
    if vendor_id == v::TI && device_id == d::TI_TUSB73X0 {
        q = q.with(Quirks::LIMIT_ENDPOINT_INTERVAL_7);
    }
    if (vendor_id == v::BROADCOM || vendor_id == v::CAVIUM) && device_id == 0x9026 {
        q = q.with(Quirks::RESET_PLL_ON_DISCONNECT);
    }
    if vendor_id == v::AMD && matches!(device_id, d::AMD_PROMONTORYA_2 | d::AMD_PROMONTORYA_4) {
        q = q.with(Quirks::NO_SOFT_RETRY);
    }
    if vendor_id == v::ZHAOXIN {
        q = q.with(Quirks::ZHAOXIN_HOST).with(Quirks::LPM_SUPPORT);
        if device_id == 0x9202 {
            q = q.with(Quirks::RESET_ON_RESUME).with(Quirks::TRB_OVERFETCH);
        }
        if device_id == 0x9203 {
            q = q.with(Quirks::TRB_OVERFETCH);
        }
    }
    if vendor_id == v::CDNS && device_id == d::CDNS_USBSSP {
        q = q.with(Quirks::CDNS_SCTX_QUIRK);
    }
    if hci_version >= 0x120 {
        q = q.with(Quirks::DEFAULT_PM_RUNTIME_ALLOW);
    }
    // xhci_gen_setup(): 1.0+ hosts emit a spurious success after a short
    // transfer.
    if hci_version > 0x96 {
        q = q.with(Quirks::SPURIOUS_SUCCESS);
    }
    q
}

/// The DMA address width Linux configures for a controller: 36 bits for
/// the VIA VL805, else 64 when AC64 is set and `NO_64BIT_SUPPORT` is not,
/// else 32 (`xhci_gen_setup`, `xhci_pci_quirks`).
#[must_use]
pub const fn dma_mask_bits(vendor_id: u16, device_id: u16, ac64: bool, quirks: Quirks) -> u8 {
    if vendor_id == vendor::VIA && device_id == device::VIA_VL805 {
        return 36;
    }
    if ac64 && !quirks.has(Quirks::NO_64BIT_SUPPORT) {
        64
    } else {
        32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_matches_linux_spot_checks() {
        let q = pci_quirks(vendor::INTEL, device::INTEL_PANTHERPOINT, 0, 0x100);
        assert!(q.has(Quirks::INTEL_HOST | Quirks::LPM_SUPPORT | Quirks::AVOID_BEI));
        assert!(q.has(Quirks::EP_LIMIT_QUIRK | Quirks::SW_BW_CHECKING | Quirks::SPURIOUS_REBOOT));
        assert!(q.has(Quirks::SPURIOUS_SUCCESS));
        assert_eq!(q.endpoint_limit(), Some(64));

        let q = pci_quirks(vendor::NEC, 0x0194, 3, 0x96);
        assert!(q.has(Quirks::NEC_HOST));
        assert!(!q.has(Quirks::SPURIOUS_SUCCESS));

        let q = pci_quirks(vendor::AMD, 0x7814, 0x11, 0x96);
        assert!(q.has(Quirks::AMD_0X96_HOST));

        let q = pci_quirks(vendor::ETRON, device::ETRON_EJ168, 0, 0x100);
        assert!(q.has(
            Quirks::ETRON_HOST
                | Quirks::NO_SOFT_RETRY
                | Quirks::BROKEN_STREAMS
                | Quirks::RESET_ON_RESUME
        ));

        let q = pci_quirks(vendor::VIA, device::VIA_VL805, 0, 0x100);
        assert!(q.has(Quirks::TRB_OVERFETCH | Quirks::RESET_ON_RESUME | Quirks::LPM_SUPPORT));
        assert_eq!(dma_mask_bits(vendor::VIA, device::VIA_VL805, true, q), 36);

        let q = pci_quirks(vendor::ASMEDIA, device::ASMEDIA_1042A, 0, 0x100);
        assert!(q.has(Quirks::NO_64BIT_SUPPORT | Quirks::ASMEDIA_MODIFY_FLOWCONTROL));
        assert_eq!(
            dma_mask_bits(vendor::ASMEDIA, device::ASMEDIA_1042A, true, q),
            32
        );

        let q = pci_quirks(vendor::TI, device::TI_TUSB73X0, 0, 0x100);
        assert!(q.interval_limits().limit_7);
        let q = pci_quirks(vendor::AMD, device::AMD_RAVEN2, 0, 0x110);
        assert!(q.interval_limits().limit_9);
        assert!(q.has(Quirks::DISABLE_SPARSE | Quirks::RESET_ON_RESUME));

        let q = pci_quirks(vendor::FRESCO_LOGIC, device::FRESCO_LOGIC_PDK, 0x4, 0x96);
        assert!(q.has(Quirks::SLOW_SUSPEND | Quirks::BROKEN_STREAMS | Quirks::BROKEN_MSI));
        assert!(!q.has(Quirks::RESET_EP_QUIRK));

        let q = pci_quirks(vendor::RENESAS, 0x0015, 0, 0x100);
        assert!(q.has(Quirks::ZERO_64B_REGS | Quirks::RESET_ON_RESUME));

        let q = pci_quirks(0x1234, 0x5678, 0, 0x120);
        assert_eq!(
            q,
            Quirks::SPURIOUS_SUCCESS | Quirks::DEFAULT_PM_RUNTIME_ALLOW
        );
        assert_eq!(dma_mask_bits(0x1234, 0x5678, true, q), 64);
        assert_eq!(dma_mask_bits(0x1234, 0x5678, false, q), 32);
    }

    #[test]
    fn bits_match_linux_numbers() {
        assert_eq!(Quirks::LINK_TRB_QUIRK.0, 1 << 0);
        assert_eq!(Quirks::TRUST_TX_LENGTH.0, 1 << 10);
        assert_eq!(Quirks::ZERO_64B_REGS.0, 1 << 32);
        assert_eq!(Quirks::LIMIT_ENDPOINT_INTERVAL_9.0, 1 << 50);
    }
}
