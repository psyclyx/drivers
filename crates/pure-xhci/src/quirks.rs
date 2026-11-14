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

use pure_hw::{PciId, flags};

use crate::wire::context::IntervalLimits;

flags! {
    /// A set of quirk flags, bit-compatible with Linux `xhci->quirks`
    /// (`XHCI_*` in `drivers/usb/host/xhci.h`).
    pub struct Quirks(u64) {
    /// Bit 0: never clear the chain bit on Link TRBs (xHCI 0.95 hosts).
    /// Here: `TrbRing` is built with `chain_links = true`.
    LINK_TRB_QUIRK = 0, "XHCI_LINK_TRB_QUIRK";
    /// Bit 1: deprecated Fresco Logic evaluation hardware flag. No effect.
    RESET_EP_QUIRK = 1, "XHCI_RESET_EP_QUIRK";
    /// Bit 2: NEC hosts. Here: vendor event type 48 is decoded as a
    /// Command Completion Event, and the command doorbell is rung after
    /// start (`xhci_run_finished`).
    NEC_HOST = 2, "XHCI_NEC_HOST";
    /// Bit 3: AMD PLL workaround in `pci-quirks.c` (isoch only). Not
    /// applicable here.
    AMD_PLL_FIX = 3, "XHCI_AMD_PLL_FIX";
    /// Bit 4: ignore a Success Transfer Event that follows a Short Packet
    /// event for the same TD. Set for every host above 0.96 in
    /// `xhci_gen_setup`; here `TransferRing::complete` applies it whenever
    /// set.
    SPURIOUS_SUCCESS = 4, "XHCI_SPURIOUS_SUCCESS";
    /// Bit 5: Intel Panther Point can only handle 64 active endpoint
    /// contexts and does not say so. Here: [`Quirks::endpoint_limit`]
    /// returns the limit; the caller's USB core must count.
    EP_LIMIT_QUIRK = 5, "XHCI_EP_LIMIT_QUIRK";
    /// Bit 6: Fresco Logic advertises MSI but never raises it. For the
    /// caller's interrupt setup; not applicable here.
    BROKEN_MSI = 6, "XHCI_BROKEN_MSI";
    /// Bit 7: controller loses state over suspend; reset on resume. Power
    /// management is the caller's; not applicable here.
    RESET_ON_RESUME = 7, "XHCI_RESET_ON_RESUME";
    /// Bit 8: software bandwidth checking (Panther Point). Not implemented
    /// (this crate has no bandwidth tables); the caller must not
    /// over-subscribe periodic bandwidth.
    SW_BW_CHECKING = 8, "XHCI_SW_BW_CHECKING";
    /// Bit 9: AMD 0.96 hosts chain isoch Link TRBs. Isoch is not
    /// implemented here; for bulk rings it has no effect, as in Linux.
    AMD_0X96_HOST = 9, "XHCI_AMD_0x96_HOST";
    /// Bit 10: deprecated. No effect.
    TRUST_TX_LENGTH = 10, "XHCI_TRUST_TX_LENGTH";
    /// Bit 11: USB 3 LPM supported. Link power management is not
    /// implemented here.
    LPM_SUPPORT = 11, "XHCI_LPM_SUPPORT";
    /// Bit 12: Intel host. Here: a 1 ms delay after setting HCRST before
    /// touching registers (`xhci_reset`).
    INTEL_HOST = 12, "XHCI_INTEL_HOST";
    /// Bit 13: Panther Point / Lynx Point reboot workaround (switch ports
    /// to EHCI on shutdown). PCI glue; not applicable here.
    SPURIOUS_REBOOT = 13, "XHCI_SPURIOUS_REBOOT";
    /// Bit 14: compliance mode recovery timer (DMI-matched). Not
    /// implemented.
    COMP_MODE_QUIRK = 14, "XHCI_COMP_MODE_QUIRK";
    /// Bit 15: avoid Block Event Interrupt on isoch TRBs (Intel). Isoch
    /// is not implemented here.
    AVOID_BEI = 15, "XHCI_AVOID_BEI";
    /// Bit 16: deprecated platform flag.
    PLAT = 16, "XHCI_PLAT";
    /// Bit 17: slow suspend. Not applicable here.
    SLOW_SUSPEND = 17, "XHCI_SLOW_SUSPEND";
    /// Bit 18: spurious wakeup. Not applicable here.
    SPURIOUS_WAKEUP = 18, "XHCI_SPURIOUS_WAKEUP";
    /// Bit 19: streams are broken. Streams are not implemented here.
    BROKEN_STREAMS = 19, "XHCI_BROKEN_STREAMS";
    /// Bit 20: Intel PME stuck. Suspend/resume MMIO poke; not applicable.
    PME_STUCK_QUIRK = 20, "XHCI_PME_STUCK_QUIRK";
    /// Bit 21: MediaTek host: 0.96 with 1.0 features. Here: TD Size and
    /// Setup Stage TRT use the 1.0 rules (`td_size`, `queue_control`).
    MTK_HOST = 21, "XHCI_MTK_HOST";
    /// Bit 22: Intel SSIC ports unused (Cherryview). Not applicable here.
    SSIC_PORT_UNUSED = 22, "XHCI_SSIC_PORT_UNUSED";
    /// Bit 23: AC64 is set but 64-bit DMA does not work. Here:
    /// `Controller::ac64` reports false; the caller must hand out 32-bit
    /// bus addresses.
    NO_64BIT_SUPPORT = 23, "XHCI_NO_64BIT_SUPPORT";
    /// Bit 24: Cold Attach Status missing on some Intel ports; resume path.
    /// Not applicable here.
    MISSING_CAS = 24, "XHCI_MISSING_CAS";
    /// Bit 25: PORTSC.PED write does not disable the port. Here:
    /// `Port::disable` is a no-op.
    BROKEN_PORT_PED = 25, "XHCI_BROKEN_PORT_PED";
    /// Bit 26: clamp periodic endpoint intervals at 7 (TI TUSB73x0). Here:
    /// `EndpointContext::from_descriptor` via [`Quirks::interval_limits`].
    LIMIT_ENDPOINT_INTERVAL_7 = 26, "XHCI_LIMIT_ENDPOINT_INTERVAL_7";
    /// Bit 27: disable U2 wake on AMD Promontory. Suspend path; not
    /// applicable here.
    U2_DISABLE_WAKE = 27, "XHCI_U2_DISABLE_WAKE";
    /// Bit 28: ASMedia 1042A flow control fix via PCI config space. The
    /// caller's PCI glue; not applicable here.
    ASMEDIA_MODIFY_FLOWCONTROL = 28, "XHCI_ASMEDIA_MODIFY_FLOWCONTROL";
    /// Bit 29: hardware LPM disabled. Not applicable here.
    HW_LPM_DISABLE = 29, "XHCI_HW_LPM_DISABLE";
    /// Bit 30: suspend delay. Not applicable here.
    SUSPEND_DELAY = 30, "XHCI_SUSPEND_DELAY";
    /// Bit 31: Intel USB role switch. Not applicable here.
    INTEL_USB_ROLE_SW = 31, "XHCI_INTEL_USB_ROLE_SW";
    /// Bit 32: Renesas keeps the upper half of 64-bit registers across a
    /// reset. Here: `Controller::zero_64b_regs` implements the workaround;
    /// the caller invokes it only when the device is behind an IOMMU
    /// (Linux checks the IOMMU domain, which this crate cannot see).
    ZERO_64B_REGS = 32, "XHCI_ZERO_64B_REGS";
    /// Bit 33: allow runtime PM by default. Not applicable here.
    DEFAULT_PM_RUNTIME_ALLOW = 33, "XHCI_DEFAULT_PM_RUNTIME_ALLOW";
    /// Bit 34: Cavium/Broadcom PHY PLL reset on disconnect. Not applicable
    /// here (vendor-specific registers).
    RESET_PLL_ON_DISCONNECT = 34, "XHCI_RESET_PLL_ON_DISCONNECT";
    /// Bit 35: Synopsys broken suspend. Not applicable here.
    SNPS_BROKEN_SUSPEND = 35, "XHCI_SNPS_BROKEN_SUSPEND";
    /// Bit 37: skip PHY init (platform). Not applicable here.
    SKIP_PHY_INIT = 37, "XHCI_SKIP_PHY_INIT";
    /// Bit 38: AMD "sparse" control register poke on suspend. Not
    /// applicable here.
    DISABLE_SPARSE = 38, "XHCI_DISABLE_SPARSE";
    /// Bit 39: scatter-gather TRB cache size limit (bounce buffers in the
    /// URB mapping path). Payload mapping is the caller's; not applicable.
    SG_TRB_CACHE_SIZE_QUIRK = 39, "XHCI_SG_TRB_CACHE_SIZE_QUIRK";
    /// Bit 40: never soft-retry (Reset Endpoint with TSP) after a USB
    /// Transaction Error. Here: `TransferRing::complete` reports
    /// `Recovery::HardReset` instead of `SoftRetry`.
    NO_SOFT_RETRY = 40, "XHCI_NO_SOFT_RETRY";
    /// Bit 41: broken D3cold suspend-to-idle. Not applicable here.
    BROKEN_D3COLD_S2I = 41, "XHCI_BROKEN_D3COLD_S2I";
    /// Bit 42: endpoint context DCS unreliable (platform hosts). Not
    /// applicable here (we never read DCS from the output context).
    EP_CTX_BROKEN_DCS = 42, "XHCI_EP_CTX_BROKEN_DCS";
    /// Bit 43: clocks over suspend/resume. Not applicable here.
    SUSPEND_RESUME_CLKS = 43, "XHCI_SUSPEND_RESUME_CLKS";
    /// Bit 44: Intel firmware expects the controller reset to defaults at
    /// shutdown. Here: `Controller::shutdown` resets when set.
    RESET_TO_DEFAULT = 44, "XHCI_RESET_TO_DEFAULT";
    /// Bit 45: the controller prefetches TRBs past the end of a segment.
    /// Here: [`Quirks::trb_overfetch`]; the caller allocates ring buffers
    /// with a segment of slack after the end (Linux doubles the segment
    /// pool element size).
    TRB_OVERFETCH = 45, "XHCI_TRB_OVERFETCH";
    /// Bit 46: Zhaoxin host. Here: protocol capability minor revision
    /// fix-up in `ProtocolCap::read`.
    ZHAOXIN_HOST = 46, "XHCI_ZHAOXIN_HOST";
    /// Bit 47: 64-bit registers must be written high dword first. Here:
    /// `Controller::write64` honours it.
    WRITE_64_HI_LO = 47, "XHCI_WRITE_64_HI_LO";
    /// Bit 48: Cadence stream context Rsvd0 clearing. Streams not
    /// implemented here.
    CDNS_SCTX_QUIRK = 48, "XHCI_CDNS_SCTX_QUIRK";
    /// Bit 49: Etron host. Here: a No Op TRB is inserted before a Setup
    /// Stage TRB that would otherwise sit right before a Link TRB on a
    /// SuperSpeed device's control ring (`xhci_queue_ctrl_tx`), and
    /// Reset Device is replaced by Disable Slot + Enable Slot
    /// (`xhci_discover_or_reset_device`).
    ETRON_HOST = 49, "XHCI_ETRON_HOST";
    /// Bit 50: clamp periodic endpoint intervals at 9 (AMD, ATI Navi).
    /// Here: via [`Quirks::interval_limits`].
    LIMIT_ENDPOINT_INTERVAL_9 = 50, "XHCI_LIMIT_ENDPOINT_INTERVAL_9";
    }
}

impl Quirks {
    /// The endpoint interval clamps for `EndpointContext::from_descriptor`.
    #[inline]
    #[must_use]
    pub const fn interval_limits(self) -> IntervalLimits {
        IntervalLimits {
            limit_9: self.contains(Self::LIMIT_ENDPOINT_INTERVAL_9),
            limit_7: self.contains(Self::LIMIT_ENDPOINT_INTERVAL_7),
        }
    }
    /// Active endpoint context limit the caller must enforce, if any
    /// (`xhci->limit_active_eps = 64` for Panther Point).
    #[inline]
    #[must_use]
    pub const fn endpoint_limit(self) -> Option<u32> {
        if self.contains(Self::EP_LIMIT_QUIRK) {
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
        self.contains(Self::TRB_OVERFETCH)
    }
    /// Should Link TRBs always carry the chain bit?
    #[inline]
    #[must_use]
    pub const fn chain_links(self) -> bool {
        self.contains(Self::LINK_TRB_QUIRK)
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

/// The quirk set Linux `xhci_pci_quirks()` computes for the PCI controller
/// `id` at `revision` (PCI config space) and `hci_version` (HCIVERSION),
/// plus the version-derived flags from `xhci_gen_setup()`
/// (`SPURIOUS_SUCCESS` above 0.96, `DEFAULT_PM_RUNTIME_ALLOW` at 1.2+).
///
/// `AMD_PLL_FIX` depends on a chipset probe (`usb_amd_quirk_pll_check`)
/// and `COMP_MODE_QUIRK` on DMI data; neither is derivable from IDs, so
/// the caller ors them in if it knows.
#[must_use]
pub const fn pci_quirks(id: PciId, revision: u8, hci_version: u16) -> Quirks {
    use device as d;
    use vendor as v;
    let (vendor_id, device_id) = (id.vendor, id.device);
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
pub const fn dma_mask_bits(id: PciId, ac64: bool, quirks: Quirks) -> u8 {
    if id.vendor == vendor::VIA && id.device == device::VIA_VL805 {
        return 36;
    }
    if ac64 && !quirks.contains(Quirks::NO_64BIT_SUPPORT) {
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
        let q = pci_quirks(
            PciId::new(vendor::INTEL, device::INTEL_PANTHERPOINT),
            0,
            0x100,
        );
        assert!(q.contains(Quirks::INTEL_HOST | Quirks::LPM_SUPPORT | Quirks::AVOID_BEI));
        assert!(
            q.contains(Quirks::EP_LIMIT_QUIRK | Quirks::SW_BW_CHECKING | Quirks::SPURIOUS_REBOOT)
        );
        assert!(q.contains(Quirks::SPURIOUS_SUCCESS));
        assert_eq!(q.endpoint_limit(), Some(64));

        let q = pci_quirks(PciId::new(vendor::NEC, 0x0194), 3, 0x96);
        assert!(q.contains(Quirks::NEC_HOST));
        assert!(!q.contains(Quirks::SPURIOUS_SUCCESS));

        let q = pci_quirks(PciId::new(vendor::AMD, 0x7814), 0x11, 0x96);
        assert!(q.contains(Quirks::AMD_0X96_HOST));

        let q = pci_quirks(PciId::new(vendor::ETRON, device::ETRON_EJ168), 0, 0x100);
        assert!(q.contains(
            Quirks::ETRON_HOST
                | Quirks::NO_SOFT_RETRY
                | Quirks::BROKEN_STREAMS
                | Quirks::RESET_ON_RESUME
        ));

        let q = pci_quirks(PciId::new(vendor::VIA, device::VIA_VL805), 0, 0x100);
        assert!(q.contains(Quirks::TRB_OVERFETCH | Quirks::RESET_ON_RESUME | Quirks::LPM_SUPPORT));
        assert_eq!(
            dma_mask_bits(PciId::new(vendor::VIA, device::VIA_VL805), true, q),
            36
        );

        let q = pci_quirks(PciId::new(vendor::ASMEDIA, device::ASMEDIA_1042A), 0, 0x100);
        assert!(q.contains(Quirks::NO_64BIT_SUPPORT | Quirks::ASMEDIA_MODIFY_FLOWCONTROL));
        assert_eq!(
            dma_mask_bits(PciId::new(vendor::ASMEDIA, device::ASMEDIA_1042A), true, q),
            32
        );

        let q = pci_quirks(PciId::new(vendor::TI, device::TI_TUSB73X0), 0, 0x100);
        assert!(q.interval_limits().limit_7);
        let q = pci_quirks(PciId::new(vendor::AMD, device::AMD_RAVEN2), 0, 0x110);
        assert!(q.interval_limits().limit_9);
        assert!(q.contains(Quirks::DISABLE_SPARSE | Quirks::RESET_ON_RESUME));

        let q = pci_quirks(
            PciId::new(vendor::FRESCO_LOGIC, device::FRESCO_LOGIC_PDK),
            0x4,
            0x96,
        );
        assert!(q.contains(Quirks::SLOW_SUSPEND | Quirks::BROKEN_STREAMS | Quirks::BROKEN_MSI));
        assert!(!q.contains(Quirks::RESET_EP_QUIRK));

        let q = pci_quirks(PciId::new(vendor::RENESAS, 0x0015), 0, 0x100);
        assert!(q.contains(Quirks::ZERO_64B_REGS | Quirks::RESET_ON_RESUME));

        let q = pci_quirks(PciId::new(0x1234, 0x5678), 0, 0x120);
        assert_eq!(
            q,
            Quirks::SPURIOUS_SUCCESS | Quirks::DEFAULT_PM_RUNTIME_ALLOW
        );
        assert_eq!(dma_mask_bits(PciId::new(0x1234, 0x5678), true, q), 64);
        assert_eq!(dma_mask_bits(PciId::new(0x1234, 0x5678), false, q), 32);
    }

    #[test]
    fn bits_match_linux_numbers() {
        assert_eq!(Quirks::LINK_TRB_QUIRK.0, 1 << 0);
        assert_eq!(Quirks::TRUST_TX_LENGTH.0, 1 << 10);
        assert_eq!(Quirks::ZERO_64B_REGS.0, 1 << 32);
        assert_eq!(Quirks::LIMIT_ENDPOINT_INTERVAL_9.0, 1 << 50);
    }
}
