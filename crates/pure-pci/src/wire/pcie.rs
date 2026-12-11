//! PCI Express capability decode: port types and which registers a
//! capability of a given version and type implements
//! (`pcie_capability_reg_implemented()`), link speed and width arithmetic
//! (`pcie_link_speed[]`, `PCIE_SPEED2MBS_ENC`, `pcie_get_supported_speeds()`),
//! and the Max_Payload_Size / Max_Read_Request_Size encodings and policy
//! (`pcie_get/set_mps()`, `pcie_get/set_readrq()`, `pci_configure_mps()`,
//! `pcie_bus_configure_settings()`).

use crate::regs::{
    ExpFlags, LnkCap, LnkSta, PCI_EXP_DEVCAP, PCI_EXP_DEVCAP2, PCI_EXP_DEVCTL, PCI_EXP_DEVCTL2,
    PCI_EXP_DEVSTA, PCI_EXP_FLAGS, PCI_EXP_LNKCAP, PCI_EXP_LNKCAP_SLS, PCI_EXP_LNKCAP_SLS_2_5GB,
    PCI_EXP_LNKCAP_SLS_5_0GB, PCI_EXP_LNKCAP2, PCI_EXP_LNKCAP2_SLS, PCI_EXP_LNKCAP2_SLS_2_5GB,
    PCI_EXP_LNKCAP2_SLS_5_0GB, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL2, PCI_EXP_LNKSTA, PCI_EXP_LNKSTA2,
    PCI_EXP_RTCAP, PCI_EXP_RTCTL, PCI_EXP_RTSTA, PCI_EXP_SLTCAP, PCI_EXP_SLTCTL, PCI_EXP_SLTSTA,
    PCI_EXP_SLTSTA_PDS, PCI_EXP_TYPE_DOWNSTREAM, PCI_EXP_TYPE_ENDPOINT, PCI_EXP_TYPE_LEG_END,
    PCI_EXP_TYPE_PCI_BRIDGE, PCI_EXP_TYPE_PCIE_BRIDGE, PCI_EXP_TYPE_RC_EC, PCI_EXP_TYPE_RC_END,
    PCI_EXP_TYPE_ROOT_PORT, PCI_EXP_TYPE_UPSTREAM,
};

/// `PCI_EXP_FLAGS_TYPE` (`pci_pcie_type()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PortType {
    /// `PCI_EXP_TYPE_ENDPOINT`.
    Endpoint,
    /// `PCI_EXP_TYPE_LEG_END`.
    LegacyEndpoint,
    /// `PCI_EXP_TYPE_ROOT_PORT`.
    RootPort,
    /// `PCI_EXP_TYPE_UPSTREAM`: switch upstream port.
    Upstream,
    /// `PCI_EXP_TYPE_DOWNSTREAM`: switch downstream port.
    Downstream,
    /// `PCI_EXP_TYPE_PCI_BRIDGE`: PCIe to PCI/PCI-X bridge.
    PciBridge,
    /// `PCI_EXP_TYPE_PCIE_BRIDGE`: PCI/PCI-X to PCIe bridge.
    PcieBridge,
    /// `PCI_EXP_TYPE_RC_END`: root complex integrated endpoint.
    RcEndpoint,
    /// `PCI_EXP_TYPE_RC_EC`: root complex event collector.
    RcEventCollector,
    /// A reserved encoding.
    Reserved(u8),
}

impl PortType {
    /// From the 4-bit type field.
    #[must_use]
    pub const fn from_code(code: u8) -> Self {
        match code {
            PCI_EXP_TYPE_ENDPOINT => PortType::Endpoint,
            PCI_EXP_TYPE_LEG_END => PortType::LegacyEndpoint,
            PCI_EXP_TYPE_ROOT_PORT => PortType::RootPort,
            PCI_EXP_TYPE_UPSTREAM => PortType::Upstream,
            PCI_EXP_TYPE_DOWNSTREAM => PortType::Downstream,
            PCI_EXP_TYPE_PCI_BRIDGE => PortType::PciBridge,
            PCI_EXP_TYPE_PCIE_BRIDGE => PortType::PcieBridge,
            PCI_EXP_TYPE_RC_END => PortType::RcEndpoint,
            PCI_EXP_TYPE_RC_EC => PortType::RcEventCollector,
            c => PortType::Reserved(c & 0xf),
        }
    }
    /// From the `PCI_EXP_FLAGS` word.
    #[must_use]
    pub const fn from_flags(flags: u16) -> Self {
        Self::from_code(((flags & 0x00f0) >> 4) as u8)
    }
    /// The 4-bit code.
    #[must_use]
    pub const fn code(self) -> u8 {
        match self {
            PortType::Endpoint => PCI_EXP_TYPE_ENDPOINT,
            PortType::LegacyEndpoint => PCI_EXP_TYPE_LEG_END,
            PortType::RootPort => PCI_EXP_TYPE_ROOT_PORT,
            PortType::Upstream => PCI_EXP_TYPE_UPSTREAM,
            PortType::Downstream => PCI_EXP_TYPE_DOWNSTREAM,
            PortType::PciBridge => PCI_EXP_TYPE_PCI_BRIDGE,
            PortType::PcieBridge => PCI_EXP_TYPE_PCIE_BRIDGE,
            PortType::RcEndpoint => PCI_EXP_TYPE_RC_END,
            PortType::RcEventCollector => PCI_EXP_TYPE_RC_EC,
            PortType::Reserved(c) => c,
        }
    }
    /// `pcie_downstream_port()`: a root port or a switch downstream port
    /// (or a PCIe-to-PCI bridge), the upstream end of a link.
    #[must_use]
    pub const fn is_downstream_port(self) -> bool {
        matches!(
            self,
            PortType::RootPort | PortType::Downstream | PortType::PciBridge
        )
    }
    /// `pcie_cap_has_lnkctl()`: types that have a link.
    #[must_use]
    pub const fn has_lnkctl(self) -> bool {
        matches!(
            self,
            PortType::Endpoint
                | PortType::LegacyEndpoint
                | PortType::RootPort
                | PortType::Upstream
                | PortType::Downstream
                | PortType::PciBridge
                | PortType::PcieBridge
        )
    }
    /// `pcie_cap_has_rtctl()`: root ports and event collectors.
    #[must_use]
    pub const fn has_rtctl(self) -> bool {
        matches!(self, PortType::RootPort | PortType::RcEventCollector)
    }
    /// Is this an endpoint of either kind (`pcie_aspm_check_latency()`,
    /// `pcie_report_downtraining()` test these two)?
    #[must_use]
    pub const fn is_endpoint(self) -> bool {
        matches!(self, PortType::Endpoint | PortType::LegacyEndpoint)
    }
}

/// `set_pcie_port_type()`'s correction of impossible topologies: a port
/// claiming to be downstream under a downstream port is really upstream,
/// and one claiming to be upstream under an upstream port is really
/// downstream.
#[must_use]
pub const fn corrected_type(own: PortType, parent: Option<PortType>) -> PortType {
    match (own, parent) {
        (PortType::Downstream, Some(p)) if p.is_downstream_port() => PortType::Upstream,
        (PortType::Upstream, Some(PortType::Upstream)) => PortType::Downstream,
        _ => own,
    }
}

/// `pcie_capability_reg_implemented()`: does a capability of `version`
/// (`PCI_EXP_FLAGS_VERS`) on a port of `ty` with `slot` (`PCI_EXP_FLAGS_SLOT`)
/// implement the register at `pos`? Reads of unimplemented registers
/// return zero (with the one exception in [`unimplemented_read`]).
#[must_use]
pub const fn reg_implemented(pos: u16, version: u8, ty: PortType, slot: bool) -> bool {
    match pos {
        PCI_EXP_FLAGS | PCI_EXP_DEVCAP | PCI_EXP_DEVCTL | PCI_EXP_DEVSTA => true,
        PCI_EXP_LNKCAP | PCI_EXP_LNKCTL | PCI_EXP_LNKSTA => ty.has_lnkctl(),
        PCI_EXP_SLTCAP | PCI_EXP_SLTCTL | PCI_EXP_SLTSTA => ty.is_downstream_port() && slot,
        PCI_EXP_RTCTL | PCI_EXP_RTCAP | PCI_EXP_RTSTA => ty.has_rtctl(),
        PCI_EXP_DEVCAP2 | PCI_EXP_DEVCTL2 => version > 1,
        PCI_EXP_LNKCAP2 | PCI_EXP_LNKCTL2 | PCI_EXP_LNKSTA2 => ty.has_lnkctl() && version > 1,
        _ => false,
    }
}

/// What `pcie_capability_read_word()` returns for an unimplemented
/// register: zero, except that a downstream port without slot registers
/// reads `PCI_EXP_SLTSTA_PDS` (PCIe 3.0 §7.8: Presence Detect State is
/// hardwired to 1 there).
#[must_use]
pub const fn unimplemented_read(pos: u16, ty: PortType) -> u32 {
    if pos == PCI_EXP_SLTSTA && ty.is_downstream_port() {
        PCI_EXP_SLTSTA_PDS as u32
    } else {
        0
    }
}

/// A link speed (`enum pci_bus_speed`'s `PCIE_SPEED_*` members; the
/// discriminant is the `PCI_EXP_LNKSTA_CLS` / `PCI_EXP_LNKCAP_SLS`
/// encoding).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(u8)]
pub enum LinkSpeed {
    /// 2.5 GT/s (Gen 1).
    Gt2_5 = 1,
    /// 5.0 GT/s (Gen 2).
    Gt5 = 2,
    /// 8.0 GT/s (Gen 3).
    Gt8 = 3,
    /// 16.0 GT/s (Gen 4).
    Gt16 = 4,
    /// 32.0 GT/s (Gen 5).
    Gt32 = 5,
    /// 64.0 GT/s (Gen 6).
    Gt64 = 6,
}

impl LinkSpeed {
    /// `pcie_link_speed[]`: from the 4-bit `CLS`/`SLS` encoding.
    #[must_use]
    pub const fn from_code(code: u8) -> Option<Self> {
        match code & 0xf {
            1 => Some(LinkSpeed::Gt2_5),
            2 => Some(LinkSpeed::Gt5),
            3 => Some(LinkSpeed::Gt8),
            4 => Some(LinkSpeed::Gt16),
            5 => Some(LinkSpeed::Gt32),
            6 => Some(LinkSpeed::Gt64),
            _ => None,
        }
    }
    /// The encoding.
    #[must_use]
    pub const fn code(self) -> u8 {
        self as u8
    }
    /// Raw signalling rate in tenths of a GT/s (25 for 2.5 GT/s).
    #[must_use]
    pub const fn gts_x10(self) -> u32 {
        match self {
            LinkSpeed::Gt2_5 => 25,
            LinkSpeed::Gt5 => 50,
            LinkSpeed::Gt8 => 80,
            LinkSpeed::Gt16 => 160,
            LinkSpeed::Gt32 => 320,
            LinkSpeed::Gt64 => 640,
        }
    }
    /// `PCIE_SPEED2MBS_ENC`: per-lane bandwidth in Mb/s after encoding
    /// overhead (8b/10b for Gen 1-2, 128b/130b for Gen 3-5, PAM4 Gen 6).
    #[must_use]
    pub const fn mbps_encoded(self) -> u32 {
        match self {
            LinkSpeed::Gt2_5 => 2500 * 8 / 10,
            LinkSpeed::Gt5 => 5000 * 8 / 10,
            LinkSpeed::Gt8 => 8000 * 128 / 130,
            LinkSpeed::Gt16 => 16000 * 128 / 130,
            LinkSpeed::Gt32 => 32000 * 128 / 130,
            LinkSpeed::Gt64 => 64000,
        }
    }
    /// `PCIE_LNKCAP2_SLS2SPEED`: the fastest speed in a supported-speeds
    /// vector (`PCI_EXP_LNKCAP2_SLS` bit positions).
    #[must_use]
    pub const fn fastest_in(sls_vector: u32) -> Option<Self> {
        let mut code = 6u8;
        while code >= 1 {
            if sls_vector & (1 << code) != 0 {
                return Self::from_code(code);
            }
            code -= 1;
        }
        None
    }
    /// The `PCI_EXP_LNKCAP2_SLS` bit for this speed.
    #[must_use]
    pub const fn sls_bit(self) -> u32 {
        1 << (self as u8)
    }
}

impl core::fmt::Display for LinkSpeed {
    /// `pci_speed_string()`'s form: `8.0 GT/s PCIe`.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let x10 = self.gts_x10();
        write!(f, "{}.{} GT/s PCIe", x10 / 10, x10 % 10)
    }
}

/// `pcie_get_supported_speeds()`: the supported-speeds vector from
/// `PCI_EXP_LNKCAP2` (bits 1..=6) limited to the max link speed in
/// `PCI_EXP_LNKCAP`, synthesised from `SLS` alone for a pre-3.0 device.
/// Bit 0 is kept reserved so `PCI_EXP_LNKCAP2_SLS_*` apply directly.
#[must_use]
pub const fn supported_speeds(lnkcap: u32, lnkcap2: u32) -> u8 {
    let sls = lnkcap & PCI_EXP_LNKCAP_SLS;
    let mut speeds = (lnkcap2 & PCI_EXP_LNKCAP2_SLS) as u8;
    // GENMASK(sls, 0): ignore speeds above Max Link Speed.
    let keep: u32 = if sls >= 31 {
        u32::MAX
    } else {
        (1u32 << (sls + 1)) - 1
    };
    speeds &= keep as u8;
    if speeds != 0 {
        return speeds;
    }
    if sls == PCI_EXP_LNKCAP_SLS_5_0GB {
        (PCI_EXP_LNKCAP2_SLS_5_0GB | PCI_EXP_LNKCAP2_SLS_2_5GB) as u8
    } else if sls == PCI_EXP_LNKCAP_SLS_2_5GB {
        PCI_EXP_LNKCAP2_SLS_2_5GB as u8
    } else {
        0
    }
}

/// `pcie_bandwidth_capable()`/`pcie_bandwidth_available()`'s arithmetic:
/// link bandwidth in Mb/s for `speed` over `width` lanes.
#[inline]
#[must_use]
pub const fn bandwidth_mbps(speed: LinkSpeed, width: u8) -> u32 {
    speed.mbps_encoded() * width as u32
}

/// The current link state read from `PCI_EXP_LNKSTA`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkStatus {
    /// `PCI_EXP_LNKSTA_CLS` decoded; `None` for a reserved encoding.
    pub speed: Option<LinkSpeed>,
    /// `PCI_EXP_LNKSTA_NLW`: negotiated width in lanes.
    pub width: u8,
    /// `PCI_EXP_LNKSTA_LT`.
    pub training: bool,
    /// `PCI_EXP_LNKSTA_DLLLA`.
    pub active: bool,
    /// `PCI_EXP_LNKSTA_SLC`.
    pub slot_clock: bool,
}

impl LinkStatus {
    /// Decode `PCI_EXP_LNKSTA`.
    #[must_use]
    pub fn decode(lnksta: u16) -> Self {
        let s = LnkSta(lnksta);
        Self {
            speed: LinkSpeed::from_code(s.get(LnkSta::CLS) as u8),
            width: s.get(LnkSta::NLW) as u8,
            training: s.is_set(LnkSta::LT),
            active: s.is_set(LnkSta::DLLLA),
            slot_clock: s.is_set(LnkSta::SLC),
        }
    }
    /// `pciehp_check_link_status()`'s "cannot train link" test: training
    /// still in progress or no lanes negotiated.
    #[must_use]
    pub const fn is_trained(&self) -> bool {
        !self.training && self.width != 0
    }
    /// Bandwidth in Mb/s (0 if the speed is unknown).
    #[must_use]
    pub fn bandwidth_mbps(&self) -> u32 {
        self.speed.map_or(0, |s| bandwidth_mbps(s, self.width))
    }
}

/// What `PCI_EXP_LNKCAP` says a port can do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkCapabilities {
    /// `PCI_EXP_LNKCAP_SLS` decoded.
    pub max_speed: Option<LinkSpeed>,
    /// `PCI_EXP_LNKCAP_MLW`.
    pub max_width: u8,
    /// `PCI_EXP_LNKCAP_ASPM_L0S`.
    pub aspm_l0s: bool,
    /// `PCI_EXP_LNKCAP_ASPM_L1`.
    pub aspm_l1: bool,
    /// `PCI_EXP_LNKCAP_CLKPM`.
    pub clkpm: bool,
    /// `PCI_EXP_LNKCAP_DLLLARC`: link active reporting.
    pub link_active_reporting: bool,
    /// `PCI_EXP_LNKCAP_PN`.
    pub port_number: u8,
}

impl LinkCapabilities {
    /// Decode `PCI_EXP_LNKCAP`.
    #[must_use]
    pub fn decode(lnkcap: u32) -> Self {
        let c = LnkCap(lnkcap);
        Self {
            max_speed: LinkSpeed::from_code(c.get(LnkCap::SLS) as u8),
            max_width: c.get(LnkCap::MLW) as u8,
            aspm_l0s: c.is_set(LnkCap::ASPM_L0S),
            aspm_l1: c.is_set(LnkCap::ASPM_L1),
            clkpm: c.is_set(LnkCap::CLKPM),
            link_active_reporting: c.is_set(LnkCap::DLLLARC),
            port_number: c.get(LnkCap::PN) as u8,
        }
    }
}

/// The capability header decoded (`PCI_EXP_FLAGS`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExpInfo {
    /// `PCI_EXP_FLAGS_VERS` (1 or 2).
    pub version: u8,
    /// `PCI_EXP_FLAGS_TYPE`.
    pub port_type: PortType,
    /// `PCI_EXP_FLAGS_SLOT`.
    pub slot_implemented: bool,
    /// `PCI_EXP_FLAGS_IRQ`.
    pub irq_message_number: u8,
    /// `PCI_EXP_FLAGS_FLIT`.
    pub flit_mode_supported: bool,
}

impl ExpInfo {
    /// Decode `PCI_EXP_FLAGS`.
    #[must_use]
    pub fn decode(flags: u16) -> Self {
        let f = ExpFlags(flags);
        Self {
            version: f.get(ExpFlags::VERS) as u8,
            port_type: PortType::from_flags(flags),
            slot_implemented: f.is_set(ExpFlags::SLOT),
            irq_message_number: f.get(ExpFlags::IRQ) as u8,
            flit_mode_supported: f.is_set(ExpFlags::FLIT),
        }
    }
    /// [`reg_implemented`] for this capability.
    #[must_use]
    pub const fn implements(&self, pos: u16) -> bool {
        reg_implemented(pos, self.version, self.port_type, self.slot_implemented)
    }
}

/// `128 << code`: the bytes a 3-bit payload/read-request code denotes.
#[inline]
#[must_use]
pub const fn mps_bytes(code: u8) -> u32 {
    128 << (code & 7)
}

/// `pcie_set_mps()`/`pcie_set_readrq()`'s validation: `bytes` must be a
/// power of two in `128..=4096`; the code is `ffs(bytes) - 8`.
#[inline]
#[must_use]
pub const fn mps_code(bytes: u32) -> Option<u8> {
    if bytes < 128 || bytes > 4096 || !bytes.is_power_of_two() {
        return None;
    }
    Some((bytes.trailing_zeros() - 7) as u8)
}

/// `pcie_bus_config`: the kernel's `pci=pcie_bus_*` policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BusConfig {
    /// `PCIE_BUS_TUNE_OFF`: never touch MPS.
    TuneOff,
    /// `PCIE_BUS_DEFAULT`: ensure MPS matches upstream bridge (the default).
    #[default]
    Default,
    /// `PCIE_BUS_SAFE`: use the largest MPS the whole fabric supports.
    Safe,
    /// `PCIE_BUS_PERFORMANCE`: use MPS and MRRS for best performance.
    Performance,
    /// `PCIE_BUS_PEER2PEER`: set MPS = 128 for all devices.
    Peer2Peer,
}

/// `pci_configure_mps()`'s decision under `PCIE_BUS_DEFAULT` for a
/// device with `dev_mps` (bytes) and supported max `dev_mpss` (code)
/// below a bridge with `bridge_mps` (bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MpsDecision {
    /// A new MPS for the bridge (only a root port is ever lowered).
    pub bridge_mps: Option<u32>,
    /// The MPS to program into the device (equal to the bridge's).
    pub device_mps: Option<u32>,
}

/// `pci_configure_mps()` for a device that is not an RCiEP:
/// nothing when the device already matches the bridge; otherwise, if the
/// device cannot reach the bridge's value and the bridge is a root port,
/// lower the root port to the device's maximum first; then set the device
/// to the bridge's value.
#[must_use]
pub const fn configure_mps_default(
    dev_mps: u32,
    dev_mpss: u8,
    bridge_mps: u32,
    bridge_is_root_port: bool,
) -> MpsDecision {
    if dev_mps == bridge_mps {
        return MpsDecision {
            bridge_mps: None,
            device_mps: None,
        };
    }
    let mpss = mps_bytes(dev_mpss);
    let mut p_mps = bridge_mps;
    let mut bridge_new = None;
    if mpss < p_mps && bridge_is_root_port {
        p_mps = mpss;
        bridge_new = Some(mpss);
    }
    MpsDecision {
        bridge_mps: bridge_new,
        device_mps: Some(p_mps),
    }
}

/// `pcie_find_smpss()`: fold one device into the smallest MPS code of a
/// fabric under `PCIE_BUS_SAFE`. A hotplug bridge that is not a root port
/// forces 128 bytes (code 0).
#[inline]
#[must_use]
pub const fn fold_smpss(smpss: u8, dev_mpss: u8, hotplug_bridge_not_root: bool) -> u8 {
    let s = if hotplug_bridge_not_root { 0 } else { smpss };
    if s > dev_mpss { dev_mpss } else { s }
}

/// `pcie_set_readrq()`'s clamp under `PCIE_BUS_PERFORMANCE`: the read
/// request size may not exceed the payload size.
#[inline]
#[must_use]
pub const fn clamp_readrq(rq: u32, mps: u32, performance: bool) -> u32 {
    if performance && mps < rq { mps } else { rq }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn port_types() {
        assert_eq!(PortType::from_flags(0x0042), PortType::RootPort);
        assert_eq!(PortType::from_flags(0x0002), PortType::Endpoint);
        assert_eq!(PortType::from_code(0xb), PortType::Reserved(0xb));
        assert!(PortType::RootPort.is_downstream_port());
        assert!(PortType::Downstream.is_downstream_port());
        assert!(!PortType::Upstream.is_downstream_port());
        assert!(!PortType::RcEndpoint.has_lnkctl());
        assert!(PortType::RcEventCollector.has_rtctl());
        assert_eq!(
            corrected_type(PortType::Downstream, Some(PortType::RootPort)),
            PortType::Upstream
        );
        assert_eq!(
            corrected_type(PortType::Upstream, Some(PortType::Upstream)),
            PortType::Downstream
        );
        assert_eq!(
            corrected_type(PortType::Upstream, Some(PortType::RootPort)),
            PortType::Upstream
        );
        assert_eq!(corrected_type(PortType::Endpoint, None), PortType::Endpoint);
        for c in 0..16u8 {
            let t = PortType::from_code(c);
            assert_eq!(t.code(), c);
        }
    }

    #[test]
    fn implemented_registers() {
        // v1 endpoint: no DEVCAP2, no slot, no root.
        assert!(reg_implemented(
            PCI_EXP_DEVCTL,
            1,
            PortType::Endpoint,
            false
        ));
        assert!(reg_implemented(
            PCI_EXP_LNKSTA,
            1,
            PortType::Endpoint,
            false
        ));
        assert!(!reg_implemented(
            PCI_EXP_DEVCAP2,
            1,
            PortType::Endpoint,
            false
        ));
        assert!(!reg_implemented(
            PCI_EXP_SLTSTA,
            2,
            PortType::Endpoint,
            false
        ));
        assert!(!reg_implemented(
            PCI_EXP_RTCTL,
            2,
            PortType::Endpoint,
            false
        ));
        // Root port with a slot.
        assert!(reg_implemented(PCI_EXP_SLTCTL, 2, PortType::RootPort, true));
        assert!(!reg_implemented(
            PCI_EXP_SLTCTL,
            2,
            PortType::RootPort,
            false
        ));
        assert!(reg_implemented(PCI_EXP_RTSTA, 1, PortType::RootPort, false));
        assert!(reg_implemented(
            PCI_EXP_LNKCAP2,
            2,
            PortType::RootPort,
            false
        ));
        assert!(!reg_implemented(
            PCI_EXP_LNKCAP2,
            2,
            PortType::RcEndpoint,
            false
        ));
        assert!(!reg_implemented(0x40, 2, PortType::RootPort, true));
        assert_eq!(
            unimplemented_read(PCI_EXP_SLTSTA, PortType::Downstream),
            u32::from(PCI_EXP_SLTSTA_PDS)
        );
        assert_eq!(unimplemented_read(PCI_EXP_SLTSTA, PortType::Endpoint), 0);
        assert_eq!(unimplemented_read(PCI_EXP_SLTCTL, PortType::Downstream), 0);
        let info = ExpInfo::decode(0x0142);
        assert_eq!(info.version, 2);
        assert!(info.slot_implemented);
        assert!(info.implements(PCI_EXP_SLTCAP));
    }

    #[test]
    fn speeds_and_bandwidth() {
        assert_eq!(LinkSpeed::from_code(3), Some(LinkSpeed::Gt8));
        assert_eq!(LinkSpeed::from_code(0), None);
        assert_eq!(LinkSpeed::from_code(7), None);
        assert_eq!(LinkSpeed::Gt2_5.mbps_encoded(), 2000);
        assert_eq!(LinkSpeed::Gt5.mbps_encoded(), 4000);
        assert_eq!(LinkSpeed::Gt8.mbps_encoded(), 7876);
        assert_eq!(LinkSpeed::Gt16.mbps_encoded(), 15753);
        assert_eq!(LinkSpeed::Gt32.mbps_encoded(), 31507);
        assert_eq!(LinkSpeed::Gt64.mbps_encoded(), 64000);
        assert_eq!(bandwidth_mbps(LinkSpeed::Gt8, 16), 126_016);
        assert_eq!(std::format!("{}", LinkSpeed::Gt2_5), "2.5 GT/s PCIe");
        assert_eq!(std::format!("{}", LinkSpeed::Gt16), "16.0 GT/s PCIe");
        // Supported speeds: Gen3 capable with LNKCAP2 vector.
        assert_eq!(supported_speeds(0x3, 0x0e), 0x0e);
        // LNKCAP2 claims Gen4 but SLS says Gen3: clipped.
        assert_eq!(supported_speeds(0x3, 0x1e), 0x0e);
        // Pre-3.0: synthesised.
        assert_eq!(supported_speeds(0x2, 0), 0x06);
        assert_eq!(supported_speeds(0x1, 0), 0x02);
        assert_eq!(supported_speeds(0x0, 0), 0);
        assert_eq!(LinkSpeed::fastest_in(0x0e), Some(LinkSpeed::Gt8));
        assert_eq!(LinkSpeed::fastest_in(0), None);
        assert_eq!(LinkSpeed::Gt64.sls_bit(), 0x40);
        let s = LinkStatus::decode(0x2041);
        assert_eq!(s.speed, Some(LinkSpeed::Gt2_5));
        assert_eq!(s.width, 4);
        assert!(s.active && s.is_trained());
        assert_eq!(s.bandwidth_mbps(), 8000);
        assert!(!LinkStatus::decode(0x0801).is_trained());
        let c = LinkCapabilities::decode(0x0157_5c43);
        assert_eq!(c.max_speed, Some(LinkSpeed::Gt8));
        assert_eq!(c.max_width, 4);
        assert!(c.aspm_l0s && c.aspm_l1 && c.clkpm && c.link_active_reporting);
        assert_eq!(c.port_number, 1);
    }

    #[test]
    fn mps_policy() {
        assert_eq!(mps_bytes(0), 128);
        assert_eq!(mps_bytes(5), 4096);
        assert_eq!(mps_code(256), Some(1));
        assert_eq!(mps_code(4096), Some(5));
        assert_eq!(mps_code(8192), None);
        assert_eq!(mps_code(192), None);
        assert_eq!(mps_code(64), None);
        // Matching: nothing.
        assert_eq!(
            configure_mps_default(256, 2, 256, true),
            MpsDecision {
                bridge_mps: None,
                device_mps: None
            }
        );
        // Device can do 512 but root port is at 256: device set to 256.
        assert_eq!(
            configure_mps_default(128, 2, 256, true),
            MpsDecision {
                bridge_mps: None,
                device_mps: Some(256)
            }
        );
        // Device only does 128 under a 512 root port: root lowered.
        assert_eq!(
            configure_mps_default(128, 0, 512, true),
            MpsDecision {
                bridge_mps: Some(128),
                device_mps: Some(128)
            }
        );
        // Same under a switch port: cannot lower the bridge.
        assert_eq!(
            configure_mps_default(128, 0, 512, false),
            MpsDecision {
                bridge_mps: None,
                device_mps: Some(512)
            }
        );
        assert_eq!(fold_smpss(3, 1, false), 1);
        assert_eq!(fold_smpss(1, 3, false), 1);
        assert_eq!(fold_smpss(3, 3, true), 0);
        assert_eq!(clamp_readrq(4096, 256, true), 256);
        assert_eq!(clamp_readrq(4096, 256, false), 4096);
    }

    proptest! {
        #[test]
        fn mps_code_roundtrip(code in 0u8..6) {
            prop_assert_eq!(mps_code(mps_bytes(code)), Some(code));
        }

        #[test]
        fn supported_speeds_within_max(lnkcap in any::<u32>(), lnkcap2 in any::<u32>()) {
            let v = supported_speeds(lnkcap, lnkcap2);
            prop_assert_eq!(v & 1, 0);
            let sls = (lnkcap & PCI_EXP_LNKCAP_SLS) as u8;
            if let Some(f) = LinkSpeed::fastest_in(u32::from(v)) {
                prop_assert!(f.code() <= sls, "fastest {} above Max Link Speed {}", f.code(), sls);
            }
        }
    }
}
