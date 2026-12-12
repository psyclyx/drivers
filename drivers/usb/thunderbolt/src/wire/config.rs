//! Router and adapter configuration spaces (Linux `tb_regs.h`), reached
//! through control-channel reads and writes, not MMIO.
//!
//! * [`RouterHeader`]: `struct tb_regs_switch_header`, router space
//!   dwords 0..5 (`ROUTER_CS_0..4`).
//! * [`AdapterHeader`]: `struct tb_regs_port_header`, adapter space dwords
//!   0..8 (`ADP_CS_0..7`).
//! * [`AdapterType`], [`PortState`].
//! * Capability list headers ([`port_cap`], [`switch_next_cap`]).
//! * [`Hop`]: `struct tb_regs_hop`, two dwords per HopID in the path space.
//! * The router, lane, USB4 port, PCIe and USB3 adapter registers as
//!   `bitfield!` types with Linux's names, at the dword offsets Linux
//!   names (`ROUTER_CS_5`, `PORT_CS_18`, ..). Offsets of adapter-capability
//!   registers are relative to the capability Linux adds them to
//!   (`port->cap_usb4 + PORT_CS_18`).

use super::route::Route;

// ---------------------------------------------------------------------------
// Router configuration space
// ---------------------------------------------------------------------------

/// `ROUTER_CS_1`: first dword written to enumerate a router.
pub const ROUTER_CS_1: u16 = 0x01;
/// `ROUTER_CS_3`: route high, `V` (enumerated).
pub const ROUTER_CS_3: u16 = 0x03;
/// `ROUTER_CS_4`: notification timeout, CM USB4 version, router USB4 version.
pub const ROUTER_CS_4: u16 = 0x04;
/// `ROUTER_CS_5`: tunnelling and wake configuration.
pub const ROUTER_CS_5: u16 = 0x05;
/// `ROUTER_CS_6`: router status.
pub const ROUTER_CS_6: u16 = 0x06;
/// `ROUTER_CS_7`: UID (two dwords).
pub const ROUTER_CS_7: u16 = 0x07;
/// `ROUTER_CS_9`: router-operation data (16 dwords).
pub const ROUTER_CS_9: u16 = 0x09;
/// `ROUTER_CS_25`: router-operation metadata.
pub const ROUTER_CS_25: u16 = 0x19;
/// `ROUTER_CS_26`: router-operation opcode and status.
pub const ROUTER_CS_26: u16 = 0x1a;

/// `ROUTER_CS_4_CMUV_V1`.
pub const ROUTER_CS_4_CMUV_V1: u8 = 0x10;
/// `ROUTER_CS_4_CMUV_V2`.
pub const ROUTER_CS_4_CMUV_V2: u8 = 0x20;

hw::bitfield! {
    /// `ROUTER_CS_3`.
    pub struct RouterCs3(u32) {
        /// Route high bits.
        ROUTE_HI: [0..31],
        /// `ROUTER_CS_3_V`: the router is enumerated (the header's `enabled`).
        V: [31],
    }
}

hw::bitfield! {
    /// `ROUTER_CS_5`.
    pub struct RouterCs5(u32) {
        /// `ROUTER_CS_5_SLP`: enter sleep.
        SLP: [0],
        /// `ROUTER_CS_5_WOP`: wake on PCIe.
        WOP: [1],
        /// `ROUTER_CS_5_WOU`: wake on USB3.
        WOU: [2],
        /// `ROUTER_CS_5_WOD`: wake on DisplayPort.
        WOD: [3],
        /// `ROUTER_CS_5_CNS`: the CM does not support Thunderbolt 3.
        CNS: [23],
        /// `ROUTER_CS_5_PTO`: PCIe tunnelling on.
        PTO: [24],
        /// `ROUTER_CS_5_UTO`: USB3 tunnelling on.
        UTO: [25],
        /// `ROUTER_CS_5_HCO`: internal xHCI connect.
        HCO: [26],
        /// `ROUTER_CS_5_CV`: configuration valid.
        CV: [31],
    }
}

hw::bitfield! {
    /// `ROUTER_CS_6`.
    pub struct RouterCs6(u32) {
        /// `ROUTER_CS_6_SLPR`: sleep ready.
        SLPR: [0],
        /// `ROUTER_CS_6_TNS`: Thunderbolt 3 not supported.
        TNS: [1],
        /// `ROUTER_CS_6_WOPS`: woke on PCIe.
        WOPS: [2],
        /// `ROUTER_CS_6_WOUS`: woke on USB3.
        WOUS: [3],
        /// `ROUTER_CS_6_HCI`: has an internal xHCI.
        HCI: [18],
        /// `ROUTER_CS_6_RR`: router ready (after `ROUTER_CS_5` was written).
        RR: [24],
        /// `ROUTER_CS_6_CR`: configuration ready (after `CV`).
        CR: [25],
    }
}

hw::bitfield! {
    /// `ROUTER_CS_26`: router operation.
    pub struct RouterCs26(u32) {
        /// `ROUTER_CS_26_OPCODE_MASK`.
        OPCODE: [0..16],
        /// `ROUTER_CS_26_STATUS_MASK`.
        STATUS: [24..30],
        /// `ROUTER_CS_26_ONS`: operation not supported.
        ONS: [30],
        /// `ROUTER_CS_26_OV`: operation valid (set to start, cleared by the
        /// router when done).
        OV: [31],
    }
}

/// `struct tb_regs_switch_header`: router space dwords 0..5.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RouterHeader {
    /// Vendor id.
    pub vendor_id: u16,
    /// Device id.
    pub device_id: u16,
    /// Offset of the first router capability.
    pub first_cap_offset: u8,
    /// The upstream adapter (6 bits).
    pub upstream_port_number: u8,
    /// The highest adapter number (6 bits).
    pub max_port_number: u8,
    /// Depth in the tree (3 bits).
    pub depth: u8,
    /// Revision.
    pub revision: u8,
    /// Route (`route_lo` and `route_hi:31`).
    pub route: u64,
    /// `enabled` (`ROUTER_CS_3_V`).
    pub enabled: bool,
    /// Notification timeout in ms (`plug_events_delay`).
    pub plug_events_delay: u8,
    /// CM USB4 version (`cmuv`).
    pub cmuv: u8,
    /// `thunderbolt_version`: USB4 major version in bits 7:5.
    pub thunderbolt_version: u8,
}

/// Dwords in [`RouterHeader`].
pub const ROUTER_HEADER_DWORDS: usize = 5;

impl RouterHeader {
    /// From router-space dwords 0..5.
    #[must_use]
    pub const fn decode(w: [u32; ROUTER_HEADER_DWORDS]) -> Self {
        Self {
            vendor_id: w[0] as u16,
            device_id: (w[0] >> 16) as u16,
            first_cap_offset: w[1] as u8,
            upstream_port_number: ((w[1] >> 8) & 0x3f) as u8,
            max_port_number: ((w[1] >> 14) & 0x3f) as u8,
            depth: ((w[1] >> 20) & 7) as u8,
            revision: (w[1] >> 24) as u8,
            route: (w[3] as u64 & 0x7fff_ffff) << 32 | w[2] as u64,
            enabled: w[3] & (1 << 31) != 0,
            plug_events_delay: w[4] as u8,
            cmuv: (w[4] >> 8) as u8,
            thunderbolt_version: (w[4] >> 24) as u8,
        }
    }

    /// The five dwords.
    #[must_use]
    pub const fn encode(self) -> [u32; ROUTER_HEADER_DWORDS] {
        [
            self.vendor_id as u32 | (self.device_id as u32) << 16,
            self.first_cap_offset as u32
                | (self.upstream_port_number as u32 & 0x3f) << 8
                | (self.max_port_number as u32 & 0x3f) << 14
                | (self.depth as u32 & 7) << 20
                | (self.revision as u32) << 24,
            self.route as u32,
            ((self.route >> 32) as u32 & 0x7fff_ffff) | if self.enabled { 1 << 31 } else { 0 },
            self.plug_events_delay as u32
                | (self.cmuv as u32) << 8
                | (self.thunderbolt_version as u32) << 24,
        ]
    }

    /// The USB4 major version (`usb4_switch_version()`): 0 for a
    /// Thunderbolt 1-3 router.
    #[must_use]
    pub const fn usb4_version(&self) -> u8 {
        self.thunderbolt_version >> 5
    }

    /// Is it a USB4 router (`tb_switch_is_usb4()`)?
    #[must_use]
    pub const fn is_usb4(&self) -> bool {
        self.usb4_version() > 0
    }

    /// The header `tb_switch_configure()` writes back (dwords 1..5 as
    /// `ROUTER_CS_1..4`): the upstream adapter, depth and route the CM
    /// found, `enabled`, the 255 ms notification timeout, and for a USB4
    /// router the CM USB4 version matching the router's.
    #[must_use]
    pub const fn configured(self, upstream: u8, route: Route) -> Self {
        let cmuv = if !self.is_usb4() {
            self.cmuv
        } else if self.usb4_version() < 2 {
            ROUTER_CS_4_CMUV_V1
        } else {
            ROUTER_CS_4_CMUV_V2
        };
        Self {
            upstream_port_number: upstream,
            depth: route.depth(),
            route: route.raw(),
            enabled: true,
            plug_events_delay: 0xff,
            cmuv,
            ..self
        }
    }
}

// ---------------------------------------------------------------------------
// Adapter configuration space
// ---------------------------------------------------------------------------

/// `enum tb_port_type`: the adapter type field of `ADP_CS_2`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AdapterType {
    /// `TB_TYPE_INACTIVE`.
    Inactive,
    /// `TB_TYPE_PORT`: a lane adapter (one lane of a USB4 port).
    Lane,
    /// `TB_TYPE_NHI`: the host interface adapter.
    Nhi,
    /// `TB_TYPE_DP_HDMI_IN`.
    DpIn,
    /// `TB_TYPE_DP_HDMI_OUT`.
    DpOut,
    /// `TB_TYPE_PCIE_DOWN`.
    PcieDown,
    /// `TB_TYPE_PCIE_UP`.
    PcieUp,
    /// `TB_TYPE_USB3_DOWN`.
    Usb3Down,
    /// `TB_TYPE_USB3_UP`.
    Usb3Up,
    /// Anything else (the raw 24 bits).
    Other(u32),
}

impl AdapterType {
    /// From the 24-bit field.
    #[must_use]
    pub const fn from_raw(v: u32) -> Self {
        match v & 0xff_ffff {
            0x00_0000 => Self::Inactive,
            0x00_0001 => Self::Lane,
            0x00_0002 => Self::Nhi,
            0x0e_0101 => Self::DpIn,
            0x0e_0102 => Self::DpOut,
            0x10_0101 => Self::PcieDown,
            0x10_0102 => Self::PcieUp,
            0x20_0101 => Self::Usb3Down,
            0x20_0102 => Self::Usb3Up,
            v => Self::Other(v),
        }
    }

    /// The 24-bit field.
    #[must_use]
    pub const fn raw(self) -> u32 {
        match self {
            Self::Inactive => 0x00_0000,
            Self::Lane => 0x00_0001,
            Self::Nhi => 0x00_0002,
            Self::DpIn => 0x0e_0101,
            Self::DpOut => 0x0e_0102,
            Self::PcieDown => 0x10_0101,
            Self::PcieUp => 0x10_0102,
            Self::Usb3Down => 0x20_0101,
            Self::Usb3Up => 0x20_0102,
            Self::Other(v) => v & 0xff_ffff,
        }
    }

    /// A protocol adapter with fixed HopIDs (PCIe, USB3, DP)?
    #[must_use]
    pub const fn is_protocol(self) -> bool {
        matches!(
            self,
            Self::DpIn
                | Self::DpOut
                | Self::PcieDown
                | Self::PcieUp
                | Self::Usb3Down
                | Self::Usb3Up
        )
    }
}

/// `struct tb_regs_port_header`: adapter space dwords 0..8.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AdapterHeader {
    /// Vendor id.
    pub vendor_id: u16,
    /// Device id.
    pub device_id: u16,
    /// Offset of the first adapter capability.
    pub first_cap_offset: u8,
    /// Counter sets (11 bits).
    pub max_counters: u16,
    /// Counters supported.
    pub counters_support: bool,
    /// Revision.
    pub revision: u8,
    /// Adapter type (24 bits, raw).
    pub kind: u32,
    /// Thunderbolt version.
    pub thunderbolt_version: u8,
    /// The adapter number (6 bits).
    pub port_number: u8,
    /// `ADP_CS_4` (`nfc_credits`): NFC buffers, total buffers, lock.
    pub nfc_credits: u32,
    /// Highest input HopID (11 bits).
    pub max_in_hop_id: u16,
    /// Highest output HopID (11 bits).
    pub max_out_hop_id: u16,
}

/// Dwords in [`AdapterHeader`].
pub const ADAPTER_HEADER_DWORDS: usize = 8;

impl AdapterHeader {
    /// From adapter-space dwords 0..8.
    #[must_use]
    pub const fn decode(w: [u32; ADAPTER_HEADER_DWORDS]) -> Self {
        Self {
            vendor_id: w[0] as u16,
            device_id: (w[0] >> 16) as u16,
            first_cap_offset: w[1] as u8,
            max_counters: ((w[1] >> 8) & 0x7ff) as u16,
            counters_support: w[1] & (1 << 19) != 0,
            revision: (w[1] >> 24) as u8,
            kind: w[2] & 0xff_ffff,
            thunderbolt_version: (w[2] >> 24) as u8,
            port_number: ((w[3] >> 20) & 0x3f) as u8,
            nfc_credits: w[4],
            max_in_hop_id: (w[5] & 0x7ff) as u16,
            max_out_hop_id: ((w[5] >> 11) & 0x7ff) as u16,
        }
    }

    /// The eight dwords.
    #[must_use]
    pub const fn encode(self) -> [u32; ADAPTER_HEADER_DWORDS] {
        [
            self.vendor_id as u32 | (self.device_id as u32) << 16,
            self.first_cap_offset as u32
                | (self.max_counters as u32 & 0x7ff) << 8
                | if self.counters_support { 1 << 19 } else { 0 }
                | (self.revision as u32) << 24,
            (self.kind & 0xff_ffff) | (self.thunderbolt_version as u32) << 24,
            (self.port_number as u32 & 0x3f) << 20,
            self.nfc_credits,
            (self.max_in_hop_id as u32 & 0x7ff) | (self.max_out_hop_id as u32 & 0x7ff) << 11,
            0,
            0,
        ]
    }

    /// The adapter type.
    #[must_use]
    pub const fn adapter_type(&self) -> AdapterType {
        AdapterType::from_raw(self.kind)
    }

    /// Total buffers of the adapter (`ADP_CS_4_TOTAL_BUFFERS`).
    #[must_use]
    pub const fn total_credits(&self) -> u16 {
        AdpCs4(self.nfc_credits).get(AdpCs4::TOTAL_BUFFERS) as u16
    }
}

/// `ADP_CS_4`: the `nfc_credits` dword of the adapter header.
pub const ADP_CS_4: u16 = 0x04;
/// `ADP_CS_5`.
pub const ADP_CS_5: u16 = 0x05;

hw::bitfield! {
    /// `ADP_CS_4`.
    pub struct AdpCs4(u32) {
        /// `ADP_CS_4_NFC_BUFFERS_MASK`.
        NFC_BUFFERS: [0..10],
        /// `ADP_CS_4_TOTAL_BUFFERS_MASK`.
        TOTAL_BUFFERS: [20..30],
        /// `ADP_CS_4_LCK`: the downstream adapter is locked.
        LCK: [31],
    }
}

hw::bitfield! {
    /// `ADP_CS_5`.
    pub struct AdpCs5(u32) {
        /// `ADP_CS_5_LCA_MASK`: link controller address.
        LCA: [22..29],
        /// `ADP_CS_5_DHP`: hot plug disabled.
        DHP: [31],
    }
}

/// `enum tb_port_cap`: adapter capability ids.
pub mod port_cap_id {
    /// `TB_PORT_CAP_PHY`: lane adapter registers (`LANE_ADP_CS_0..1`).
    pub const PHY: u8 = 0x01;
    /// `TB_PORT_CAP_POWER`.
    pub const POWER: u8 = 0x02;
    /// `TB_PORT_CAP_TIME1`.
    pub const TIME1: u8 = 0x03;
    /// `TB_PORT_CAP_ADAP`: protocol adapter registers.
    pub const ADAP: u8 = 0x04;
    /// `TB_PORT_CAP_VSE`.
    pub const VSE: u8 = 0x05;
    /// `TB_PORT_CAP_USB4`: USB4 port registers (`PORT_CS_*`).
    pub const USB4: u8 = 0x06;
}

/// `enum tb_switch_cap`.
pub mod switch_cap_id {
    /// `TB_SWITCH_CAP_TMU`.
    pub const TMU: u8 = 0x03;
    /// `TB_SWITCH_CAP_VSE`: a vendor-specific extended capability.
    pub const VSE: u8 = 0x05;
}

/// `enum tb_switch_vse_cap`.
pub mod vse_cap_id {
    /// `TB_VSE_CAP_PLUG_EVENTS` (also EEPROM).
    pub const PLUG_EVENTS: u8 = 0x01;
    /// `TB_VSE_CAP_TIME2`.
    pub const TIME2: u8 = 0x03;
    /// `TB_VSE_CAP_CP_LP`.
    pub const CP_LP: u8 = 0x04;
    /// `TB_VSE_CAP_LINK_CONTROLLER` (also IECS).
    pub const LINK_CONTROLLER: u8 = 0x06;
}

/// An adapter capability header (`struct tb_cap_basic`, the low 16 bits
/// of its first dword): `(next offset, capability id)`.
#[must_use]
pub const fn port_cap(w: u32) -> (u8, u8) {
    (w as u8, (w >> 8) as u8)
}

/// A router capability header decoded the way `tb_switch_next_cap()`
/// walks them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SwitchCap {
    /// Capability id.
    pub id: u8,
    /// Vendor-specific id (VSE capabilities).
    pub vsec_id: u8,
    /// The next capability's offset; 0 ends the list.
    pub next: u16,
}

/// Highest offset a router capability list may point to
/// (`VSE_CAP_OFFSET_MAX`); a `next` at or past it ends the list.
pub const VSE_CAP_OFFSET_MAX: u16 = 0xffff;

/// Decode the two dwords at a router capability (`tb_switch_next_cap()`):
/// a TMU capability is a basic header; a VSE capability is a short
/// header (`length` non-zero) or a long one (`next` in the second dword).
/// `None` for an id Linux does not know ("unknown capability", `-EINVAL`).
#[must_use]
pub const fn switch_next_cap(w: [u32; 2]) -> Option<SwitchCap> {
    let id = (w[0] >> 8) as u8;
    let vsec_id = (w[0] >> 16) as u8;
    let next = match id {
        switch_cap_id::TMU => (w[0] & 0xff) as u16,
        switch_cap_id::VSE => {
            if (w[0] >> 24) == 0 {
                w[1] as u16
            } else {
                (w[0] & 0xff) as u16
            }
        }
        _ => return None,
    };
    Some(SwitchCap {
        id,
        vsec_id,
        next: if next == VSE_CAP_OFFSET_MAX { 0 } else { next },
    })
}

/// `enum tb_port_state`: the lane adapter state of `LANE_ADP_CS_1`
/// (`struct tb_cap_phy.state`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PortState {
    /// `TB_PORT_DISABLED`.
    Disabled,
    /// `TB_PORT_CONNECTING`: link training.
    Connecting,
    /// `TB_PORT_UP`: CL0.
    Up,
    /// `TB_PORT_TX_CL0S`.
    TxCl0s,
    /// `TB_PORT_RX_CL0S`.
    RxCl0s,
    /// `TB_PORT_CL1`.
    Cl1,
    /// `TB_PORT_CL2`.
    Cl2,
    /// `TB_PORT_UNPLUGGED`.
    Unplugged,
    /// A value Linux does not name (8..15).
    Other(u8),
}

impl PortState {
    /// From the 4-bit field.
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v & 0xf {
            0 => Self::Disabled,
            1 => Self::Connecting,
            2 => Self::Up,
            3 => Self::TxCl0s,
            4 => Self::RxCl0s,
            5 => Self::Cl1,
            6 => Self::Cl2,
            7 => Self::Unplugged,
            v => Self::Other(v),
        }
    }

    /// The 4-bit field.
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::Disabled => 0,
            Self::Connecting => 1,
            Self::Up => 2,
            Self::TxCl0s => 3,
            Self::RxCl0s => 4,
            Self::Cl1 => 5,
            Self::Cl2 => 6,
            Self::Unplugged => 7,
            Self::Other(v) => v & 0xf,
        }
    }

    /// Is the link up (`tb_wait_for_port()`: `UP` and the low-power
    /// states)?
    #[must_use]
    pub const fn is_up(self) -> bool {
        matches!(
            self,
            Self::Up | Self::TxCl0s | Self::RxCl0s | Self::Cl1 | Self::Cl2
        )
    }
}

/// `TB_PLUG_EVENTS_USB_DISABLE`: in the plug events capability's `VSC_CS_1`.
pub const TB_PLUG_EVENTS_USB_DISABLE: u32 = 1 << 2;

/// `LANE_ADP_CS_0` (relative to the PHY capability).
pub const LANE_ADP_CS_0: u16 = 0x00;
/// `LANE_ADP_CS_1` (relative to the PHY capability).
pub const LANE_ADP_CS_1: u16 = 0x01;

hw::bitfield! {
    /// `LANE_ADP_CS_1`, with `struct tb_cap_phy`'s `state` field.
    pub struct LaneAdpCs1(u32) {
        /// `LANE_ADP_CS_1_TARGET_SPEED_MASK`.
        TARGET_SPEED: [0..4],
        /// `LANE_ADP_CS_1_TARGET_WIDTH_MASK`.
        TARGET_WIDTH: [4..6],
        /// `LANE_ADP_CS_1_TARGET_WIDTH_ASYM_MASK`.
        TARGET_WIDTH_ASYM: [6..8],
        /// `LANE_ADP_CS_1_CL0S_ENABLE`.
        CL0S_ENABLE: [10],
        /// `LANE_ADP_CS_1_CL1_ENABLE`.
        CL1_ENABLE: [11],
        /// `LANE_ADP_CS_1_CL2_ENABLE`.
        CL2_ENABLE: [12],
        /// `LANE_ADP_CS_1_LD`: lane disable (`tb_cap_phy.disable`).
        LD: [14],
        /// `LANE_ADP_CS_1_LB`: lane bonding.
        LB: [15],
        /// `LANE_ADP_CS_1_CURRENT_SPEED_MASK`.
        CURRENT_SPEED: [16..20],
        /// `LANE_ADP_CS_1_CURRENT_WIDTH_MASK`.
        CURRENT_WIDTH: [20..26],
        /// Adapter state (`tb_cap_phy.state`, `enum tb_port_state`).
        STATE: [26..30],
        /// `LANE_ADP_CS_1_PMS`.
        PMS: [30],
    }
}

/// `LANE_ADP_CS_1_CURRENT_SPEED_GEN2` (10 Gb/s per lane).
pub const LANE_SPEED_GEN2: u32 = 0x8;
/// `LANE_ADP_CS_1_CURRENT_SPEED_GEN3` (20 Gb/s per lane).
pub const LANE_SPEED_GEN3: u32 = 0x4;
/// `LANE_ADP_CS_1_CURRENT_SPEED_GEN4` (40 Gb/s per lane).
pub const LANE_SPEED_GEN4: u32 = 0x2;

/// `PORT_CS_18` (relative to the USB4 port capability).
pub const PORT_CS_18: u16 = 0x12;
/// `PORT_CS_19` (relative to the USB4 port capability).
pub const PORT_CS_19: u16 = 0x13;

hw::bitfield! {
    /// `PORT_CS_18`.
    pub struct PortCs18(u32) {
        /// `PORT_CS_18_BE`: bonding enabled.
        BE: [8],
        /// `PORT_CS_18_TCM`: the link is Thunderbolt 3 compatible (not USB4).
        TCM: [9],
        /// `PORT_CS_18_CPS`: CLx protocol support.
        CPS: [10],
        /// `PORT_CS_18_WOCS`: woke on connect.
        WOCS: [16],
        /// `PORT_CS_18_WODS`: woke on disconnect.
        WODS: [17],
        /// `PORT_CS_18_WOU4S`: woke on USB4.
        WOU4S: [18],
        /// `PORT_CS_18_CSA`.
        CSA: [22],
        /// `PORT_CS_18_TIP`.
        TIP: [24],
    }
}

hw::bitfield! {
    /// `PORT_CS_19`.
    pub struct PortCs19(u32) {
        /// `PORT_CS_19_DPR`: downstream port reset.
        DPR: [0],
        /// `PORT_CS_19_PC`: port configured.
        PC: [3],
        /// `PORT_CS_19_PID`: inter-domain.
        PID: [4],
        /// `PORT_CS_19_WOC`: wake on connect.
        WOC: [16],
        /// `PORT_CS_19_WOD`: wake on disconnect.
        WOD: [17],
        /// `PORT_CS_19_WOU4`: wake on USB4.
        WOU4: [18],
        /// `PORT_CS_19_START_ASYM`.
        START_ASYM: [24],
    }
}

/// `ADP_PCIE_CS_0` (relative to the adapter capability).
pub const ADP_PCIE_CS_0: u16 = 0x00;
/// `ADP_PCIE_CS_1` (relative to the adapter capability).
pub const ADP_PCIE_CS_1: u16 = 0x01;

hw::bitfield! {
    /// `ADP_PCIE_CS_0`.
    pub struct AdpPcieCs0(u32) {
        /// `ADP_PCIE_CS_0_LTSSM_MASK` (`enum tb_pcie_ltssm_state`).
        LTSSM: [25..29],
        /// `ADP_PCIE_CS_0_PE`: path enable.
        PE: [31],
    }
}

hw::bitfield! {
    /// `ADP_PCIE_CS_1`.
    pub struct AdpPcieCs1(u32) {
        /// `ADP_PCIE_CS_1_EE`: extended encapsulation.
        EE: [0],
    }
}

/// `USB4_PCIE_LTSSM_DETECT`: where `tb_pci_pre_activate()` waits.
pub const LTSSM_DETECT: u32 = 0;

/// `ADP_USB3_CS_0` (relative to the adapter capability).
pub const ADP_USB3_CS_0: u16 = 0x00;
/// `ADP_USB3_CS_1`.
pub const ADP_USB3_CS_1: u16 = 0x01;
/// `ADP_USB3_CS_2`.
pub const ADP_USB3_CS_2: u16 = 0x02;
/// `ADP_USB3_CS_3`.
pub const ADP_USB3_CS_3: u16 = 0x03;
/// `ADP_USB3_CS_4`.
pub const ADP_USB3_CS_4: u16 = 0x04;

hw::bitfield! {
    /// `ADP_USB3_CS_0`.
    pub struct AdpUsb3Cs0(u32) {
        /// `ADP_USB3_CS_0_V`: valid.
        V: [30],
        /// `ADP_USB3_CS_0_PE`: path enable.
        PE: [31],
    }
}

hw::bitfield! {
    /// `ADP_USB3_CS_1`: consumed bandwidth.
    pub struct AdpUsb3Cs1(u32) {
        /// `ADP_USB3_CS_1_CUBW_MASK`: consumed upstream.
        CUBW: [0..12],
        /// `ADP_USB3_CS_1_CDBW_MASK`: consumed downstream.
        CDBW: [12..24],
        /// `ADP_USB3_CS_1_HCA`: host controller acknowledge.
        HCA: [31],
    }
}

hw::bitfield! {
    /// `ADP_USB3_CS_2`: allocated bandwidth.
    pub struct AdpUsb3Cs2(u32) {
        /// `ADP_USB3_CS_2_AUBW_MASK`: allocated upstream.
        AUBW: [0..12],
        /// `ADP_USB3_CS_2_ADBW_MASK`: allocated downstream.
        ADBW: [12..24],
        /// `ADP_USB3_CS_2_CMR`: connection manager request.
        CMR: [31],
    }
}

hw::bitfield! {
    /// `ADP_USB3_CS_4`.
    pub struct AdpUsb3Cs4(u32) {
        /// `ADP_USB3_CS_4_MSLR_MASK`: maximum supported link rate.
        MSLR: [12..19],
    }
}

/// `ADP_USB3_CS_4_MSLR_20G`.
pub const MSLR_20G: u32 = 0x1;

// ---------------------------------------------------------------------------
// Lane adapter capabilities and link width
// ---------------------------------------------------------------------------

hw::bitfield! {
    /// `LANE_ADP_CS_0`: what the lane adapter supports.
    pub struct LaneAdpCs0(u32) {
        /// `LANE_ADP_CS_0_SUPPORTED_SPEED_MASK`.
        SUPPORTED_SPEED: [16..20],
        /// `LANE_ADP_CS_0_SUPPORTED_WIDTH_MASK`: a [`LinkWidth`] mask.
        SUPPORTED_WIDTH: [20..26],
        /// `LANE_ADP_CS_0_CL0S_SUPPORT`.
        CL0S_SUPPORT: [26],
        /// `LANE_ADP_CS_0_CL1_SUPPORT`.
        CL1_SUPPORT: [27],
        /// `LANE_ADP_CS_0_CL2_SUPPORT`.
        CL2_SUPPORT: [28],
    }
}

/// `LANE_ADP_CS_1_TARGET_WIDTH_SINGLE`.
pub const TARGET_WIDTH_SINGLE: u32 = 0x1;
/// `LANE_ADP_CS_1_TARGET_WIDTH_DUAL`.
pub const TARGET_WIDTH_DUAL: u32 = 0x3;

/// `enum tb_link_width`: the encoding of `LANE_ADP_CS_1.CURRENT_WIDTH`
/// and of the `LANE_ADP_CS_0.SUPPORTED_WIDTH` mask.
pub mod link_width {
    /// `TB_LINK_WIDTH_SINGLE`.
    pub const SINGLE: u32 = 1 << 0;
    /// `TB_LINK_WIDTH_DUAL`.
    pub const DUAL: u32 = 1 << 1;
    /// `TB_LINK_WIDTH_ASYM_TX`.
    pub const ASYM_TX: u32 = 1 << 2;
    /// `TB_LINK_WIDTH_ASYM_RX`.
    pub const ASYM_RX: u32 = 1 << 3;
    /// Every bonded width (`tb_switch_lane_bonding_enable()` waits for any).
    pub const BONDED: u32 = DUAL | ASYM_TX | ASYM_RX;
}

/// Link speed in Gb/s per lane from `LANE_ADP_CS_1.CURRENT_SPEED`
/// (`tb_port_get_link_speed()`).
#[must_use]
pub const fn link_speed(cs1: LaneAdpCs1) -> u8 {
    match cs1.get(LaneAdpCs1::CURRENT_SPEED) {
        LANE_SPEED_GEN4 => 40,
        LANE_SPEED_GEN3 => 20,
        _ => 10,
    }
}

/// Link generation from a link speed (`tb_port_get_link_generation()`).
#[must_use]
pub const fn link_generation(speed: u8) -> u8 {
    match speed {
        40 => 4,
        20 => 3,
        _ => 2,
    }
}

// ---------------------------------------------------------------------------
// Time management unit
// ---------------------------------------------------------------------------

/// `TMU_RTR_CS_0` (relative to the router TMU capability).
pub const TMU_RTR_CS_0: u16 = 0x00;
/// `TMU_RTR_CS_1`: local time, low part.
pub const TMU_RTR_CS_1: u16 = 0x01;
/// `TMU_RTR_CS_3`: local time high bits and the time stamp interval.
pub const TMU_RTR_CS_3: u16 = 0x03;
/// `TMU_RTR_CS_15`: averaging constants.
pub const TMU_RTR_CS_15: u16 = 0x0f;
/// `TMU_RTR_CS_18`: delta averaging constant (enhanced mode).
pub const TMU_RTR_CS_18: u16 = 0x12;
/// `TMU_RTR_CS_22`: post local time (two dwords).
pub const TMU_RTR_CS_22: u16 = 0x16;
/// `TMU_RTR_CS_24`: post time (two dwords).
pub const TMU_RTR_CS_24: u16 = 0x18;
/// `TMU_RTR_CS_25`: post time, high dword.
pub const TMU_RTR_CS_25: u16 = 0x19;

hw::bitfield! {
    /// `TMU_RTR_CS_0`.
    pub struct TmuRtrCs0(u32) {
        /// `TMU_RTR_CS_0_FREQ_WIND_MASK`.
        FREQ_WIND: [16..27],
        /// `TMU_RTR_CS_0_TD`: time disruption.
        TD: [27],
        /// `TMU_RTR_CS_0_UCAP`: uni-directional mode supported.
        UCAP: [30],
    }
}

hw::bitfield! {
    /// `TMU_RTR_CS_3`.
    pub struct TmuRtrCs3(u32) {
        /// `TMU_RTR_CS_3_LOCAL_TIME_NS_MASK`.
        LOCAL_TIME_NS: [0..16],
        /// `TMU_RTR_CS_3_TS_PACKET_INTERVAL_MASK`: the time stamp rate.
        TS_PACKET_INTERVAL: [16..32],
    }
}

hw::bitfield! {
    /// `TMU_RTR_CS_15`.
    pub struct TmuRtrCs15(u32) {
        /// `TMU_RTR_CS_15_FREQ_AVG_MASK`.
        FREQ_AVG: [0..6],
        /// `TMU_RTR_CS_15_DELAY_AVG_MASK`.
        DELAY_AVG: [6..12],
        /// `TMU_RTR_CS_15_OFFSET_AVG_MASK`.
        OFFSET_AVG: [12..18],
        /// `TMU_RTR_CS_15_ERROR_AVG_MASK`.
        ERROR_AVG: [18..24],
    }
}

hw::bitfield! {
    /// `TMU_RTR_CS_18`.
    pub struct TmuRtrCs18(u32) {
        /// `TMU_RTR_CS_18_DELTA_AVG_CONST_MASK`.
        DELTA_AVG_CONST: [16..24],
    }
}

/// `TMU_ADP_CS_3` (relative to the adapter TIME1 capability).
pub const TMU_ADP_CS_3: u16 = 0x03;
/// `TMU_ADP_CS_6`.
pub const TMU_ADP_CS_6: u16 = 0x06;
/// `TMU_ADP_CS_8`.
pub const TMU_ADP_CS_8: u16 = 0x08;
/// `TMU_ADP_CS_9`.
pub const TMU_ADP_CS_9: u16 = 0x09;

hw::bitfield! {
    /// `TMU_ADP_CS_3`.
    pub struct TmuAdpCs3(u32) {
        /// `TMU_ADP_CS_3_UDM`: uni-directional mode.
        UDM: [29],
    }
}

hw::bitfield! {
    /// `TMU_ADP_CS_6`.
    pub struct TmuAdpCs6(u32) {
        /// `TMU_ADP_CS_6_DTS`: time sync disabled.
        DTS: [1],
        /// `TMU_ADP_CS_6_DISABLE_TMU_OBJ_MASK` (Titan Ridge).
        DISABLE_TMU_OBJ: [2..4],
    }
}

hw::bitfield! {
    /// `TMU_ADP_CS_8`.
    pub struct TmuAdpCs8(u32) {
        /// `TMU_ADP_CS_8_REPL_TIMEOUT_MASK`.
        REPL_TIMEOUT: [0..15],
        /// `TMU_ADP_CS_8_EUDM`: enhanced uni-directional mode.
        EUDM: [15],
        /// `TMU_ADP_CS_8_REPL_THRESHOLD_MASK`.
        REPL_THRESHOLD: [16..26],
    }
}

hw::bitfield! {
    /// `TMU_ADP_CS_9`.
    pub struct TmuAdpCs9(u32) {
        /// `TMU_ADP_CS_9_REPL_N_MASK`.
        REPL_N: [0..8],
        /// `TMU_ADP_CS_9_DIRSWITCH_N_MASK`.
        DIRSWITCH_N: [8..16],
        /// `TMU_ADP_CS_9_ADP_TS_INTERVAL_MASK`.
        ADP_TS_INTERVAL: [16..32],
    }
}

/// `TB_TIME_VSEC_3_CS_9` (Thunderbolt 3, relative to `TB_VSE_CAP_TIME2`).
pub const TB_TIME_VSEC_3_CS_9: u16 = 0x09;
/// `TB_TIME_VSEC_3_CS_9_TMU_OBJ_MASK`.
pub const TB_TIME_VSEC_3_CS_9_TMU_OBJ: u32 = 0x3 << 16;
/// `TB_TIME_VSEC_3_CS_26` (Thunderbolt 3, relative to `TB_VSE_CAP_TIME2`).
pub const TB_TIME_VSEC_3_CS_26: u16 = 0x1a;
/// `TB_TIME_VSEC_3_CS_26_TD`: time disruption.
pub const TB_TIME_VSEC_3_CS_26_TD: u32 = 1 << 22;

// ---------------------------------------------------------------------------
// Thunderbolt 1-3 plug events and link controllers
// ---------------------------------------------------------------------------

/// `TB_PLUG_EVENTS_CS_1_LANE_DISABLE`.
pub const TB_PLUG_EVENTS_CS_1_LANE_DISABLE: u32 = 1 << 3;
/// `TB_PLUG_EVENTS_CS_1_DPOUT_DISABLE`.
pub const TB_PLUG_EVENTS_CS_1_DPOUT_DISABLE: u32 = 1 << 4;
/// `TB_PLUG_EVENTS_CS_1_LOW_DPIN_DISABLE`.
pub const TB_PLUG_EVENTS_CS_1_LOW_DPIN_DISABLE: u32 = 1 << 5;
/// `TB_PLUG_EVENTS_CS_1_HIGH_DPIN_DISABLE`.
pub const TB_PLUG_EVENTS_CS_1_HIGH_DPIN_DISABLE: u32 = 1 << 6;
/// The bits `tb_plug_events_active()` clears to turn plug events on
/// (2..6: USB, lane, DP OUT, low and high DP IN disables) and sets to
/// turn them off.
pub const TB_PLUG_EVENTS_CS_1_DISABLES: u32 = 0x7c;
/// `TB_PLUG_EVENTS_PCIE_WR_DATA` (relative to the plug events capability).
pub const TB_PLUG_EVENTS_PCIE_WR_DATA: u16 = 0x1b;
/// `TB_PLUG_EVENTS_PCIE_CMD`.
pub const TB_PLUG_EVENTS_PCIE_CMD: u16 = 0x1c;

hw::bitfield! {
    /// `TB_PLUG_EVENTS_PCIE_CMD`: a write to a PCIe bridge's
    /// configuration space through the plug events capability (Titan Ridge).
    pub struct PlugEventsPcieCmd(u32) {
        /// `TB_PLUG_EVENTS_PCIE_CMD_DW_OFFSET_MASK`.
        DW_OFFSET: [0..10],
        /// `TB_PLUG_EVENTS_PCIE_CMD_BR_MASK`: one bit per bridge.
        BR: [10..18],
        /// `TB_PLUG_EVENTS_PCIE_CMD_RD_WR_MASK`.
        RD_WR: [21],
        /// `TB_PLUG_EVENTS_PCIE_CMD_COMMAND_MASK`.
        COMMAND: [22..25],
        /// `TB_PLUG_EVENTS_PCIE_CMD_REQ_ACK_MASK`: set to start, cleared when done.
        REQ_ACK: [30],
        /// `TB_PLUG_EVENTS_PCIE_CMD_TIMEOUT_MASK`.
        TIMEOUT: [31],
    }
}

/// `TB_PLUG_EVENTS_PCIE_CMD_COMMAND_VAL`.
pub const TB_PLUG_EVENTS_PCIE_CMD_COMMAND_VAL: u32 = 0x2;

/// `TB_LC_DESC` (relative to the link controller capability).
pub const TB_LC_DESC: u16 = 0x02;
/// `TB_LC_SNK_ALLOCATION` (relative to the link controller capability).
pub const TB_LC_SNK_ALLOCATION: u16 = 0x10;
/// `TB_LC_PORT_MODE` (relative to a port's link controller registers).
pub const TB_LC_PORT_MODE: u16 = 0x26;
/// `TB_LC_CS_42`.
pub const TB_LC_CS_42: u16 = 0x2a;
/// `TB_LC_PORT_ATTR`.
pub const TB_LC_PORT_ATTR: u16 = 0x8d;
/// `TB_LC_SX_CTRL`.
pub const TB_LC_SX_CTRL: u16 = 0x96;
/// `TB_LC_LINK_ATTR`.
pub const TB_LC_LINK_ATTR: u16 = 0x97;
/// `TB_LC_LINK_REQ`.
pub const TB_LC_LINK_REQ: u16 = 0xad;

hw::bitfield! {
    /// `TB_LC_DESC`: how many link controllers and where their registers are.
    pub struct LcDesc(u32) {
        /// `TB_LC_DESC_NLC_MASK`: number of link controllers.
        NLC: [0..4],
        /// `TB_LC_DESC_SIZE_MASK`: where the per-port registers start.
        SIZE: [8..16],
        /// `TB_LC_DESC_PORT_SIZE_MASK`: dwords per port.
        PORT_SIZE: [16..28],
    }
}

hw::bitfield! {
    /// `TB_LC_SX_CTRL`.
    pub struct LcSxCtrl(u32) {
        /// `TB_LC_SX_CTRL_WOC`: wake on connect.
        WOC: [1],
        /// `TB_LC_SX_CTRL_WOD`: wake on disconnect.
        WOD: [2],
        /// `TB_LC_SX_CTRL_WODPC`: wake on DP connect.
        WODPC: [3],
        /// `TB_LC_SX_CTRL_WODPD`: wake on DP disconnect.
        WODPD: [4],
        /// `TB_LC_SX_CTRL_WOU4`: wake on USB4.
        WOU4: [5],
        /// `TB_LC_SX_CTRL_WOP`: wake on PCIe.
        WOP: [6],
        /// `TB_LC_SX_CTRL_L1C`: lane 1 (odd adapter) configured.
        L1C: [16],
        /// `TB_LC_SX_CTRL_L1D`: lane 1 is inter-domain.
        L1D: [17],
        /// `TB_LC_SX_CTRL_L2C`: lane 2 (even adapter) configured.
        L2C: [20],
        /// `TB_LC_SX_CTRL_L2D`: lane 2 is inter-domain.
        L2D: [21],
        /// `TB_LC_SX_CTRL_SLI`: start lane initialization.
        SLI: [29],
        /// `TB_LC_SX_CTRL_UPSTREAM`: the port is the upstream one.
        UPSTREAM: [30],
        /// `TB_LC_SX_CTRL_SLP`: sleep.
        SLP: [31],
    }
}

/// `TB_LC_PORT_ATTR_BE`: lane bonding possible.
pub const TB_LC_PORT_ATTR_BE: u32 = 1 << 12;
/// `TB_LC_PORT_MODE_DPR`: downstream port reset.
pub const TB_LC_PORT_MODE_DPR: u32 = 1 << 0;
/// `TB_LC_CS_42_USB_PLUGGED`.
pub const TB_LC_CS_42_USB_PLUGGED: u32 = 1 << 31;
/// `TB_LC_LINK_ATTR_CPS`.
pub const TB_LC_LINK_ATTR_CPS: u32 = 1 << 18;
/// `TB_LC_LINK_REQ_XHCI_CONNECT`.
pub const TB_LC_LINK_REQ_XHCI_CONNECT: u32 = 1 << 31;
/// `TB_LC_SNK_ALLOCATION_SNK0_MASK`.
pub const TB_LC_SNK_ALLOCATION_SNK0_MASK: u32 = 0xf;
/// `TB_LC_SNK_ALLOCATION_SNK1_SHIFT`.
pub const TB_LC_SNK_ALLOCATION_SNK1_SHIFT: u32 = 4;
/// `TB_LC_SNK_ALLOCATION_SNK1_MASK`.
pub const TB_LC_SNK_ALLOCATION_SNK1_MASK: u32 = 0xf0;
/// `TB_LC_SNK_ALLOCATION_SNK0_CM` / `SNK1_CM`: owned by the connection manager.
pub const TB_LC_SNK_ALLOCATION_CM: u32 = 0x1;

// ---------------------------------------------------------------------------
// DisplayPort adapters
// ---------------------------------------------------------------------------

/// `ADP_DP_CS_0` (relative to the adapter capability).
pub const ADP_DP_CS_0: u16 = 0x00;
/// `ADP_DP_CS_1`.
pub const ADP_DP_CS_1: u16 = 0x01;
/// `ADP_DP_CS_2`.
pub const ADP_DP_CS_2: u16 = 0x02;
/// `ADP_DP_CS_3`.
pub const ADP_DP_CS_3: u16 = 0x03;
/// `DP_LOCAL_CAP`.
pub const DP_LOCAL_CAP: u16 = 0x04;
/// `DP_REMOTE_CAP`.
pub const DP_REMOTE_CAP: u16 = 0x05;
/// `DP_STATUS` (DP IN, bandwidth allocation mode).
pub const DP_STATUS: u16 = 0x06;
/// `DP_STATUS_CTRL` (DP OUT).
pub const DP_STATUS_CTRL: u16 = 0x06;
/// `DP_COMMON_CAP`.
pub const DP_COMMON_CAP: u16 = 0x07;
/// `ADP_DP_CS_8`.
pub const ADP_DP_CS_8: u16 = 0x08;

hw::bitfield! {
    /// `ADP_DP_CS_0`.
    pub struct AdpDpCs0(u32) {
        /// `ADP_DP_CS_0_VIDEO_HOPID_MASK`.
        VIDEO_HOPID: [16..27],
        /// `ADP_DP_CS_0_AE`: AUX enable.
        AE: [30],
        /// `ADP_DP_CS_0_VE`: video enable.
        VE: [31],
    }
}

hw::bitfield! {
    /// `ADP_DP_CS_1`.
    pub struct AdpDpCs1(u32) {
        /// `ADP_DP_CS_1_AUX_TX_HOPID_MASK`.
        AUX_TX_HOPID: [0..11],
        /// `ADP_DP_CS_1_AUX_RX_HOPID_MASK`.
        AUX_RX_HOPID: [11..22],
    }
}

hw::bitfield! {
    /// `ADP_DP_CS_2`.
    pub struct AdpDpCs2(u32) {
        /// `ADP_DP_CS_2_NRD_MLC_MASK`: non-reduced lane count.
        NRD_MLC: [0..3],
        /// `ADP_DP_CS_2_HPD`: hot plug detect (DP OUT).
        HPD: [6],
        /// `ADP_DP_CS_2_NRD_MLR_MASK`: non-reduced link rate.
        NRD_MLR: [7..10],
        /// `ADP_DP_CS_2_CA`: CM acknowledge.
        CA: [10],
        /// `ADP_DP_CS_2_GR_MASK`: granularity.
        GR: [11..13],
        /// `ADP_DP_CS_2_GROUP_ID_MASK`.
        GROUP_ID: [13..16],
        /// `ADP_DP_CS_2_CM_ID_MASK`.
        CM_ID: [16..20],
        /// `ADP_DP_CS_2_CMMS`: the CM supports bandwidth allocation mode.
        CMMS: [20],
        /// `ADP_DP_CS_2_ESTIMATED_BW_MASK`.
        ESTIMATED_BW: [24..32],
    }
}

hw::bitfield! {
    /// `ADP_DP_CS_3`.
    pub struct AdpDpCs3(u32) {
        /// `ADP_DP_CS_3_HPDC`: clear HPD.
        HPDC: [9],
    }
}

hw::bitfield! {
    /// `DP_STATUS` (DP IN).
    pub struct DpStatus(u32) {
        /// `DP_STATUS_ALLOCATED_BW_MASK`.
        ALLOCATED_BW: [24..32],
    }
}

hw::bitfield! {
    /// `DP_STATUS_CTRL` (DP OUT).
    pub struct DpStatusCtrl(u32) {
        /// `DP_STATUS_CTRL_CMHS`: CM handshake.
        CMHS: [25],
        /// `DP_STATUS_CTRL_UF`: usage flag.
        UF: [26],
    }
}

hw::bitfield! {
    /// `DP_COMMON_CAP`, and the layout of `DP_LOCAL_CAP` and `DP_REMOTE_CAP`.
    pub struct DpCap(u32) {
        /// `DP_COMMON_CAP_RATE_MASK`.
        RATE: [8..12],
        /// `DP_COMMON_CAP_LANES_MASK`.
        LANES: [12..15],
        /// `DP_COMMON_CAP_UHBR10`.
        UHBR10: [17],
        /// `DP_COMMON_CAP_UHBR20`.
        UHBR20: [18],
        /// `DP_COMMON_CAP_UHBR13_5`.
        UHBR13_5: [19],
        /// `DP_COMMON_CAP_LTTPR_NS`: LTTPR not supported.
        LTTPR_NS: [27],
        /// `DP_COMMON_CAP_BW_MODE`: bandwidth allocation mode supported.
        BW_MODE: [28],
        /// `DP_COMMON_CAP_DPRX_DONE`: the DPRX capability read completed.
        DPRX_DONE: [31],
    }
}

hw::bitfield! {
    /// `ADP_DP_CS_8`.
    pub struct AdpDpCs8(u32) {
        /// `ADP_DP_CS_8_REQUESTED_BW_MASK`.
        REQUESTED_BW: [0..8],
        /// `ADP_DP_CS_8_DPME`: bandwidth allocation mode enabled (by the DPTX).
        DPME: [30],
        /// `ADP_DP_CS_8_DR`: a DPTX bandwidth request is pending.
        DR: [31],
    }
}

// ---------------------------------------------------------------------------
// Path configuration space
// ---------------------------------------------------------------------------

/// Dwords per HopID in the path space (`TB_CFG_HOPS` offset `2 * hopid`).
pub const HOP_DWORDS: usize = 2;

/// `struct tb_regs_hop`: one path-table entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Hop {
    /// HopID on the next router (11 bits).
    pub next_hop: u16,
    /// Output adapter on this router (6 bits).
    pub out_port: u8,
    /// Initial credits (7 bits; vendor defined on USB4 protocol adapters).
    pub initial_credits: u8,
    /// Power-management packet support.
    pub pmps: bool,
    /// The six `unknown1` bits (written zero).
    pub unknown1: u8,
    /// Valid.
    pub enable: bool,
    /// Weight (4 bits).
    pub weight: u8,
    /// The four `unknown2` bits (written zero).
    pub unknown2: u8,
    /// Priority (3 bits).
    pub priority: u8,
    /// Drop packets.
    pub drop_packages: bool,
    /// Counter index (11 bits).
    pub counter: u16,
    /// Counter enable.
    pub counter_enable: bool,
    /// Ingress flow control.
    pub ingress_fc: bool,
    /// Egress flow control.
    pub egress_fc: bool,
    /// Ingress shared buffering.
    pub ingress_shared_buffer: bool,
    /// Egress shared buffering.
    pub egress_shared_buffer: bool,
    /// Pending (set by the router while the path drains).
    pub pending: bool,
    /// The three `unknown3` bits (written zero).
    pub unknown3: u8,
}

const fn bit(v: bool, n: u32) -> u32 {
    if v { 1 << n } else { 0 }
}

impl Hop {
    /// From the two dwords.
    #[must_use]
    pub const fn decode(w: [u32; HOP_DWORDS]) -> Self {
        Self {
            next_hop: (w[0] & 0x7ff) as u16,
            out_port: ((w[0] >> 11) & 0x3f) as u8,
            initial_credits: ((w[0] >> 17) & 0x7f) as u8,
            pmps: w[0] & (1 << 24) != 0,
            unknown1: ((w[0] >> 25) & 0x3f) as u8,
            enable: w[0] & (1 << 31) != 0,
            weight: (w[1] & 0xf) as u8,
            unknown2: ((w[1] >> 4) & 0xf) as u8,
            priority: ((w[1] >> 8) & 7) as u8,
            drop_packages: w[1] & (1 << 11) != 0,
            counter: ((w[1] >> 12) & 0x7ff) as u16,
            counter_enable: w[1] & (1 << 23) != 0,
            ingress_fc: w[1] & (1 << 24) != 0,
            egress_fc: w[1] & (1 << 25) != 0,
            ingress_shared_buffer: w[1] & (1 << 26) != 0,
            egress_shared_buffer: w[1] & (1 << 27) != 0,
            pending: w[1] & (1 << 28) != 0,
            unknown3: ((w[1] >> 29) & 7) as u8,
        }
    }

    /// The two dwords.
    #[must_use]
    pub const fn encode(self) -> [u32; HOP_DWORDS] {
        [
            (self.next_hop as u32 & 0x7ff)
                | (self.out_port as u32 & 0x3f) << 11
                | (self.initial_credits as u32 & 0x7f) << 17
                | bit(self.pmps, 24)
                | (self.unknown1 as u32 & 0x3f) << 25
                | bit(self.enable, 31),
            (self.weight as u32 & 0xf)
                | (self.unknown2 as u32 & 0xf) << 4
                | (self.priority as u32 & 7) << 8
                | bit(self.drop_packages, 11)
                | (self.counter as u32 & 0x7ff) << 12
                | bit(self.counter_enable, 23)
                | bit(self.ingress_fc, 24)
                | bit(self.egress_fc, 25)
                | bit(self.ingress_shared_buffer, 26)
                | bit(self.egress_shared_buffer, 27)
                | bit(self.pending, 28)
                | (self.unknown3 as u32 & 7) << 29,
        ]
    }
}

/// Dual-link pairing (`tb_switch_default_link_ports()`): lane adapter `i`
/// followed by lane adapter `i + 1` are the two lanes of one USB4 port;
/// the second is lane 1 (`link_nr = 1`). Returns, per adapter number, its
/// partner, given which adapters (`0..=max_port`) are lane adapters.
/// Pairs are taken greedily from the lowest adapter, as Linux does.
#[must_use]
pub fn dual_links<const P: usize>(is_lane: &[bool; P], max_port: usize) -> [Option<u8>; P] {
    let mut out = [None; P];
    let last = max_port.min(P.saturating_sub(1));
    let mut i = 1;
    while i < last {
        if is_lane[i] && is_lane[i + 1] && out[i].is_none() && out[i + 1].is_none() {
            out[i] = Some((i + 1) as u8);
            out[i + 1] = Some(i as u8);
        }
        i += 1;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_layouts() {
        // tb_regs_hop: next_hop:11 out_port:6 initial_credits:7 pmps:1 unknown1:6 enable:1.
        let hop = Hop {
            next_hop: 8,
            out_port: 1,
            initial_credits: 16,
            enable: true,
            weight: 1,
            priority: 3,
            ingress_fc: true,
            egress_fc: true,
            ..Hop::default()
        };
        assert_eq!(
            hop.encode(),
            [8 | 1 << 11 | 16 << 17 | 1 << 31, 1 | 3 << 8 | 3 << 24]
        );
        // A PCIe-down adapter header with 8 input HopIDs.
        let adapter = AdapterHeader {
            kind: AdapterType::PcieDown.raw(),
            port_number: 9,
            max_in_hop_id: 8,
            max_out_hop_id: 8,
            nfc_credits: 7 << 20,
            ..AdapterHeader::default()
        };
        let words = adapter.encode();
        assert_eq!(words[2], 0x10_0101);
        assert_eq!(words[3], 9 << 20);
        assert_eq!(AdapterHeader::decode(words).total_credits(), 7);
        // A USB4 v1 router's thunderbolt_version is 0x20.
        let router = RouterHeader {
            thunderbolt_version: 0x20,
            ..RouterHeader::default()
        };
        assert_eq!(router.usb4_version(), 1);
        let conf = router.configured(1, Route::new(0x3).unwrap());
        assert_eq!(
            (conf.cmuv, conf.depth, conf.plug_events_delay, conf.enabled),
            (0x10, 1, 0xff, true)
        );
    }

    #[test]
    fn switch_caps_follow_linux() {
        // TMU: basic header.
        assert_eq!(
            switch_next_cap([0x0040_0310, 0]),
            Some(SwitchCap {
                id: 3,
                vsec_id: 0x40,
                next: 0x10
            })
        );
        // VSE short: length non-zero, next in byte 0.
        assert_eq!(
            switch_next_cap([0x0801_0520, 0]).map(|c| (c.vsec_id, c.next)),
            Some((1, 0x20))
        );
        // VSE long: length zero, next in the second dword.
        assert_eq!(
            switch_next_cap([0x0006_0500, 0x0010_0200]).map(|c| (c.vsec_id, c.next)),
            Some((6, 0x200))
        );
        assert_eq!(switch_next_cap([0x0000_0700, 0]), None);
    }

    #[test]
    fn dual_links_pair_adjacent_lanes() {
        // Host router: 1,2 lanes; 3,4 lanes; 5 NHI; 6..
        let mut lanes = [false; 8];
        for i in [1, 2, 3, 4, 7] {
            lanes[i] = true;
        }
        let d = dual_links(&lanes, 7);
        assert_eq!(d[1], Some(2));
        assert_eq!(d[2], Some(1));
        assert_eq!(d[3], Some(4));
        assert_eq!(d[7], None);
    }

    proptest! {
        #[test]
        fn hop_round_trips(w0: u32, w1: u32) {
            prop_assert_eq!(Hop::decode([w0, w1]).encode(), [w0, w1]);
        }

        #[test]
        fn router_header_round_trips(w: [u32; 5]) {
            let h = RouterHeader::decode(w);
            prop_assert_eq!(RouterHeader::decode(h.encode()), h);
            // Every field that exists round trips bit for bit.
            let mask = [!0u32, 0xff7f_ffff, !0, !0, 0xff00_ffff];
            let e = h.encode();
            for i in 0..5 {
                prop_assert_eq!(e[i] & mask[i], w[i] & mask[i]);
            }
        }

        #[test]
        fn adapter_header_round_trips(w: [u32; 8]) {
            let h = AdapterHeader::decode(w);
            prop_assert_eq!(AdapterHeader::decode(h.encode()), h);
        }

        #[test]
        fn dual_links_are_symmetric(lanes: [bool; 16], max in 0usize..16) {
            let d = dual_links(&lanes, max);
            for (i, p) in d.iter().enumerate() {
                if let Some(p) = p {
                    prop_assert_eq!(d[*p as usize], Some(i as u8));
                    prop_assert!(lanes[i] && lanes[*p as usize]);
                    prop_assert_eq!(i.abs_diff(*p as usize), 1);
                    prop_assert!(i >= 1 && i <= max && (*p as usize) <= max);
                }
            }
        }
    }
}
