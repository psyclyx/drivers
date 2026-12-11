//! The hub class (USB 2.0 chapter 11, USB 3.2 chapter 10):
//! descriptors, status words, feature selectors and the class requests
//! `drivers/usb/core/hub.c` sends (`include/uapi/linux/usb/ch11.h`).

use pure_hw::ByteSource;

use super::ch9::{DIR_IN, RECIP_DEVICE, RECIP_OTHER, SetupPacket, TYPE_CLASS, descriptor, request};

/// `USB_RT_HUB`: class request to the hub device.
pub const RT_HUB: u8 = TYPE_CLASS | RECIP_DEVICE;
/// `USB_RT_PORT`: class request to a port ("other" recipient).
pub const RT_PORT: u8 = TYPE_CLASS | RECIP_OTHER;

/// Hub class requests beyond the standard ones (`HUB_*` in ch11.h).
pub mod hub_request {
    /// CLEAR_TT_BUFFER.
    pub const CLEAR_TT_BUFFER: u8 = 8;
    /// RESET_TT.
    pub const RESET_TT: u8 = 9;
    /// GET_TT_STATE.
    pub const GET_TT_STATE: u8 = 10;
    /// STOP_TT.
    pub const STOP_TT: u8 = 11;
    /// SET_HUB_DEPTH (USB 3).
    pub const SET_HUB_DEPTH: u8 = 12;
    /// GET_PORT_ERR_COUNT (USB 3).
    pub const GET_PORT_ERR_COUNT: u8 = 13;
}

/// Port status types for GET_STATUS wValue (USB 3.1 10.16.2.6).
pub mod port_status_type {
    /// `HUB_PORT_STATUS`: the 4-byte status/change words.
    pub const PORT_STATUS: u16 = 0;
    /// `HUB_PORT_PD_STATUS`.
    pub const PD_STATUS: u16 = 1;
    /// `HUB_EXT_PORT_STATUS`: 8 bytes, with the extended status dword.
    pub const EXT_PORT_STATUS: u16 = 2;
}

/// Hub feature selectors (`C_HUB_*`).
pub mod hub_feature {
    /// C_HUB_LOCAL_POWER.
    pub const C_LOCAL_POWER: u16 = 0;
    /// C_HUB_OVER_CURRENT.
    pub const C_OVER_CURRENT: u16 = 1;
}

/// Port feature selectors (`USB_PORT_FEAT_*`).
pub mod port_feature {
    /// PORT_CONNECTION.
    pub const CONNECTION: u16 = 0;
    /// PORT_ENABLE.
    pub const ENABLE: u16 = 1;
    /// PORT_SUSPEND (L2).
    pub const SUSPEND: u16 = 2;
    /// PORT_OVER_CURRENT.
    pub const OVER_CURRENT: u16 = 3;
    /// PORT_RESET.
    pub const RESET: u16 = 4;
    /// PORT_L1 (USB 2) / PORT_LINK_STATE (USB 3): both are selector 5.
    pub const L1: u16 = 5;
    /// PORT_LINK_STATE (USB 3; the link state goes in wIndex bits 11:8).
    pub const LINK_STATE: u16 = 5;
    /// PORT_POWER.
    pub const POWER: u16 = 8;
    /// PORT_LOW_SPEED (never used).
    pub const LOW_SPEED: u16 = 9;
    /// C_PORT_CONNECTION.
    pub const C_CONNECTION: u16 = 16;
    /// C_PORT_ENABLE.
    pub const C_ENABLE: u16 = 17;
    /// C_PORT_SUSPEND.
    pub const C_SUSPEND: u16 = 18;
    /// C_PORT_OVER_CURRENT.
    pub const C_OVER_CURRENT: u16 = 19;
    /// C_PORT_RESET.
    pub const C_RESET: u16 = 20;
    /// PORT_TEST.
    pub const TEST: u16 = 21;
    /// PORT_INDICATOR.
    pub const INDICATOR: u16 = 22;
    /// C_PORT_L1 (USB 2) / PORT_U1_TIMEOUT (USB 3).
    pub const C_L1: u16 = 23;
    /// PORT_U1_TIMEOUT (USB 3).
    pub const U1_TIMEOUT: u16 = 23;
    /// PORT_U2_TIMEOUT (USB 3).
    pub const U2_TIMEOUT: u16 = 24;
    /// C_PORT_LINK_STATE (USB 3).
    pub const C_LINK_STATE: u16 = 25;
    /// C_PORT_CONFIG_ERROR (USB 3).
    pub const C_CONFIG_ERROR: u16 = 26;
    /// PORT_REMOTE_WAKE_MASK (USB 3).
    pub const REMOTE_WAKE_MASK: u16 = 27;
    /// BH_PORT_RESET (USB 3 warm reset).
    pub const BH_PORT_RESET: u16 = 28;
    /// C_BH_PORT_RESET (USB 3).
    pub const C_BH_PORT_RESET: u16 = 29;
    /// FORCE_LINKPM_ACCEPT (USB 3).
    pub const FORCE_LINKPM_ACCEPT: u16 = 30;
}

/// USB 3 port link states in `wPortStatus` bits 8:5 (`USB_SS_PORT_LS_*`,
/// already shifted).
pub mod link_state {
    /// U0.
    pub const U0: u16 = 0x0000;
    /// U1.
    pub const U1: u16 = 0x0020;
    /// U2.
    pub const U2: u16 = 0x0040;
    /// U3.
    pub const U3: u16 = 0x0060;
    /// SS.Disabled.
    pub const SS_DISABLED: u16 = 0x0080;
    /// Rx.Detect.
    pub const RX_DETECT: u16 = 0x00a0;
    /// SS.Inactive.
    pub const SS_INACTIVE: u16 = 0x00c0;
    /// Polling.
    pub const POLLING: u16 = 0x00e0;
    /// Recovery.
    pub const RECOVERY: u16 = 0x0100;
    /// Hot Reset.
    pub const HOT_RESET: u16 = 0x0120;
    /// Compliance Mode.
    pub const COMP_MOD: u16 = 0x0140;
    /// Loopback.
    pub const LOOPBACK: u16 = 0x0160;
    /// Mask (`USB_PORT_STAT_LINK_STATE`).
    pub const MASK: u16 = 0x01e0;
}

/// wPortStatus bits (`USB_PORT_STAT_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct PortStatus(pub u16);

impl PortStatus {
    /// `USB_PORT_STAT_CONNECTION`.
    pub const CONNECTION: u16 = 0x0001;
    /// `USB_PORT_STAT_ENABLE`.
    pub const ENABLE: u16 = 0x0002;
    /// `USB_PORT_STAT_SUSPEND` (USB 2).
    pub const SUSPEND: u16 = 0x0004;
    /// `USB_PORT_STAT_OVERCURRENT`.
    pub const OVERCURRENT: u16 = 0x0008;
    /// `USB_PORT_STAT_RESET`.
    pub const RESET: u16 = 0x0010;
    /// `USB_PORT_STAT_L1` (USB 2).
    pub const L1: u16 = 0x0020;
    /// `USB_PORT_STAT_POWER` (USB 2).
    pub const POWER: u16 = 0x0100;
    /// `USB_PORT_STAT_LOW_SPEED` (USB 2).
    pub const LOW_SPEED: u16 = 0x0200;
    /// `USB_PORT_STAT_HIGH_SPEED` (USB 2).
    pub const HIGH_SPEED: u16 = 0x0400;
    /// `USB_PORT_STAT_TEST` (USB 2).
    pub const TEST: u16 = 0x0800;
    /// `USB_PORT_STAT_INDICATOR` (USB 2).
    pub const INDICATOR: u16 = 0x1000;
    /// `USB_SS_PORT_STAT_POWER` (USB 3).
    pub const SS_POWER: u16 = 0x0200;
    /// `USB_SS_PORT_STAT_SPEED` mask (USB 3).
    pub const SS_SPEED: u16 = 0x1c00;

    /// Connected.
    #[inline]
    #[must_use]
    pub const fn connected(self) -> bool {
        self.0 & Self::CONNECTION != 0
    }
    /// Enabled.
    #[inline]
    #[must_use]
    pub const fn enabled(self) -> bool {
        self.0 & Self::ENABLE != 0
    }
    /// Reset in progress.
    #[inline]
    #[must_use]
    pub const fn in_reset(self) -> bool {
        self.0 & Self::RESET != 0
    }
    /// Over-current.
    #[inline]
    #[must_use]
    pub const fn overcurrent(self) -> bool {
        self.0 & Self::OVERCURRENT != 0
    }
    /// Powered (`usb_port_is_power_on`: the USB 2 or the USB 3 bit).
    #[inline]
    #[must_use]
    pub const fn powered(self, superspeed_hub: bool) -> bool {
        if superspeed_hub {
            self.0 & Self::SS_POWER != 0
        } else {
            self.0 & Self::POWER != 0
        }
    }
    /// USB 3 link state (`USB_PORT_STAT_LINK_STATE`).
    #[inline]
    #[must_use]
    pub const fn link_state(self) -> u16 {
        self.0 & link_state::MASK
    }
    /// The speed a connected device runs at (`hub_port_wait_reset`:
    /// SuperSpeed on a USB 3 hub, else the HIGH/LOW bits, else full).
    #[inline]
    #[must_use]
    pub const fn speed(self, superspeed_hub: bool) -> super::ch9::Speed {
        use super::ch9::Speed;
        if superspeed_hub {
            Speed::Super
        } else if self.0 & Self::HIGH_SPEED != 0 {
            Speed::High
        } else if self.0 & Self::LOW_SPEED != 0 {
            Speed::Low
        } else {
            Speed::Full
        }
    }
    /// Is a USB 3 port in SS.Inactive or Compliance Mode, where only a warm
    /// reset recovers it (`hub_port_warm_reset_required`)?
    #[inline]
    #[must_use]
    pub const fn warm_reset_required(self, superspeed_hub: bool) -> bool {
        superspeed_hub
            && matches!(
                self.link_state(),
                link_state::SS_INACTIVE | link_state::COMP_MOD
            )
    }
}

/// wPortChange bits (`USB_PORT_STAT_C_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct PortChange(pub u16);

impl PortChange {
    /// `USB_PORT_STAT_C_CONNECTION`.
    pub const CONNECTION: u16 = 0x0001;
    /// `USB_PORT_STAT_C_ENABLE`.
    pub const ENABLE: u16 = 0x0002;
    /// `USB_PORT_STAT_C_SUSPEND`.
    pub const SUSPEND: u16 = 0x0004;
    /// `USB_PORT_STAT_C_OVERCURRENT`.
    pub const OVERCURRENT: u16 = 0x0008;
    /// `USB_PORT_STAT_C_RESET`.
    pub const RESET: u16 = 0x0010;
    /// `USB_PORT_STAT_C_L1` (USB 2) / `USB_PORT_STAT_C_BH_RESET` (USB 3).
    pub const L1: u16 = 0x0020;
    /// `USB_PORT_STAT_C_BH_RESET` (USB 3).
    pub const BH_RESET: u16 = 0x0020;
    /// `USB_PORT_STAT_C_LINK_STATE` (USB 3).
    pub const LINK_STATE: u16 = 0x0040;
    /// `USB_PORT_STAT_C_CONFIG_ERROR` (USB 3).
    pub const CONFIG_ERROR: u16 = 0x0080;

    /// Any of `mask` set?
    #[inline]
    #[must_use]
    pub const fn any(self, mask: u16) -> bool {
        self.0 & mask != 0
    }
}

/// wHubStatus / wHubChange (`HUB_STATUS_*`, `HUB_CHANGE_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct HubStatus {
    /// wHubStatus.
    pub status: u16,
    /// wHubChange.
    pub change: u16,
}

impl HubStatus {
    /// `HUB_STATUS_LOCAL_POWER`: local power source lost.
    pub const LOCAL_POWER: u16 = 0x0001;
    /// `HUB_STATUS_OVERCURRENT`.
    pub const OVERCURRENT: u16 = 0x0002;
    /// `HUB_CHANGE_LOCAL_POWER`.
    pub const C_LOCAL_POWER: u16 = 0x0001;
    /// `HUB_CHANGE_OVERCURRENT`.
    pub const C_OVERCURRENT: u16 = 0x0002;

    /// Decode the 4-byte GET_STATUS(hub) reply.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < 4 {
            return None;
        }
        Some(Self {
            status: b.u16_at(0),
            change: b.u16_at(2),
        })
    }
    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; 4] {
        let s = self.status.to_le_bytes();
        let c = self.change.to_le_bytes();
        [s[0], s[1], c[0], c[1]]
    }
}

/// Decode the 4-byte GET_STATUS(port) reply (`usb_hub_port_status`).
#[must_use]
pub fn parse_port_status<B: ByteSource + ?Sized>(b: &B) -> Option<(PortStatus, PortChange)> {
    if b.len() < 4 {
        return None;
    }
    Some((PortStatus(b.u16_at(0)), PortChange(b.u16_at(2))))
}

/// Encode a GET_STATUS(port) reply.
#[must_use]
pub fn port_status_bytes(status: PortStatus, change: PortChange) -> [u8; 4] {
    let s = status.0.to_le_bytes();
    let c = change.0.to_le_bytes();
    [s[0], s[1], c[0], c[1]]
}

/// wHubCharacteristics (`HUB_CHAR_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct HubCharacteristics(pub u16);

impl HubCharacteristics {
    /// Logical power switching mode mask (`HUB_CHAR_LPSM`).
    pub const LPSM: u16 = 0x0003;
    /// Ganged power switching (`HUB_CHAR_COMMON_LPSM`).
    pub const COMMON_LPSM: u16 = 0x0000;
    /// Per-port power switching (`HUB_CHAR_INDV_PORT_LPSM`).
    pub const INDV_PORT_LPSM: u16 = 0x0001;
    /// No power switching (`HUB_CHAR_NO_LPSM`).
    pub const NO_LPSM: u16 = 0x0002;
    /// Compound device (`HUB_CHAR_COMPOUND`).
    pub const COMPOUND: u16 = 0x0004;
    /// Over-current protection mode mask (`HUB_CHAR_OCPM`).
    pub const OCPM: u16 = 0x0018;
    /// Global over-current (`HUB_CHAR_COMMON_OCPM`).
    pub const COMMON_OCPM: u16 = 0x0000;
    /// Per-port over-current (`HUB_CHAR_INDV_PORT_OCPM`).
    pub const INDV_PORT_OCPM: u16 = 0x0008;
    /// No over-current protection (`HUB_CHAR_NO_OCPM`).
    pub const NO_OCPM: u16 = 0x0010;
    /// TT think time mask (`HUB_CHAR_TTTT`).
    pub const TTTT: u16 = 0x0060;
    /// Port indicators (`HUB_CHAR_PORTIND`).
    pub const PORTIND: u16 = 0x0080;

    /// Does the hub switch port power (`hub_is_port_power_switchable`:
    /// LPSM is neither NO_LPSM nor the reserved 3)?
    #[inline]
    #[must_use]
    pub const fn port_power_switchable(self) -> bool {
        self.0 & Self::LPSM < Self::NO_LPSM
    }
    /// TT think time in nanoseconds (`hub_configure`: 8/16/24/32 FS bit
    /// times at 666 ns per 8 bits).
    #[inline]
    #[must_use]
    pub const fn tt_think_time_ns(self) -> u16 {
        match self.0 & Self::TTTT {
            0x00 => 666,
            0x20 => 666 * 2,
            0x40 => 666 * 3,
            _ => 666 * 4,
        }
    }
    /// Per-port indicators.
    #[inline]
    #[must_use]
    pub const fn has_indicators(self) -> bool {
        self.0 & Self::PORTIND != 0
    }
}

/// Hub protocol in `bDeviceProtocol` (`USB_HUB_PR_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HubProtocol {
    /// Full speed hub, or high speed without a TT (`USB_HUB_PR_FS` / `HS_NO_TT`, 0).
    FullSpeedOrNoTt,
    /// High speed with a single TT (1).
    SingleTt,
    /// High speed with a TT per port (2).
    MultiTt,
    /// SuperSpeed hub (3).
    SuperSpeed,
    /// Unrecognised.
    Other(u8),
}

impl HubProtocol {
    /// From `bDeviceProtocol`.
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v {
            0 => Self::FullSpeedOrNoTt,
            1 => Self::SingleTt,
            2 => Self::MultiTt,
            3 => Self::SuperSpeed,
            v => Self::Other(v),
        }
    }
}

/// The hub descriptor, USB 2 or SuperSpeed form (`struct usb_hub_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct HubDescriptor {
    /// bNbrPorts.
    pub num_ports: u8,
    /// wHubCharacteristics.
    pub characteristics: HubCharacteristics,
    /// bPwrOn2PwrGood, 2 ms units.
    pub power_on_to_power_good: u8,
    /// bHubContrCurrent, mA.
    pub hub_controller_current: u8,
    /// USB 2: DeviceRemovable bitmap (bit `n` is port `n`, bit 0 reserved),
    /// up to 32 ports; USB 3: the 16-bit DeviceRemovable.
    pub device_removable: u32,
    /// USB 3 only: bHubHdrDecLat, 0.1 µs units.
    pub hub_hdr_dec_lat: u8,
    /// USB 3 only: wHubDelay, ns.
    pub hub_delay: u16,
    /// Parsed from the SuperSpeed form.
    pub superspeed: bool,
}

impl HubDescriptor {
    /// `USB_DT_HUB_NONVAR_SIZE`: bytes before the variable bitmaps.
    pub const NONVAR_SIZE: usize = 7;
    /// `USB_DT_SS_HUB_SIZE`.
    pub const SS_SIZE: usize = 12;
    /// `USB_MAXCHILDREN`.
    pub const MAX_CHILDREN: u8 = 31;
    /// `USB_SS_MAXPORTS`.
    pub const SS_MAX_PORTS: u8 = 15;

    /// Parse the reply to GET_DESCRIPTOR(HUB) of `rc` bytes, per
    /// `get_hub_descriptor`: a SuperSpeed hub must return exactly 12 bytes
    /// (`bDescriptorType == SS_HUB`); a USB 2 hub at least
    /// `NONVAR_SIZE + 2` and enough for its DeviceRemovable bytes
    /// (`-EMSGSIZE` otherwise).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B, rc: usize) -> Option<Self> {
        let rc = rc.min(b.len());
        if rc < 2 {
            return None;
        }
        let ty = b.u8_at(1);
        if ty == descriptor::SS_HUB {
            if rc < Self::SS_SIZE {
                return None;
            }
            return Some(Self {
                num_ports: b.u8_at(2),
                characteristics: HubCharacteristics(b.u16_at(3)),
                power_on_to_power_good: b.u8_at(5),
                hub_controller_current: b.u8_at(6),
                hub_hdr_dec_lat: b.u8_at(7),
                hub_delay: b.u16_at(8),
                device_removable: u32::from(b.u16_at(10)),
                superspeed: true,
            });
        }
        if ty != descriptor::HUB || rc < Self::NONVAR_SIZE + 2 {
            return None;
        }
        let ports = b.u8_at(2);
        let bitmap_bytes = usize::from(ports) / 8 + 1;
        if rc < Self::NONVAR_SIZE + bitmap_bytes {
            return None;
        }
        let mut removable = 0u32;
        for i in 0..bitmap_bytes.min(4) {
            removable |= u32::from(b.u8_at(Self::NONVAR_SIZE + i)) << (8 * i);
        }
        Some(Self {
            num_ports: ports,
            characteristics: HubCharacteristics(b.u16_at(3)),
            power_on_to_power_good: b.u8_at(5),
            hub_controller_current: b.u8_at(6),
            device_removable: removable,
            hub_hdr_dec_lat: 0,
            hub_delay: 0,
            superspeed: false,
        })
    }

    /// Encode into `out` (a model's reply); returns the length. USB 2 form:
    /// `NONVAR_SIZE + 2 * bitmap_bytes` with PortPwrCtrlMask all ones, as
    /// `xhci_usb2_hub_descriptor` builds it.
    pub fn encode(&self, out: &mut [u8]) -> usize {
        if self.superspeed {
            if out.len() < Self::SS_SIZE {
                return 0;
            }
            out[0] = Self::SS_SIZE as u8;
            out[1] = descriptor::SS_HUB;
            out[2] = self.num_ports;
            out[3..5].copy_from_slice(&self.characteristics.0.to_le_bytes());
            out[5] = self.power_on_to_power_good;
            out[6] = self.hub_controller_current;
            out[7] = self.hub_hdr_dec_lat;
            out[8..10].copy_from_slice(&self.hub_delay.to_le_bytes());
            out[10..12].copy_from_slice(&(self.device_removable as u16).to_le_bytes());
            return Self::SS_SIZE;
        }
        let bitmap_bytes = usize::from(self.num_ports) / 8 + 1;
        let len = Self::NONVAR_SIZE + 2 * bitmap_bytes;
        if out.len() < len {
            return 0;
        }
        out[0] = len as u8;
        out[1] = descriptor::HUB;
        out[2] = self.num_ports;
        out[3..5].copy_from_slice(&self.characteristics.0.to_le_bytes());
        out[5] = self.power_on_to_power_good;
        out[6] = self.hub_controller_current;
        for i in 0..bitmap_bytes {
            out[Self::NONVAR_SIZE + i] = if i < 4 {
                (self.device_removable >> (8 * i)) as u8
            } else {
                0
            };
            out[Self::NONVAR_SIZE + bitmap_bytes + i] = 0xff;
        }
        len
    }

    /// Is port `port1` (1-based) non-removable (`DeviceRemovable` bit set)?
    #[inline]
    #[must_use]
    pub const fn port_non_removable(&self, port1: u8) -> bool {
        port1 < 32 && self.device_removable & (1 << port1) != 0
    }

    /// Power-on to power-good in milliseconds (`hub_power_on_good_delay`:
    /// `bPwrOn2PwrGood * 2`, at least 100 ms for a non-root hub).
    #[inline]
    #[must_use]
    pub const fn power_on_good_delay_ms(&self, root_hub: bool) -> u32 {
        let d = self.power_on_to_power_good as u32 * 2;
        if root_hub || d > 100 { d } else { 100 }
    }
}

// Requests, as hub.c issues them.

/// GET_DESCRIPTOR(HUB or SS_HUB) (`get_hub_descriptor`).
#[must_use]
pub const fn get_hub_descriptor(superspeed: bool, length: u16) -> SetupPacket {
    let dtype = if superspeed {
        descriptor::SS_HUB
    } else {
        descriptor::HUB
    };
    SetupPacket::new(
        DIR_IN | RT_HUB,
        request::GET_DESCRIPTOR,
        (dtype as u16) << 8,
        0,
        length,
    )
}
/// GET_STATUS(hub) (`get_hub_status`): 4 bytes.
#[must_use]
pub const fn get_hub_status() -> SetupPacket {
    SetupPacket::new(DIR_IN | RT_HUB, request::GET_STATUS, 0, 0, 4)
}
/// GET_STATUS(port) (`get_port_status`): `length` is 4, or 8 for the
/// extended status (`HUB_EXT_PORT_STATUS`).
#[must_use]
pub const fn get_port_status(port1: u8, status_type: u16, length: u16) -> SetupPacket {
    SetupPacket::new(
        DIR_IN | RT_PORT,
        request::GET_STATUS,
        status_type,
        port1 as u16,
        length,
    )
}
/// SET_FEATURE(port) (`set_port_feature`).
#[must_use]
pub const fn set_port_feature(port1: u8, feature: u16) -> SetupPacket {
    SetupPacket::new(RT_PORT, request::SET_FEATURE, feature, port1 as u16, 0)
}
/// SET_FEATURE(PORT_LINK_STATE) with the link state in wIndex bits 11:8
/// (`hub_set_port_link_state`: `port1 | (link_status << 3)`; the
/// `USB_SS_PORT_LS_*` value is already shifted by 5).
#[must_use]
pub const fn set_port_link_state(port1: u8, link_state: u16) -> SetupPacket {
    SetupPacket::new(
        RT_PORT,
        request::SET_FEATURE,
        port_feature::LINK_STATE,
        port1 as u16 | (link_state << 3),
        0,
    )
}
/// CLEAR_FEATURE(port) (`usb_clear_port_feature`).
#[must_use]
pub const fn clear_port_feature(port1: u8, feature: u16) -> SetupPacket {
    SetupPacket::new(RT_PORT, request::CLEAR_FEATURE, feature, port1 as u16, 0)
}
/// CLEAR_FEATURE(hub) (`clear_hub_feature`).
#[must_use]
pub const fn clear_hub_feature(feature: u16) -> SetupPacket {
    SetupPacket::new(RT_HUB, request::CLEAR_FEATURE, feature, 0, 0)
}
/// SET_HUB_DEPTH (`hub_activate`: `hdev->level - 1`).
#[must_use]
pub const fn set_hub_depth(depth: u16) -> SetupPacket {
    SetupPacket::new(RT_HUB, hub_request::SET_HUB_DEPTH, depth, 0, 0)
}
/// CLEAR_TT_BUFFER (`hub_clear_tt_buffer`): `devinfo` is
/// `(ep_num) | (dev_addr << 4) | (ep_type << 11) | (dir_in << 15)`,
/// `tt` the TT port (1 for a single-TT hub).
#[must_use]
pub const fn clear_tt_buffer(devinfo: u16, tt: u16) -> SetupPacket {
    SetupPacket::new(RT_PORT, hub_request::CLEAR_TT_BUFFER, devinfo, tt, 0)
}
/// The `devinfo` word of CLEAR_TT_BUFFER (USB 2.0 11.24.2.3, Linux
/// `usb_hub_clear_tt_buffer`).
#[must_use]
pub const fn tt_devinfo(ep_num: u8, dev_addr: u8, ep_type: u8, dir_in: bool) -> u16 {
    (ep_num as u16 & 0xf)
        | ((dev_addr as u16 & 0x7f) << 4)
        | ((ep_type as u16 & 0x3) << 11)
        | ((dir_in as u16) << 15)
}

/// The status-change bitmap a hub's interrupt endpoint delivers
/// (`hub_irq`: bit 0 is the hub, bit `n` port `n`), little-endian over
/// `(ports + 1 + 7) / 8` bytes.
#[must_use]
pub fn change_bitmap<B: ByteSource + ?Sized>(b: &B, actual_len: usize) -> u64 {
    let mut bits = 0u64;
    for i in 0..actual_len.min(b.len()).min(8) {
        bits |= u64::from(b.u8_at(i)) << (i * 8);
    }
    bits
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn descriptors_both_forms() {
        let d = HubDescriptor {
            num_ports: 4,
            characteristics: HubCharacteristics(
                HubCharacteristics::INDV_PORT_LPSM | HubCharacteristics::INDV_PORT_OCPM,
            ),
            power_on_to_power_good: 10,
            hub_controller_current: 0,
            device_removable: 0b0_0100,
            hub_hdr_dec_lat: 0,
            hub_delay: 0,
            superspeed: false,
        };
        let mut buf = [0u8; 32];
        let n = d.encode(&mut buf);
        assert_eq!(n, 9);
        assert_eq!(buf[8], 0xff);
        assert_eq!(HubDescriptor::parse(&buf[..n], n), Some(d));
        assert!(d.port_non_removable(2) && !d.port_non_removable(1));
        assert_eq!(d.power_on_good_delay_ms(true), 20);
        assert_eq!(d.power_on_good_delay_ms(false), 100);
        assert!(d.characteristics.port_power_switchable());
        assert!(!HubCharacteristics(HubCharacteristics::NO_LPSM).port_power_switchable());
        assert_eq!(HubCharacteristics(0x40).tt_think_time_ns(), 666 * 3);
        // A read too short for the bitmap is -EMSGSIZE.
        assert_eq!(HubDescriptor::parse(&buf[..8], 8), None);
        let ss = HubDescriptor {
            superspeed: true,
            hub_hdr_dec_lat: 2,
            hub_delay: 300,
            device_removable: 0b10,
            ..d
        };
        let n = ss.encode(&mut buf);
        assert_eq!(n, 12);
        assert_eq!(HubDescriptor::parse(&buf[..n], n), Some(ss));
        assert_eq!(HubDescriptor::parse(&buf[..n], 11), None);
    }

    #[test]
    fn status_and_requests() {
        let (s, c) = parse_port_status(&[0x03u8, 0x05, 0x01, 0x00]).unwrap();
        assert!(s.connected() && s.enabled());
        assert_eq!(s.speed(false), super::super::ch9::Speed::High);
        assert!(s.powered(false));
        assert!(c.any(PortChange::CONNECTION));
        assert_eq!(port_status_bytes(s, c), [0x03, 0x05, 0x01, 0x00]);
        let ss = PortStatus(PortStatus::CONNECTION | link_state::SS_INACTIVE);
        assert!(ss.warm_reset_required(true));
        assert!(!ss.warm_reset_required(false));
        assert_eq!(ss.link_state(), link_state::SS_INACTIVE);
        assert_eq!(
            set_port_feature(3, port_feature::RESET).to_bytes(),
            [0x23, 0x03, 4, 0, 3, 0, 0, 0]
        );
        assert_eq!(
            clear_port_feature(2, port_feature::C_CONNECTION).to_bytes(),
            [0x23, 0x01, 16, 0, 2, 0, 0, 0]
        );
        assert_eq!(
            get_hub_descriptor(true, 12).to_bytes(),
            [0xa0, 0x06, 0, 0x2a, 0, 0, 12, 0]
        );
        assert_eq!(
            get_port_status(1, 0, 4).to_bytes(),
            [0xa3, 0x00, 0, 0, 1, 0, 4, 0]
        );
        assert_eq!(
            set_port_link_state(2, link_state::U3).index,
            2 | (0x60 << 3)
        );
        assert_eq!(set_hub_depth(1).request, 12);
        assert_eq!(
            tt_devinfo(1, 5, 2, true),
            1 | (5 << 4) | (2 << 11) | (1 << 15)
        );
        assert_eq!(change_bitmap(&[0x05u8, 0x01], 2), 0x105);
        assert_eq!(
            HubStatus::parse(&[1u8, 0, 2, 0]).unwrap(),
            HubStatus {
                status: 1,
                change: 2
            }
        );
        assert_eq!(HubProtocol::from_raw(2), HubProtocol::MultiTt);
    }

    proptest! {
        #[test]
        fn hub_descriptor_roundtrip(ports in 1u8..=31, chars: u16, pg: u8, cur: u8, rem: u32, ss: bool, lat: u8, delay: u16) {
            let d = HubDescriptor {
                num_ports: if ss { ports.min(15) } else { ports },
                characteristics: HubCharacteristics(chars),
                power_on_to_power_good: pg,
                hub_controller_current: cur,
                device_removable: if ss { rem & 0xffff } else { rem & ((1u64 << (usize::from(ports) / 8 * 8 + 8)) - 1) as u32 },
                hub_hdr_dec_lat: if ss { lat } else { 0 },
                hub_delay: if ss { delay } else { 0 },
                superspeed: ss,
            };
            let mut buf = [0u8; 32];
            let n = d.encode(&mut buf);
            prop_assert!(n > 0);
            prop_assert_eq!(HubDescriptor::parse(&buf[..n], n), Some(d));
        }
    }
}
