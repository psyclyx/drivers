//! Port commands (Linux `ice_adminq_cmd.h` `struct ice_aqc_get_link_status*`,
//! `struct ice_aqc_set_event_mask`, `struct ice_aqc_set_mac_cfg`,
//! `struct ice_aqc_manage_mac_read*`; `ice_common.c` `ice_aq_get_link_info()`,
//! `ice_get_link_status_datalen()`, `ice_aq_set_event_mask()`,
//! `ice_aq_set_mac_cfg()`, `ice_aq_manage_mac_read()`; `ice_main.c`
//! `ice_init_link_events()`, `ice_handle_link_event()`).

use hw::ByteSource;

use crate::wire::aq::opc;
use libie::Desc;

/// `ICE_AQC_LS_DATA_SIZE_V1`: link status data before the E830.
pub const LS_DATA_V1: usize = 32;
/// `ICE_AQC_LS_DATA_SIZE_V2`: with the link partner's data (E830).
pub const LS_DATA_V2: usize = 56;
/// `ICE_AQ_LSE_ENA`.
pub const LSE_ENA: u16 = 0x3;
/// `ICE_AQ_LSE_DIS`.
pub const LSE_DIS: u16 = 0x2;
/// `ICE_AQ_LSE_IS_ENABLED` (response).
pub const LSE_IS_ENABLED: u16 = 0x1;
/// `ICE_AQ_SET_MAC_FRAME_SIZE_MAX`.
pub const MAX_FRAME_SIZE: u16 = 9728;

/// `ICE_AQ_LINK_EVENT_*`: the link events firmware may raise.
pub mod event {
    /// Link up or down.
    pub const UPDOWN: u16 = 1 << 1;
    /// Media not available.
    pub const MEDIA_NA: u16 = 1 << 2;
    /// Link fault.
    pub const LINK_FAULT: u16 = 1 << 3;
    /// PHY temperature alarm.
    pub const PHY_TEMP_ALARM: u16 = 1 << 4;
    /// Excessive errors.
    pub const EXCESSIVE_ERRORS: u16 = 1 << 5;
    /// Signal detect.
    pub const SIGNAL_DETECT: u16 = 1 << 6;
    /// Autonegotiation completed.
    pub const AN_COMPLETED: u16 = 1 << 7;
    /// Module qualification failed.
    pub const MODULE_QUAL_FAIL: u16 = 1 << 8;
    /// Port Tx suspended.
    pub const PORT_TX_SUSPENDED: u16 = 1 << 9;
    /// PHY firmware load failed.
    pub const PHY_FW_LOAD_FAIL: u16 = 1 << 12;
}

/// `ice_init_link_events()`'s mask: everything masked but link up/down,
/// media, module qualification and PHY firmware failures.
pub const LINK_EVENT_MASK: u16 =
    !(event::UPDOWN | event::MEDIA_NA | event::MODULE_QUAL_FAIL | event::PHY_FW_LOAD_FAIL);

/// The Get Link Status (`0x0607`) command (`ice_aq_get_link_info()`):
/// `lse` enables (or disables) link status events.
#[must_use]
pub const fn get_link_status(lport: u8, lse: bool) -> Desc {
    Desc::direct(opc::GET_LINK_STATUS)
        .with_p8(0, lport)
        .with_p16(2, if lse { LSE_ENA } else { LSE_DIS })
}

/// The Set Event Mask (`0x0613`) command.
#[must_use]
pub const fn set_event_mask(lport: u8, mask: u16) -> Desc {
    Desc::direct(opc::SET_EVENT_MASK)
        .with_p8(0, lport)
        .with_p16(8, mask)
}

/// The Set MAC Configuration (`0x0603`) command with only the frame size
/// (`ice_aq_set_mac_cfg()` without `ice_fill_tx_timer_and_fc_thresh()`).
#[must_use]
pub const fn set_mac_cfg(max_frame: u16) -> Desc {
    Desc::direct(opc::SET_MAC_CFG).with_p16(0, max_frame)
}

/// Link speeds (`ICE_AQ_LINK_SPEED_*`): the E800 runs 10M to 200G.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Speed {
    /// 10 Mb/s.
    M10,
    /// 100 Mb/s.
    M100,
    /// 1 Gb/s.
    G1,
    /// 2.5 Gb/s.
    G2_5,
    /// 5 Gb/s.
    G5,
    /// 10 Gb/s.
    G10,
    /// 20 Gb/s.
    G20,
    /// 25 Gb/s.
    G25,
    /// 40 Gb/s.
    G40,
    /// 50 Gb/s.
    G50,
    /// 100 Gb/s.
    G100,
    /// 200 Gb/s.
    G200,
}

impl Speed {
    /// From `link_speed`: the lowest set bit of the 12 defined
    /// (`ICE_AQ_LINK_SPEED_UNKNOWN` and nothing set are `None`).
    #[must_use]
    pub const fn from_bits(bits: u16) -> Option<Self> {
        let b = bits & 0x0FFF;
        if b == 0 {
            return None;
        }
        Some(match b.trailing_zeros() {
            0 => Self::M10,
            1 => Self::M100,
            2 => Self::G1,
            3 => Self::G2_5,
            4 => Self::G5,
            5 => Self::G10,
            6 => Self::G20,
            7 => Self::G25,
            8 => Self::G40,
            9 => Self::G50,
            10 => Self::G100,
            _ => Self::G200,
        })
    }
    /// The `link_speed` bit.
    #[must_use]
    pub const fn bit(self) -> u16 {
        1 << self as u16
    }
    /// Megabits per second.
    #[must_use]
    pub const fn mbps(self) -> u32 {
        match self {
            Self::M10 => 10,
            Self::M100 => 100,
            Self::G1 => 1_000,
            Self::G2_5 => 2_500,
            Self::G5 => 5_000,
            Self::G10 => 10_000,
            Self::G20 => 20_000,
            Self::G25 => 25_000,
            Self::G40 => 40_000,
            Self::G50 => 50_000,
            Self::G100 => 100_000,
            Self::G200 => 200_000,
        }
    }
}

/// `ICE_AQ_LINK_UP`.
pub const LINK_UP: u8 = 1 << 0;
/// `ICE_AQ_MEDIA_AVAILABLE`.
pub const MEDIA_AVAILABLE: u8 = 1 << 6;
/// `ICE_AQ_AN_COMPLETED`.
pub const AN_COMPLETED: u8 = 1 << 0;
/// `ICE_AQ_LINK_PAUSE_TX`.
pub const PAUSE_TX: u8 = 1 << 5;
/// `ICE_AQ_LINK_PAUSE_RX`.
pub const PAUSE_RX: u8 = 1 << 6;

/// `struct ice_aqc_get_link_status_data` (and the link status event).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LinkStatus {
    /// `topo_media_conflict`.
    pub topo_media_conflict: u8,
    /// `link_cfg_err`.
    pub link_cfg_err: u8,
    /// `link_info` (`ICE_AQ_LINK_UP`, `ICE_AQ_MEDIA_AVAILABLE`, ..).
    pub link_info: u8,
    /// `an_info` (`ICE_AQ_AN_COMPLETED`, pause, ..).
    pub an_info: u8,
    /// `ext_info`.
    pub ext_info: u8,
    /// Largest frame the MAC accepts.
    pub max_frame_size: u16,
    /// FEC and pacing (`cfg`).
    pub cfg: u8,
    /// `ICE_AQ_LINK_SPEED_*`.
    pub link_speed: u16,
    /// PHY type, low word.
    pub phy_type_low: u64,
    /// PHY type, high word.
    pub phy_type_high: u64,
}

impl LinkStatus {
    /// Decode (version 1 layout; version 2 only appends).
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(s: &S) -> Self {
        if s.len() < LS_DATA_V1 {
            return Self::default();
        }
        Self {
            topo_media_conflict: s.u8_at(0),
            link_cfg_err: s.u8_at(1),
            link_info: s.u8_at(2),
            an_info: s.u8_at(3),
            ext_info: s.u8_at(4),
            max_frame_size: s.u16_at(6),
            cfg: s.u8_at(8),
            link_speed: s.u16_at(10),
            phy_type_low: s.u64_at(16),
            phy_type_high: s.u64_at(24),
        }
    }
    /// The 32 version-1 bytes (models).
    #[must_use]
    pub fn encode(&self) -> [u8; LS_DATA_V1] {
        let mut b = [0u8; LS_DATA_V1];
        b[0] = self.topo_media_conflict;
        b[1] = self.link_cfg_err;
        b[2] = self.link_info;
        b[3] = self.an_info;
        b[4] = self.ext_info;
        b[6..8].copy_from_slice(&self.max_frame_size.to_le_bytes());
        b[8] = self.cfg;
        b[10..12].copy_from_slice(&self.link_speed.to_le_bytes());
        b[16..24].copy_from_slice(&self.phy_type_low.to_le_bytes());
        b[24..32].copy_from_slice(&self.phy_type_high.to_le_bytes());
        b
    }
    /// `link_info & ICE_AQ_LINK_UP`.
    #[must_use]
    pub const fn up(&self) -> bool {
        self.link_info & LINK_UP != 0
    }
    /// The speed, when up.
    #[must_use]
    pub const fn speed(&self) -> Option<Speed> {
        if self.up() {
            Speed::from_bits(self.link_speed)
        } else {
            None
        }
    }
    /// The flow control firmware resolved (`ice_aq_get_link_info()`):
    /// `(tx_pause, rx_pause)`.
    #[must_use]
    pub const fn pause(&self) -> (bool, bool) {
        (self.an_info & PAUSE_TX != 0, self.an_info & PAUSE_RX != 0)
    }
}

/// Bytes of one Manage MAC Read response entry.
pub const MAC_READ_ENTRY: usize = 8;
/// `ICE_AQC_MAN_MAC_LAN_ADDR_VALID`.
pub const MAN_MAC_LAN_ADDR_VALID: u16 = 1 << 4;
/// `ICE_AQC_MAN_MAC_ADDR_TYPE_LAN`.
pub const MAC_ADDR_TYPE_LAN: u8 = 0;

/// The Manage MAC Read (`0x0107`) command.
#[must_use]
pub const fn manage_mac_read() -> Desc {
    Desc::direct(opc::MANAGE_MAC_READ)
}

/// `ice_aq_manage_mac_read()`: the LAN address from a completion and its
/// buffer (`num_addr` entries of `struct ice_aqc_manage_mac_read_resp`).
/// `None` if `LAN_ADDR_VALID` is clear or no LAN entry is present.
#[must_use]
pub fn lan_mac<S: ByteSource + ?Sized>(d: &Desc, buf: &S) -> Option<[u8; 6]> {
    if d.p16(0) & MAN_MAC_LAN_ADDR_VALID == 0 {
        return None;
    }
    let n = usize::from(d.p8(4)).min(buf.len() / MAC_READ_ENTRY);
    (0..n)
        .map(|i| i * MAC_READ_ENTRY)
        .find(|&o| buf.u8_at(o + 1) == MAC_ADDR_TYPE_LAN)
        .map(|o| buf.array_at(o + 2))
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn link_event_mask_is_linuxs() {
        assert_eq!(LINK_EVENT_MASK, 0xEEF9);
        let d = set_event_mask(1, LINK_EVENT_MASK);
        assert_eq!((d.p8(0), d.p16(8)), (1, 0xEEF9));
    }

    #[test]
    fn lan_address_is_found() {
        let d = manage_mac_read()
            .with_p16(0, MAN_MAC_LAN_ADDR_VALID)
            .with_p8(4, 2);
        let mut b = [0u8; 16];
        b[1] = 1; // WoL first
        b[9] = MAC_ADDR_TYPE_LAN;
        b[10..16].copy_from_slice(&[0, 1, 2, 3, 4, 5]);
        assert_eq!(lan_mac(&d, &b[..]), Some([0, 1, 2, 3, 4, 5]));
        assert_eq!(lan_mac(&manage_mac_read(), &b[..]), None);
    }

    proptest! {
        #[test]
        fn status_roundtrips(b in proptest::array::uniform8(any::<u8>()), mf: u16, sp: u16, lo: u64, hi: u64) {
            let s = LinkStatus { topo_media_conflict: b[0], link_cfg_err: b[1], link_info: b[2], an_info: b[3],
                ext_info: b[4], max_frame_size: mf, cfg: b[5], link_speed: sp, phy_type_low: lo, phy_type_high: hi };
            prop_assert_eq!(LinkStatus::read(&s.encode()[..]), s);
        }

        #[test]
        fn speeds_roundtrip(i in 0u16..12) {
            let s = Speed::from_bits(1 << i).unwrap();
            prop_assert_eq!(s.bit(), 1 << i);
        }
    }
}
