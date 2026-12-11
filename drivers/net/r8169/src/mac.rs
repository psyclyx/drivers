//! MAC-level pure functions: the multicast hash (`rtl_set_rx_mode()` with
//! `eth_hw_addr_crc()` = `ether_crc()`), the receive-mode bits, the address
//! register words (`rtl_rar_set()`), and the link state decoded from
//! `PHYstatus`.

use crate::quirks::MacVersion;
use crate::regs::{PhyStatus, rxcfg};

/// `ether_crc(len, data)`: the CRC-32 Ethernet uses for its multicast
/// hash, `bitrev32(crc32_le(~0, data, len))` (`include/linux/crc32.h`):
/// the reflected CRC with no final inversion, bit-reversed so the hash bits
/// are the top ones.
#[must_use]
pub fn ether_crc(data: &[u8]) -> u32 {
    let mut crc = u32::MAX;
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xedb8_8320
            } else {
                crc >> 1
            };
        }
    }
    crc.reverse_bits()
}

/// The `MAR` bit of a multicast address: `eth_hw_addr_crc(ha) >> 26`
/// (`rtl_set_rx_mode()`), always below 64.
#[inline]
#[must_use]
pub fn mc_hash_bit(addr: &[u8; 6]) -> u32 {
    ether_crc(addr) >> 26
}

/// The `mc_filter[2]` words for a list of multicast addresses
/// (`rtl_set_rx_mode()`): bit `hash` of the 64-bit filter, with the two
/// dwords swapped and byte-reversed on everything after `VER_06`
/// ("`mc_filter[0] = swab32(mc_filter[1])`").
#[must_use]
pub fn mc_filter(addrs: &[[u8; 6]], ver: MacVersion) -> [u32; 2] {
    let mut f = [0u32; 2];
    for a in addrs {
        let bit = mc_hash_bit(a);
        f[(bit >> 5) as usize] |= 1 << (bit & 31);
    }
    if ver > MacVersion::V06 {
        f = [f[1].swap_bytes(), f[0].swap_bytes()];
    }
    f
}

/// Receive filtering request (`dev->flags` and the multicast list as
/// `rtl_set_rx_mode()` sees them).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxMode<'a> {
    /// `IFF_PROMISC`.
    pub promiscuous: bool,
    /// `IFF_MULTICAST` (the interface accepts multicast at all; on by default).
    pub multicast_enabled: bool,
    /// `IFF_ALLMULTI`.
    pub all_multicast: bool,
    /// The multicast addresses to accept.
    pub multicast: &'a [[u8; 6]],
}

impl Default for RxMode<'_> {
    fn default() -> Self {
        Self {
            promiscuous: false,
            multicast_enabled: true,
            all_multicast: false,
            multicast: &[],
        }
    }
}

/// What `rtl_set_rx_mode()` programs: the `RxConfig` accept bits (within
/// `RX_CONFIG_ACCEPT_OK_MASK`) and the two `MAR` words.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxFilter {
    /// Accept bits.
    pub rx_mode: u32,
    /// `MAR0`, `MAR4`.
    pub mc_filter: [u32; 2],
}

/// `rtl_set_rx_mode()` as a pure function. `VER_35` accepts all multicast
/// unconditionally (its hash filter is broken).
#[must_use]
pub fn rx_filter(mode: RxMode<'_>, ver: MacVersion) -> RxFilter {
    let mut rx_mode = rxcfg::ACCEPT_BROADCAST | rxcfg::ACCEPT_MY_PHYS | rxcfg::ACCEPT_MULTICAST;
    let mut mc = [u32::MAX; 2];
    if mode.promiscuous {
        rx_mode |= rxcfg::ACCEPT_ALL_PHYS;
    } else if !mode.multicast_enabled {
        rx_mode &= !rxcfg::ACCEPT_MULTICAST;
    } else if mode.all_multicast || ver == MacVersion::V35 {
        // accept all multicasts
    } else if mode.multicast.is_empty() {
        rx_mode &= !rxcfg::ACCEPT_MULTICAST;
    } else {
        mc = mc_filter(mode.multicast, ver);
    }
    RxFilter {
        rx_mode,
        mc_filter: mc,
    }
}

/// `rtl_rar_set()`'s register words: `MAC4 = le16(addr + 4)`, `MAC0 = le32(addr)`.
#[inline]
#[must_use]
pub const fn rar_words(addr: &[u8; 6]) -> (u32, u32) {
    (
        u32::from_le_bytes([addr[0], addr[1], addr[2], addr[3]]),
        u16::from_le_bytes([addr[4], addr[5]]) as u32,
    )
}

/// The address `rtl_read_mac_from_reg()` reads back from six byte registers,
/// from the two words [`rar_words`] produced.
#[inline]
#[must_use]
pub const fn mac_from_words(mac0: u32, mac4: u32) -> [u8; 6] {
    let lo = mac0.to_le_bytes();
    let hi = (mac4 as u16).to_le_bytes();
    [lo[0], lo[1], lo[2], lo[3], hi[0], hi[1]]
}

/// The ERI words `rtl_rar_exgmac_set()` writes on `VER_34`:
/// `(0xe0, le32(addr)), (0xe4, le16(addr+4)), (0xf0, le16(addr) << 16), (0xf4, le32(addr+2))`.
#[must_use]
pub const fn rar_exgmac_words(addr: &[u8; 6]) -> [(u16, u32); 4] {
    [
        (
            0xe0,
            u32::from_le_bytes([addr[0], addr[1], addr[2], addr[3]]),
        ),
        (0xe4, u16::from_le_bytes([addr[4], addr[5]]) as u32),
        (0xf0, (u16::from_le_bytes([addr[0], addr[1]]) as u32) << 16),
        (
            0xf4,
            u32::from_le_bytes([addr[2], addr[3], addr[4], addr[5]]),
        ),
    ]
}

/// `is_valid_ether_addr()`: not multicast (bit 0 of byte 0), not all zeros.
#[inline]
#[must_use]
pub const fn is_valid_ether_addr(a: &[u8; 6]) -> bool {
    a[0] & 1 == 0 && !(a[0] == 0 && a[1] == 0 && a[2] == 0 && a[3] == 0 && a[4] == 0 && a[5] == 0)
}

/// Link speed as the MAC reports it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Speed {
    /// 10 Mb/s.
    S10,
    /// 100 Mb/s.
    S100,
    /// 1000 Mb/s.
    S1000,
}

impl Speed {
    /// In megabits per second.
    #[must_use]
    pub const fn mbps(self) -> u32 {
        match self {
            Speed::S10 => 10,
            Speed::S100 => 100,
            Speed::S1000 => 1000,
        }
    }
}

/// Duplex.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Duplex {
    /// Half.
    #[default]
    Half,
    /// Full.
    Full,
}

/// The link as `PHYstatus` reports it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LinkStatus {
    /// `LinkStatus`.
    pub up: bool,
    /// Speed when up (`None` when no speed bit is set; 2.5 Gb/s and above
    /// are not visible in the 8-bit register).
    pub speed: Option<Speed>,
    /// `FullDup`.
    pub duplex: Duplex,
    /// `TxFlowCtrl`.
    pub tx_pause: bool,
    /// `RxFlowCtrl`.
    pub rx_pause: bool,
}

impl LinkStatus {
    /// Decode `PHYstatus`.
    #[must_use]
    pub fn decode(s: PhyStatus) -> Self {
        let speed = if s.is_set(PhyStatus::SPEED_1000F) {
            Some(Speed::S1000)
        } else if s.is_set(PhyStatus::SPEED_100) {
            Some(Speed::S100)
        } else if s.is_set(PhyStatus::SPEED_10) {
            Some(Speed::S10)
        } else {
            None
        };
        Self {
            up: s.is_set(PhyStatus::LINK_STATUS),
            speed,
            duplex: if s.is_set(PhyStatus::FULL_DUP) {
                Duplex::Full
            } else {
                Duplex::Half
            },
            tx_pause: s.is_set(PhyStatus::TX_FLOW_CTRL),
            rx_pause: s.is_set(PhyStatus::RX_FLOW_CTRL),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// The same CRC computed the other way round: the non-reflected
    /// register (polynomial `0x04c11db7`, MSB first) fed each data byte
    /// least significant bit first, which is what `bitrev32(crc32_le())` is.
    fn crc32_be_lsb_first(data: &[u8]) -> u32 {
        let mut crc = u32::MAX;
        for &b in data {
            for i in 0..8 {
                let top = crc >> 31;
                crc <<= 1;
                if top ^ u32::from((b >> i) & 1) != 0 {
                    crc ^= 0x04c1_1db7;
                }
            }
        }
        crc
    }

    #[test]
    fn known_vectors() {
        // CRC-32 (IEEE) of "123456789" is 0xcbf43926 after the final xor;
        // ether_crc is the bit reversal of the register before it.
        assert_eq!(ether_crc(b"123456789"), (!0xcbf4_3926u32).reverse_bits());
        // The IPv4 all-hosts group 01:00:5e:00:00:01: hash bit 31 (computed
        // independently from bitrev32(crc32_le(~0, addr)) >> 26).
        assert_eq!(mc_hash_bit(&[0x01, 0x00, 0x5e, 0x00, 0x00, 0x01]), 31);
        // The 802.3 example: the all-ones broadcast hashes to a fixed bit.
        assert_eq!(mc_hash_bit(&[0xff; 6]), ether_crc(&[0xff; 6]) >> 26);
        assert!(mc_hash_bit(&[0x01, 0x00, 0x5e, 0x00, 0x00, 0x01]) < 64);
    }

    #[test]
    fn rx_mode_follows_rtl_set_rx_mode() {
        let base = rxcfg::ACCEPT_BROADCAST | rxcfg::ACCEPT_MY_PHYS | rxcfg::ACCEPT_MULTICAST;
        let f = rx_filter(RxMode::default(), MacVersion::V46);
        assert_eq!(
            f.rx_mode,
            base & !rxcfg::ACCEPT_MULTICAST,
            "empty list: no multicast"
        );
        assert_eq!(f.mc_filter, [u32::MAX; 2]);
        let f = rx_filter(
            RxMode {
                promiscuous: true,
                ..RxMode::default()
            },
            MacVersion::V46,
        );
        assert_eq!(f.rx_mode, base | rxcfg::ACCEPT_ALL_PHYS);
        let f = rx_filter(
            RxMode {
                all_multicast: true,
                ..RxMode::default()
            },
            MacVersion::V46,
        );
        assert_eq!((f.rx_mode, f.mc_filter), (base, [u32::MAX; 2]));
        // VER_35 behaves as ALLMULTI.
        let addrs = [[0x01, 0x00, 0x5e, 0x00, 0x00, 0x01]];
        let f = rx_filter(
            RxMode {
                multicast: &addrs,
                ..RxMode::default()
            },
            MacVersion::V35,
        );
        assert_eq!(f.mc_filter, [u32::MAX; 2]);
        let f = rx_filter(
            RxMode {
                multicast_enabled: false,
                ..RxMode::default()
            },
            MacVersion::V46,
        );
        assert_eq!(f.rx_mode, base & !rxcfg::ACCEPT_MULTICAST);
        // One address sets exactly one bit; the 8168 swaps/reverses the words.
        let f6 = rx_filter(
            RxMode {
                multicast: &addrs,
                ..RxMode::default()
            },
            MacVersion::V06,
        );
        let f46 = rx_filter(
            RxMode {
                multicast: &addrs,
                ..RxMode::default()
            },
            MacVersion::V46,
        );
        assert_eq!(
            f6.mc_filter[0].count_ones() + f6.mc_filter[1].count_ones(),
            1
        );
        assert_eq!(
            f46.mc_filter,
            [f6.mc_filter[1].swap_bytes(), f6.mc_filter[0].swap_bytes()]
        );
    }

    #[test]
    fn address_words() {
        let a = [0x52, 0x54, 0x00, 0x12, 0x34, 0x56];
        let (lo, hi) = rar_words(&a);
        assert_eq!((lo, hi), (0x1200_5452, 0x5634));
        assert_eq!(mac_from_words(lo, hi), a);
        let w = rar_exgmac_words(&a);
        assert_eq!(w[0], (0xe0, 0x1200_5452));
        assert_eq!(w[1], (0xe4, 0x5634));
        assert_eq!(w[2], (0xf0, 0x5452_0000));
        assert_eq!(w[3], (0xf4, 0x5634_1200));
        assert!(is_valid_ether_addr(&a));
        assert!(!is_valid_ether_addr(&[0; 6]));
        assert!(!is_valid_ether_addr(&[1, 0, 0, 0, 0, 0]));
        let l = LinkStatus::decode(PhyStatus(0x13));
        assert_eq!(
            l,
            LinkStatus {
                up: true,
                speed: Some(Speed::S1000),
                duplex: Duplex::Full,
                tx_pause: false,
                rx_pause: false
            }
        );
        assert_eq!(LinkStatus::decode(PhyStatus(0x0a)).speed, Some(Speed::S100));
        assert!(!LinkStatus::decode(PhyStatus(0)).up);
        assert_eq!(Speed::S100.mbps(), 100);
    }

    proptest! {
        #[test]
        fn crc_matches_table(data in prop::collection::vec(any::<u8>(), 0..32)) {
            prop_assert_eq!(ether_crc(&data), crc32_be_lsb_first(&data));
        }
        #[test]
        fn hash_bit_in_range_and_words_roundtrip(a: [u8; 6]) {
            prop_assert!(mc_hash_bit(&a) < 64);
            let (lo, hi) = rar_words(&a);
            prop_assert_eq!(mac_from_words(lo, hi), a);
            let f = mc_filter(&[a], MacVersion::V06);
            prop_assert_eq!(f[0].count_ones() + f[1].count_ones(), 1);
        }
    }
}
