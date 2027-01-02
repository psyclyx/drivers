//! Received frames (`mvm/rx.c`, `fw/api/rx.h`): before 9000 the firmware
//! sends the radio's words about a transmission once
//! (`REPLY_RX_PHY_CMD`, [`Phy`]) and then each of its frames
//! (`REPLY_RX_MPDU_CMD`, [`open`]) with what became of its cipher.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Phy`] | `struct iwl_rx_phy_info`, `iwl_mvm_rx_rx_phy_cmd()`, `iwl_mvm_get_signal_strength()` |
//! | [`open`] | `iwl_mvm_rx_rx_mpdu()`, `iwl_mvm_set_mac80211_rx_flag()`, and mac80211's removal of the CCMP header and sum (`ieee80211_crypto_ccmp_decrypt()`) |
//! | [`BtNotice`] | `struct iwl_bt_coex_prof_old_notif`, `mvm/coex.c` |
//! | [`Beacon`] | `ieee80211_rx_mgmt_beacon()`, `ieee80211_bss_info_update()` |

use super::cmd::{half, word};
use super::rate::Coex;

/// What the radio says of a transmission.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Phy {
    /// The device's clock, us.
    pub device: u32,
    /// The access point's clock as this device follows it.
    pub tsf: u64,
    /// On 2.4 GHz.
    pub low_band: bool,
    /// The channel.
    pub channel: u8,
    /// The strength at antennas A and B in dBm, `None` where nothing was
    /// heard.
    pub signal: [Option<i8>; 2],
    /// `rate_n_flags`, for [`rate::speed`](super::rate::speed).
    pub rate: u32,
}

impl Phy {
    /// Bytes [`decode`](Self::decode) looks at.
    pub const SIZE: usize = 64;

    /// A `REPLY_RX_PHY_CMD` payload.
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        const BAND_24: u16 = 1 << 0;
        // non_cfg_phy[IWL_RX_INFO_ENERGY_ANT_ABC_IDX]: "the energy is the
        // negated dBm, 0 for none".
        let energy = word(b, 24 + 4)?;
        let one = |v: u32| match v as u8 {
            0 => None,
            e => Some(0i8.saturating_sub_unsigned(e)),
        };
        Some(Self {
            device: word(b, 4)?,
            tsf: u64::from(word(b, 8)?) | (u64::from(word(b, 12)?) << 32),
            low_band: half(b, 20)? & BAND_24 != 0,
            channel: half(b, 22)? as u8,
            signal: [one(energy), one(energy >> 8)],
            rate: word(b, 56)?,
        })
    }

    /// The stronger of the two (`max_energy`); -128 for none.
    #[must_use]
    pub fn strongest(&self) -> i8 {
        self.signal
            .iter()
            .flatten()
            .copied()
            .max()
            .unwrap_or(i8::MIN)
    }
}

/// Why a frame is not handed on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Flaw {
    /// Shorter than it says, or than its header.
    Length,
    /// Bad checksum, or the receive FIFO ran over.
    Checksum,
    /// Its CCMP sum is wrong ("Bad decryption results").
    Sum,
    /// It is protected and the firmware had no key for it, or not one of
    /// ours.
    NoKey,
}

/// A received frame, deciphered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame<'a> {
    /// The 802.11 frame without its CCMP header and sum. The Protected bit
    /// stays as it was sent.
    pub bytes: &'a [u8],
    /// The length of its 802.11 header.
    pub header: usize,
    /// For a deciphered frame: the key's id and the packet number.
    pub cipher: Option<(u8, u64)>,
    /// What the radio said of the transmission.
    pub phy: Phy,
}

/// `ieee80211_hdrlen()` for the types that are handed up: data and
/// management frames; 16 for block ack requests, the control frame the
/// firmware passes on.
#[must_use]
pub fn header_len(fc: u16) -> usize {
    const TODS_FROMDS: u16 = 0x300;
    const ORDER: u16 = 0x8000;
    match (fc >> 2) & 3 {
        0 if fc & ORDER != 0 => 28,
        0 => 24,
        1 => 16,
        _ => {
            let four = if fc & TODS_FROMDS == TODS_FROMDS {
                6
            } else {
                0
            };
            let qos = match (fc & 0x80 != 0, fc & ORDER != 0) {
                (false, _) => 0,
                (true, false) => 2,
                (true, true) => 6,
            };
            24 + four + qos
        }
    }
}

/// Take a `REPLY_RX_MPDU_CMD` payload apart, in place.
///
/// # Errors
///
/// The [`Flaw`] it is dropped for.
pub fn open(b: &mut [u8], phy: Phy) -> Result<Frame<'_>, Flaw> {
    const START: usize = 4;
    // enum iwl_rx_mpdu_res_status
    const CRC_OK: u32 = 1 << 0;
    const OVERRUN_OK: u32 = 1 << 1;
    const MIC_OK: u32 = 1 << 6;
    const SEC_ENC_MSK: u32 = 7 << 8;
    const SEC_CCM_ENC: u32 = 2 << 8;
    const PROTECTED: u16 = 0x4000;
    const CCMP_HEADER: usize = 8;
    const CCMP_SUM: usize = 8;
    let len = usize::from(half(b, 0).ok_or(Flaw::Length)?);
    let status = word(b, START + len).ok_or(Flaw::Length)?;
    if status & (CRC_OK | OVERRUN_OK) != CRC_OK | OVERRUN_OK {
        return Err(Flaw::Checksum);
    }
    let f = &mut b[START..START + len];
    let fc = half(f, 0).ok_or(Flaw::Length)?;
    let header = header_len(fc);
    if len < header {
        return Err(Flaw::Length);
    }
    if fc & PROTECTED == 0 {
        return Ok(Frame {
            bytes: f,
            header,
            cipher: None,
            phy,
        });
    }
    if status & SEC_ENC_MSK != SEC_CCM_ENC {
        return Err(Flaw::NoKey);
    }
    if status & MIC_OK == 0 {
        return Err(Flaw::Sum);
    }
    if len < header + CCMP_HEADER + CCMP_SUM {
        return Err(Flaw::Length);
    }
    let iv = &f[header..header + CCMP_HEADER];
    let pn = [iv[0], iv[1], iv[4], iv[5], iv[6], iv[7]]
        .iter()
        .rev()
        .fold(0u64, |n, b| (n << 8) | u64::from(*b));
    let id = iv[3] >> 6;
    // "Remove CCMP header and MIC".
    f.copy_within(..header, CCMP_HEADER);
    Ok(Frame {
        bytes: &f[CCMP_HEADER..len - CCMP_SUM],
        header,
        cipher: Some((id, pn)),
        phy,
    })
}

/// What a beacon says of the access point's time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Beacon {
    /// Its clock when it sent the beacon.
    pub tsf: u64,
    /// Beacons until the next one with group frames after it.
    pub dtim_count: u8,
    /// Every how many beacons that is.
    pub dtim_period: u8,
}

impl Beacon {
    /// Frame `f`, if it is a beacon of `bssid`.
    #[must_use]
    pub fn of(f: &[u8], bssid: &[u8; 6]) -> Option<Self> {
        const BEACON: u8 = 0x80;
        const TIM: u8 = 5;
        if *f.first()? != BEACON || f.get(16..22)? != bssid {
            return None;
        }
        let tsf = u64::from(word(f, 24)?) | (u64::from(word(f, 28)?) << 32);
        let mut e = f.get(36..)?;
        while let [id, n, rest @ ..] = e {
            let n = usize::from(*n);
            if *id == TIM && n >= 2 {
                return Some(Self {
                    tsf,
                    dtim_count: *rest.first()?,
                    // "if the period is 0 ... treat as 1".
                    dtim_period: (*rest.get(1)?).max(1),
                });
            }
            e = rest.get(n..)?;
        }
        None
    }
}

/// What Bluetooth does next to us (`struct iwl_bt_coex_prof_old_notif`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BtNotice {
    /// `primary_ch_lut`.
    pub primary: u32,
    /// `bt_activity_grading`.
    pub activity: u32,
    /// `ttc_status`.
    pub time_share: u8,
}

impl BtNotice {
    /// A `BT_PROFILE_NOTIFICATION` payload.
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        Some(Self {
            primary: word(b, 24)?,
            activity: word(b, 32)?,
            time_share: *b.get(36)?,
        })
    }

    /// What it leaves for a link on 2.4 GHz (`low_band`) or 5 GHz, where
    /// it is not in the way.
    #[must_use]
    pub const fn coex(&self, low_band: bool) -> Coex {
        // enum iwl_bt_activity_grading, enum iwl_bt_coex_lut_type
        const BT_HIGH_TRAFFIC: u32 = 3;
        const BT_COEX_LOOSE_LUT: u32 = 1;
        // LINK_QUAL_AGG_TIME_LIMIT_BT_ACT
        const SHORT: u16 = 1200;
        if !low_band {
            return Coex::FREE;
        }
        let busy = self.activity >= BT_HIGH_TRAFFIC;
        // Bluetooth and we take turns: no need to make room.
        let crowded = busy && self.time_share & 1 == 0;
        let loose = self.primary == BT_COEX_LOOSE_LUT;
        Coex {
            // iwl_mvm_bt_coex_is_mimo_allowed(): "In Loose, BT can Rx while
            // we Tx, so forbid MIMO to let BT Rx while we Tx".
            mimo: !crowded || !loose,
            // iwl_mvm_bt_coex_is_ant_avail(): the shared antenna (B) is
            // Bluetooth's while it is busy.
            antennas: if busy { 1 } else { 3 },
            // iwl_mvm_coex_agg_time_limit()
            time_limit: if crowded && !loose {
                SHORT
            } else {
                Coex::FREE.time_limit
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    fn mpdu(frame: &[u8], status: u32) -> Vec<u8> {
        let mut v = (frame.len() as u16).to_le_bytes().to_vec();
        v.extend([0, 0]);
        v.extend(frame);
        v.extend(status.to_le_bytes());
        v
    }

    #[test]
    fn a_protected_frame_loses_its_cipher() {
        let mut f = vec![0u8; 26];
        f[0] = 0x88;
        f[1] = 0x42;
        f[25] = 7;
        f.extend([6, 5, 0, 0x20 | 2 << 6, 4, 3, 2, 1]);
        f.extend(b"body");
        f.extend([0xee; 8]);
        let good = 3 | 1 << 6 | 2 << 8;
        let mut b = mpdu(&f, good);
        let r = open(&mut b, Phy::default()).unwrap();
        assert_eq!(r.cipher, Some((2, 0x0102_0304_0506)));
        assert_eq!(r.header, 26);
        assert_eq!(&r.bytes[26..], b"body");
        assert_eq!((r.bytes[0], r.bytes[25]), (0x88, 7));
        let flaw = |s| open(&mut mpdu(&f, s), Phy::default()).unwrap_err();
        assert_eq!(flaw(good & !(1 << 6)), Flaw::Sum);
        assert_eq!(flaw(3), Flaw::NoKey);
        assert_eq!(flaw(good & !1), Flaw::Checksum);
        // A CMAC tag on a frame that says Protected is no cipher of ours.
        assert_eq!(flaw(3 | 1 << 6 | 6 << 8), Flaw::NoKey);
    }

    #[test]
    fn the_radio_words_are_found() {
        let mut b = [0u8; 72];
        b[4] = 9;
        b[20] = 1;
        b[22] = 6;
        b[28] = 40;
        b[29] = 0;
        let p = Phy::decode(&b).unwrap();
        assert_eq!((p.device, p.channel, p.low_band), (9, 6, true));
        assert_eq!(p.signal, [Some(-40), None]);
        assert_eq!(p.strongest(), -40);
        assert_eq!(Phy::default().strongest(), -128);
    }

    #[test]
    fn a_beacon_tells_its_time() {
        let mut f = vec![0u8; 36];
        f[0] = 0x80;
        f[16..22].fill(2);
        f[24] = 5;
        f.extend([0, 1, b'x', 5, 4, 2, 3, 0, 0]);
        let want = Beacon {
            tsf: 5,
            dtim_count: 2,
            dtim_period: 3,
        };
        assert_eq!(Beacon::of(&f, &[2; 6]), Some(want));
        assert_eq!(Beacon::of(&f, &[3; 6]), None);
        assert_eq!(Beacon::of(&f[..41], &[2; 6]), None);
    }

    proptest! {
        #[test]
        fn no_packet_panics(mut b in prop::collection::vec(any::<u8>(), 0..120), good: bool) {
            let _ = Phy::decode(&b);
            let _ = Beacon::of(&b, &[0; 6]);
            let _ = BtNotice::decode(&b).map(|n| n.coex(true));
            if good && b.len() > 12 {
                let n = b.len();
                b[0] = (n - 8) as u8;
                b[1] = 0;
                b[n - 4..].copy_from_slice(&(3u32 | 1 << 6 | 2 << 8).to_le_bytes());
            }
            let all = b.len();
            if let Ok(f) = open(&mut b, Phy::default()) {
                prop_assert!(f.header <= f.bytes.len() && f.bytes.len() <= all);
            }
        }
    }
}
