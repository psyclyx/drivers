//! Scans (`mvm/scan.c`, `fw/api/scan.h`): the firmware visits the channels
//! on its own, sends the probe request it was given and hands up every
//! beacon and answer. The layouts are those of `SCAN_REQ_UMAC` version 7
//! (`IWL_UCODE_TLV_API_ADAPTIVE_DWELL`) and the first version of
//! `SCAN_CFG_CMD`.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`config`] | `iwl_mvm_config_scan()`, `iwl_mvm_fill_scan_config_v1()` |
//! | [`request`] | `iwl_mvm_scan_umac()`, `iwl_mvm_scan_umac_dwell()`, `iwl_mvm_scan_umac_flags()`, `iwl_scan_build_ssids()` |
//! | [`Probe`] | `iwl_mvm_build_scan_probe()` and the elements mac80211 puts in it (`ieee80211_build_preq_ies()`) |
//! | [`Complete`] | `iwl_mvm_rx_umac_scan_complete_notif()` |

use super::cmd::{Writer, word};

/// `IWL_SCAN_DWELL_ACTIVE`, `_PASSIVE`, `_FRAGMENTED`, `_EXTENDED`.
const DWELL: [u8; 4] = [10, 110, 44, 90];
/// `IWL_SCAN_PRIORITY_EXT_6`.
const PRIORITY: u32 = 6;
/// `PROBE_OPTION_MAX`: the names one scan asks for.
pub const SSIDS: usize = 20;
/// `SCAN_OFFLOAD_PROBE_REQ_SIZE`.
pub const PROBE: usize = 512;
/// The largest request: the head, a channel list and the tail.
pub const REQUEST: usize = HEAD + 8 * 64 + TAIL;
/// `IWL_SCAN_REQ_UMAC_SIZE_V7`, without the channels.
const HEAD: usize = 48;
/// `sizeof(struct iwl_scan_req_umac_tail_v1)`.
const TAIL: usize = 12 + PROBE_REQ + SSIDS * 34;
/// `sizeof(struct iwl_scan_probe_req_v1)`.
const PROBE_REQ: usize = 16 + PROBE;

/// Whether the station has an access point to come back to between
/// channels (`iwl_mvm_get_scan_type()`: unassociated, or "wild").
const fn timing(associated: bool) -> (u32, u32) {
    // max_out_time, suspend_time
    if associated { (120, 30) } else { (0, 0) }
}

/// `SCAN_CFG_CMD` (`struct iwl_scan_config_v1`) for a device with `tx` and
/// `rx` antennas whose auxiliary station is `aux`. `channels` are the
/// device's; the list has the length the firmware file asks for
/// (`n_scan_channels`, at most 64). Returns the bytes and how many count.
#[must_use]
pub fn config(
    tx: u8,
    rx: u8,
    mac: [u8; 6],
    aux: u8,
    associated: bool,
    channels: &[u8],
    n_scan_channels: usize,
) -> ([u8; 100], usize) {
    // ACTIVATE, ALLOW_CHUB_REQS, SET_TX_CHAINS, SET_RX_CHAINS,
    // SET_AUX_STA_ID, SET_ALL_TIMES, SET_CHANNEL_FLAGS, SET_LEGACY_RATES,
    // SET_MAC_ADDR, CLEAR_FRAGMENTED.
    const FLAGS: u32 = 1 << 0
        | 1 << 3
        | 1 << 8
        | 1 << 9
        | 1 << 10
        | 1 << 11
        | 1 << 13
        | 1 << 14
        | 1 << 15
        | 1 << 17;
    // SCAN_CONFIG_RATE_*: every legacy rate, for the filter and the
    // probes (SCAN_CONFIG_SUPPORTED_RATE).
    const RATES: u32 = 0xfff;
    // IWL_CHANNEL_FLAG_EBS, _ACCURATE_EBS, _EBS_ADD, _PRE_SCAN_PASSIVE2ACTIVE.
    const CHANNEL_FLAGS: u8 = 0xf;
    let (out, suspend) = timing(associated);
    let n = n_scan_channels.min(64);
    let count = channels.len().min(n);
    let head = Writer::<36>::default()
        .u32(FLAGS | ((count as u32) << 26))
        .u32(u32::from(tx))
        .u32(u32::from(rx))
        .u32(RATES | (RATES << 16))
        .u32(out)
        .u32(suspend)
        .bytes(&DWELL)
        .bytes(&mac)
        .u8(aux)
        .u8(CHANNEL_FLAGS)
        .done();
    let mut b = [0u8; 100];
    b[..36].copy_from_slice(&head);
    b[36..36 + count].copy_from_slice(&channels[..count]);
    (b, 36 + n)
}

/// The probe request the firmware sends, and where its parts are.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Probe {
    buf: [u8; PROBE],
    /// Offset and length: the head, the 2.4 GHz elements, the 5 GHz
    /// elements, the common ones.
    parts: [(u16, u16); 4],
}

/// The HT capabilities of this device on 20 MHz channels, as an element's
/// body (`iwl_init_ht_hw_capab()`): one or two receive streams.
#[must_use]
pub fn ht_capabilities(tx: u8, rx: u8) -> [u8; 26] {
    const LDPC: u16 = 1 << 0;
    const SM_PS_OFF: u16 = 3 << 2;
    const SGI_20: u16 = 1 << 5;
    const TX_STBC: u16 = 1 << 7;
    const RX_STBC_1: u16 = 1 << 8;
    const DSSS_CCK_40: u16 = 1 << 12;
    let mut cap = LDPC | SM_PS_OFF | SGI_20 | RX_STBC_1 | DSSS_CCK_40;
    if tx.count_ones() > 1 {
        cap |= TX_STBC;
    }
    let two = rx.count_ones() > 1;
    let mut b = [0u8; 26];
    b[..2].copy_from_slice(&cap.to_le_bytes());
    // IEEE80211_HT_MAX_AMPDU_64K, IEEE80211_HT_MPDU_DENSITY_4.
    b[2] = 3 | (5 << 2);
    b[3] = 0xff;
    b[4] = if two { 0xff } else { 0 };
    // rx_highest: 72 Mbit/s a stream; IEEE80211_HT_MCS_TX_DEFINED.
    b[13..15].copy_from_slice(&(if two { 144u16 } else { 72 }).to_le_bytes());
    b[15] = 1;
    b
}

/// Appends elements; `false` once something did not fit.
struct Elements<'a> {
    b: &'a mut [u8],
    at: usize,
    ok: bool,
}

impl Elements<'_> {
    fn raw(&mut self, v: &[u8]) {
        if let Some(d) = self.b.get_mut(self.at..self.at + v.len()) {
            d.copy_from_slice(v);
            self.at += v.len();
        } else {
            self.ok = false;
        }
    }
    fn element(&mut self, id: u8, body: &[u8]) {
        self.raw(&[id, body.len() as u8]);
        self.raw(body);
    }
}

impl Probe {
    /// A probe request from `mac` with the elements `extra` after ours
    /// (whole elements, without rates and HT capabilities: those depend on
    /// the band and are added here, `ht` from [`ht_capabilities`]). `None`
    /// when it is longer than the firmware takes.
    #[must_use]
    pub fn new(mac: [u8; 6], ht: Option<&[u8; 26]>, extra: &[u8]) -> Option<Self> {
        const SSID: u8 = 0;
        const RATES: u8 = 1;
        const DS: u8 = 3;
        const EXT_RATES: u8 = 50;
        const HT: u8 = 45;
        let mut buf = [0u8; PROBE];
        buf[0] = 0x40;
        buf[4..10].fill(0xff);
        buf[10..16].copy_from_slice(&mac);
        buf[16..22].fill(0xff);
        let mut e = Elements {
            b: &mut buf,
            at: 24,
            ok: true,
        };
        // "FW inserts SSID".
        e.element(SSID, &[]);
        let head = (0, e.at as u16);
        let start = e.at;
        e.element(RATES, &[2, 4, 11, 22, 12, 18, 24, 36]);
        e.element(EXT_RATES, &[48, 72, 96, 108]);
        // "Add a placeholder for DS Parameter Set element".
        e.element(DS, &[0]);
        if let Some(ht) = ht {
            e.element(HT, ht);
        }
        let low = (start as u16, (e.at - start) as u16);
        let start = e.at;
        e.element(RATES, &[12, 18, 24, 36, 48, 72, 96, 108]);
        if let Some(ht) = ht {
            e.element(HT, ht);
        }
        let high = (start as u16, (e.at - start) as u16);
        let start = e.at;
        e.raw(extra);
        // iwl_mvm_add_tpc_report_ie(): "tx power will be inserted by the FW".
        e.element(221, &[0x00, 0x50, 0xf2, 8, 0, 0, 0]);
        let common = (start as u16, (e.at - start) as u16);
        let ok = e.ok;
        ok.then_some(Self {
            buf,
            parts: [head, low, high, common],
        })
    }

    fn encode(&self, out: &mut [u8]) {
        for (d, (o, n)) in out.as_chunks_mut::<4>().0.iter_mut().zip(self.parts) {
            d[..2].copy_from_slice(&o.to_le_bytes());
            d[2..].copy_from_slice(&n.to_le_bytes());
        }
        if let Some(d) = out.get_mut(16..PROBE_REQ) {
            d.copy_from_slice(&self.buf);
        }
    }
}

/// A scan to ask for.
#[derive(Debug, Clone, Copy)]
pub struct Scan<'a> {
    /// The scan's number (`uid`).
    pub uid: u32,
    /// The channels, by number.
    pub channels: &'a [u8],
    /// The names to ask for; an empty one asks everybody, and none at all
    /// only listens.
    pub ssids: &'a [&'a [u8]],
    /// The probe request.
    pub probe: &'a Probe,
    /// The station is associated.
    pub associated: bool,
    /// Let the firmware skip channels where it hears nothing at all
    /// ("energy based scan", `iwl_mvm_scan_use_ebs()`).
    pub ebs: bool,
}

/// `SCAN_REQ_UMAC` into `out`; `None` when the channels are more than the
/// firmware's list (`n_scan_channels`) or `out` is too short.
#[must_use]
pub fn request(s: &Scan<'_>, n_scan_channels: usize, out: &mut [u8]) -> Option<usize> {
    const GEN_PASS_ALL: u16 = 1 << 2;
    const GEN_PASSIVE: u16 = 1 << 3;
    const GEN_PRE_CONNECT: u16 = 1 << 4;
    const GEN_ADAPTIVE_DWELL: u16 = 1 << 13;
    // IWL_SCAN_CHANNEL_FLAG_EBS, _EBS_ACCURATE, _CACHE_ADD.
    const EBS: u8 = 7;
    // IWL_SCAN_ADWELL_MAX_BUDGET_{DIRECTED,FULL}_SCAN, and the access
    // points expected on a channel: IWL_SCAN_ADWELL_DEFAULT_LB_N_APS,
    // _N_APS_SOCIAL.
    const BUDGET: (u16, u16) = (100, 300);
    const APS: [u8; 2] = [2, 10];
    let n = n_scan_channels.min(64);
    let size = HEAD + 8 * n + TAIL;
    if s.channels.len() > n {
        return None;
    }
    let out = out.get_mut(..size)?;
    out.fill(0);
    let directed = s.ssids.first().is_some_and(|n| !n.is_empty());
    let mut flags = GEN_PASS_ALL | GEN_ADAPTIVE_DWELL;
    match s.ssids.len() {
        0 => flags |= GEN_PASSIVE,
        1 if directed => flags |= GEN_PRE_CONNECT,
        _ => {}
    }
    let (max_out, suspend) = timing(s.associated);
    let head = Writer::<HEAD>::default()
        .u32(0)
        .u32(s.uid)
        .u32(PRIORITY)
        .u16(flags)
        .u8(0)
        // scan_start_mac_id: our one interface.
        .u8(0)
        .bytes(&DWELL[..3])
        .bytes(&APS)
        .u8(0)
        .u16(if directed { BUDGET.0 } else { BUDGET.1 })
        .u32(max_out)
        .u32(0)
        .u32(suspend)
        .u32(0)
        .u32(PRIORITY)
        .u8(if s.ebs { EBS } else { 0 })
        .u8(s.channels.len() as u8)
        .u16(0)
        .done();
    out[..HEAD].copy_from_slice(&head);
    // iwl_scan_build_ssids(): the names from the last to the first.
    let names = s.ssids.len().min(SSIDS);
    let bitmap = if names == 0 { 0 } else { (1u32 << names) - 1 };
    for (i, c) in s.channels.iter().enumerate() {
        let e = Writer::<8>::default().u32(bitmap).u8(*c).u8(1).u16(0);
        out[HEAD + 8 * i..][..8].copy_from_slice(&e.done());
    }
    let tail = &mut out[HEAD + 8 * n..];
    // iwl_mvm_fill_scan_sched_params(): one round.
    tail[2] = 1;
    s.probe.encode(&mut tail[12..12 + PROBE_REQ]);
    for (d, name) in tail[12 + PROBE_REQ..]
        .as_chunks_mut::<34>()
        .0
        .iter_mut()
        .zip(s.ssids.iter().rev())
    {
        let name = name.get(..32).unwrap_or(name);
        d[1] = name.len() as u8;
        d[2..2 + name.len()].copy_from_slice(name);
    }
    Some(size)
}

/// `struct iwl_umac_scan_abort`.
#[must_use]
pub fn abort(uid: u32) -> [u8; 8] {
    Writer::default().u32(uid).u32(0).done()
}

/// `struct iwl_umac_scan_complete`: a scan is over.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Complete {
    /// Which.
    pub uid: u32,
    /// `IWL_SCAN_OFFLOAD_ABORTED`: it was stopped.
    pub aborted: bool,
    /// The energy based part did not work
    /// (`ebs_status != IWL_SCAN_EBS_SUCCESS` and it was tried): the next
    /// scan goes without (`last_ebs_successful`).
    pub ebs_failed: bool,
}

impl Complete {
    /// Decode.
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        const ABORTED: u8 = 2;
        // IWL_SCAN_EBS_SUCCESS, IWL_SCAN_EBS_INACTIVE.
        const EBS_FINE: [u8; 2] = [0, 3];
        Some(Self {
            uid: word(b, 0)?,
            aborted: *b.get(6)? == ABORTED,
            ebs_failed: !EBS_FINE.contains(b.get(7)?),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mvm::cmd::half;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    /// The elements of `b`, each whole.
    fn elements(mut b: &[u8]) -> Vec<u8> {
        let mut v = Vec::new();
        while let [id, n, rest @ ..] = b {
            v.push(*id);
            b = &rest[usize::from(*n)..];
        }
        assert_eq!(b, [0u8; 0]);
        v
    }

    #[test]
    fn a_probe_is_whole_elements_in_four_parts() {
        let ht = ht_capabilities(3, 3);
        let p = Probe::new([2; 6], Some(&ht), &[127, 1, 4]).unwrap();
        let part = |i: usize| {
            let (o, n) = p.parts[i];
            &p.buf[usize::from(o)..usize::from(o + n)]
        };
        assert_eq!(part(0).len(), 26);
        assert_eq!(elements(part(1)), [1, 50, 3, 45]);
        assert_eq!(elements(part(2)), [1, 45]);
        assert_eq!(elements(part(3)), [127, 221]);
        assert!(Probe::new([2; 6], None, &[0; 500]).is_none());
    }

    #[test]
    fn a_request_names_what_it_looks_for() {
        let p = Probe::new([2; 6], None, &[]).unwrap();
        let mut s = Scan {
            uid: 1,
            channels: &[1, 36],
            ssids: &[b"one", b""],
            probe: &p,
            associated: false,
            ebs: true,
        };
        let mut b = vec![0xAA; 2048];
        let n = request(&s, 52, &mut b).unwrap();
        assert_eq!(n, 48 + 52 * 8 + 12 + 528 + 680);
        // Two names, the last first.
        let names = &b[n - 680..n];
        assert_eq!(names[1], 0);
        assert_eq!(&names[34..39], b"\x00\x03one");
        assert_eq!(word(&b, 48), Some(3));
        assert_eq!((b[52], b[60]), (1, 36));
        assert_eq!(half(&b, 12), Some(0x2004));
        // One name: for a connection; none: listening only.
        s.ssids = &[b"one"];
        request(&s, 52, &mut b).unwrap();
        assert_eq!(half(&b, 12), Some(0x2014));
        assert_eq!(half(&b, 22), Some(100));
        s.ssids = &[];
        request(&s, 52, &mut b).unwrap();
        assert_eq!(half(&b, 12), Some(0x200c));
        assert_eq!(word(&b, 48), Some(0));
        assert!(request(&s, 1, &mut b).is_none());
        assert!(request(&s, 52, &mut b[..100]).is_none());
    }

    #[test]
    fn the_configuration_has_the_firmwares_length() {
        let (b, n) = config(3, 3, [2; 6], 1, true, &[1, 6, 11], 52);
        assert_eq!(n, 88);
        assert_eq!(word(&b, 0).unwrap() >> 26, 3);
        assert_eq!((word(&b, 16), word(&b, 20)), (Some(120), Some(30)));
        assert_eq!(b[36..40], [1, 6, 11, 0]);
    }

    proptest! {
        #[test]
        fn no_request_panics(
            names in prop::collection::vec(prop::collection::vec(any::<u8>(), 0..40), 0..24),
            channels in prop::collection::vec(any::<u8>(), 0..70), room in 0usize..2100, n in 0usize..70,
        ) {
            let p = Probe::new([2; 6], None, &[]).unwrap();
            let ssids: Vec<&[u8]> = names.iter().map(Vec::as_slice).collect();
            let s = Scan { uid: 0, channels: &channels, ssids: &ssids, probe: &p, associated: true, ebs: false };
            let mut b = vec![0; room];
            if let Some(n) = request(&s, n, &mut b) {
                prop_assert!(n <= room);
            }
        }
    }
}
