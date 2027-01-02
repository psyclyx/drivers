//! The op mode's half of an 8000-family firmware, for
//! [`ModelConfig::ac8265`](crate::ModelConfig::ac8265): two images (one
//! that reads the device's memory out and calibrates the radio, one that
//! runs), the contexts, stations, keys and queues a host sets up, scans
//! over a few made-up networks, and frames to and from a test.
//!
//! It behaves by `fw/api/*.h` and refuses what a firmware would assert on:
//! a command of another size, a station without its context, a frame on a
//! queue no station owns, a packet number used twice. Every refusal is in
//! [`Stats::violations`](crate::Stats::violations).

use std::collections::HashMap;

use iwlwifi::wire::cmd::{CmdId, Seq, group, op};
use iwlwifi::wire::tlv::Part;
use sim::Ctx;

use crate::IwlModel;

/// A network in the air.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Network {
    /// Its channel.
    pub channel: u8,
    /// How strong it is heard, dBm.
    pub signal: i8,
    /// The beacon it sends.
    pub beacon: Vec<u8>,
}

impl Network {
    /// An open network.
    #[must_use]
    pub fn new(bssid: [u8; 6], ssid: &[u8], channel: u8, signal: i8) -> Self {
        let mut b = vec![0x80, 0, 0, 0];
        b.extend([0xff; 6]);
        b.extend(bssid);
        b.extend(bssid);
        b.extend([0, 0]);
        b.extend(1_000_000u64.to_le_bytes());
        b.extend([100, 0, 1, 0]);
        b.extend([0, ssid.len() as u8]);
        b.extend(ssid);
        b.extend([1, 8, 0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c]);
        b.extend([3, 1, channel]);
        b.extend([5, 4, 0, 2, 0, 0]);
        Self {
            channel,
            signal,
            beacon: b,
        }
    }
}

/// What the op mode's firmware knows from the start.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OpMode {
    /// The sections of the initialization image.
    pub init: Vec<(Part, u32, Vec<u8>)>,
    /// The device's memory, by section.
    pub nvm: Vec<(u16, Vec<u8>)>,
    /// What is in the air.
    pub networks: Vec<Network>,
    /// Scans do not end by themselves.
    pub endless_scans: bool,
}

impl OpMode {
    /// A device with address `mac`, both bands and two antennas.
    #[must_use]
    pub fn new(mac: [u8; 6]) -> Self {
        let mut sw = vec![0u8; 64];
        sw[..4].copy_from_slice(&0x0a1du32.to_le_bytes());
        sw[6] = 1;
        // Longer than one 2 KiB piece.
        let mut regulatory = vec![0u8; 0xb00];
        for i in 0..51 {
            regulatory[2 * i..2 * i + 2].copy_from_slice(&0x0f0fu16.to_le_bytes());
        }
        regulatory[2 * 0x4c7] = 7;
        let mut address = vec![0u8; 16];
        address[2..8].copy_from_slice(&mac);
        let mut sku = vec![0u8; 16];
        sku[..4].copy_from_slice(&0x3310_2140u32.to_le_bytes());
        sku[4] = 0x0f;
        Self {
            init: Vec::new(),
            nvm: vec![
                (1, sw),
                (3, regulatory),
                (10, vec![0; 16]),
                (11, address),
                (12, sku),
            ],
            networks: Vec::new(),
            endless_scans: false,
        }
    }
}

/// A station the host added.
#[derive(Debug, Clone, Default)]
struct Station {
    queues: u32,
    table: Option<[u32; 16]>,
    color: u8,
}

/// The firmware's state, gone with a reset.
#[derive(Debug, Default)]
pub(crate) struct Brain {
    /// The image that runs is the initialization one.
    pub(crate) init: bool,
    scan_configured: bool,
    scanning: Option<u32>,
    interface: bool,
    associated: bool,
    channel: Option<u8>,
    bound: bool,
    stations: HashMap<u8, Station>,
    keys: HashMap<u8, [u8; 16]>,
    group_management: bool,
    pn: Option<u64>,
    event: Option<u32>,
    events: u32,
    calibration: Vec<Vec<u8>>,
    /// Frames are not acknowledged.
    deaf: bool,
    /// Beacons that say nothing new stay in the firmware.
    filters: bool,
}

fn word(p: &[u8], o: usize) -> u32 {
    p.get(o..o + 4)
        .map_or(0, |b| u32::from_le_bytes(b.try_into().unwrap()))
}

/// What the initialization image measured, as `CALIB_RES_NOTIF_PHY_DB`.
fn measured() -> Vec<Vec<u8>> {
    let entry = |ty: u16, data: &[u8]| {
        let mut v = ty.to_le_bytes().to_vec();
        v.extend((data.len() as u16).to_le_bytes());
        v.extend(data);
        v
    };
    let long: Vec<u8> = (0..700u32).map(|i| (i * 7) as u8).collect();
    let mut v = vec![entry(1, &[1, 2, 3, 4, 5, 6, 7, 8]), entry(2, &long)];
    for (ty, groups) in [(4u16, 7u16), (5, 9)] {
        for g in 0..groups {
            let mut d = g.to_le_bytes().to_vec();
            d.extend(&long[..40 + usize::from(g)]);
            v.push(entry(ty, &d));
        }
    }
    v
}

/// The sizes of `fw/api/*.h` for the commands of the legacy group; `None`
/// for one the host has no business with.
fn size_of(opcode: u8) -> Option<usize> {
    const SIZES: [(u8, usize); 22] = [
        (0x08, 36),  // struct iwl_phy_context_cmd_v1
        (0x17, 64),  // struct iwl_mvm_add_sta_key_cmd_v1
        (0x18, 48),  // struct iwl_mvm_add_sta_cmd (v10)
        (0x19, 4),   // struct iwl_mvm_rm_sta_cmd
        (0x1e, 8),   // struct iwl_tx_path_flush_cmd_v1
        (0x1f, 68),  // struct iwl_mvm_mgmt_mcast_key_cmd_v1
        (0x28, 148), // struct iwl_mac_ctx_cmd
        (0x29, 36),  // struct iwl_time_event_cmd
        (0x2b, 24),  // struct iwl_binding_cmd_v1
        (0x2c, 64),  // struct iwl_time_quota_cmd
        (0x4e, 88),  // struct iwl_lq_cmd
        (0x6a, 12),  // struct iwl_phy_cfg_cmd_v1
        (0x77, 4),   // struct iwl_device_power_cmd
        (0x88, 8),   // struct iwl_nvm_access_cmd
        (0x98, 4),   // struct iwl_tx_ant_cfg_cmd
        (0x9b, 8),   // struct iwl_bt_coex_cmd
        (0x9c, 4),   // struct iwl_statistics_cmd
        (0xa9, 40),  // struct iwl_mac_power_cmd_v1
        (0xc8, 28),  // struct iwl_mcc_update_cmd
        (0xd1, 92),  // struct iwl_sf_cfg_cmd
        (0xd2, 44),  // struct iwl_beacon_filter_cmd_v3
        (0xee, 32),  // struct iwl_ltr_config_cmd
    ];
    SIZES.iter().find(|s| s.0 == opcode).map(|s| s.1)
}

impl IwlModel {
    fn wrong(&mut self, what: &'static str) {
        self.stats.violations.push(what);
    }

    /// Frames from the host are acknowledged, or not.
    pub fn set_deaf(&mut self, deaf: bool) {
        self.brain.deaf = deaf;
    }

    /// A station is there and is told its keys: how many are installed.
    #[must_use]
    pub fn keys(&self) -> usize {
        self.brain.keys.len() + usize::from(self.brain.group_management)
    }

    /// The stations the firmware has.
    #[must_use]
    pub fn stations(&self) -> Vec<u8> {
        let mut v: Vec<u8> = self.brain.stations.keys().copied().collect();
        v.sort_unstable();
        v
    }

    /// The channel is held for an exchange with an access point.
    #[must_use]
    pub const fn protected(&self) -> bool {
        self.brain.event.is_some()
    }

    /// Beacons that say nothing new stay in the firmware.
    #[must_use]
    pub const fn filters(&self) -> bool {
        self.brain.filters
    }

    /// The firmware counts us associated.
    #[must_use]
    pub const fn associated(&self) -> bool {
        self.brain.associated
    }

    /// A frame is in the air: the two packets the firmware sends for it.
    /// `deciphered` is for a protected one the hardware had the key for.
    pub fn receive(
        &mut self,
        cx: &mut Ctx,
        channel: u8,
        signal: i8,
        frame: &[u8],
        deciphered: bool,
    ) {
        let now = (cx.now().as_nanos() / 1000) as u32;
        let mut phy = vec![0u8; 72];
        phy[1] = 8;
        phy[4..8].copy_from_slice(&now.to_le_bytes());
        phy[8..16].copy_from_slice(&u64::from(now).to_le_bytes());
        phy[20] = u8::from(channel <= 14);
        phy[22] = channel;
        phy[28] = signal.unsigned_abs();
        phy[29] = signal.unsigned_abs() + 3;
        // 6 Mbit/s on antenna A.
        phy[56..60].copy_from_slice(&0x400du32.to_le_bytes());
        self.notify(cx, 0xc0, group::LEGACY, &phy);
        let mut m = (frame.len() as u16).to_le_bytes().to_vec();
        m.extend([0, 0]);
        m.extend(frame);
        let status = 3 | if deciphered {
            1 << 6 | 2 << 8 | 1 << 11
        } else {
            0
        };
        m.extend(u32::to_le_bytes(status));
        self.notify(cx, op::REPLY_RX_MPDU_CMD, group::LEGACY, &m);
    }

    /// A command of the op mode; `None` for the transport's own.
    pub(crate) fn op_command(&mut self, cx: &mut Ctx, id: CmdId, p: &[u8]) -> Option<Vec<u8>> {
        self.cfg.op_mode.as_ref()?;
        match (id.group, id.opcode) {
            (group::LONG, 0x0c) => {
                // struct iwl_scan_config_v1 and the channels.
                if p.len() != 36 + 52 {
                    self.wrong("SCAN_CFG_CMD of the wrong size");
                }
                if !self.brain.stations.contains_key(&1) {
                    self.wrong("SCAN_CFG_CMD without the auxiliary station");
                }
                self.brain.scan_configured = true;
                return Some(vec![0; 4]);
            }
            (group::LONG, 0x0d) => return Some(self.scan_request(cx, p)),
            (group::LONG, 0x0e) => {
                let found = self.brain.scanning.take_if(|u| *u == word(p, 0));
                if let Some(u) = found {
                    self.scan_done(cx, u, 2);
                }
                let s = if found.is_some() { 0u32 } else { 2 };
                return Some(s.to_le_bytes().to_vec());
            }
            (group::LEGACY, _) => {}
            _ => return None,
        }
        if let Some(n) = size_of(id.opcode)
            && n != p.len()
        {
            self.wrong("a command of the wrong size");
            return Some(vec![0; 4]);
        }
        let init_only = matches!(id.opcode, 0x88);
        if init_only != self.brain.init && !matches!(id.opcode, 0x98 | 0x6a | 0x1c | 0x1d) {
            self.wrong("a command for the other image");
        }
        Some(match id.opcode {
            0x88 => self.nvm(p),
            0x6a => {
                if self.brain.init {
                    for m in measured() {
                        self.notify(cx, 0x6b, group::LEGACY, &m);
                    }
                    self.notify(cx, 0x04, group::LEGACY, &[]);
                }
                if word(p, 0) >> 16 & 0xff != 0x33 {
                    self.wrong("PHY_CONFIGURATION_CMD without the antennas");
                }
                if !self.brain.init && self.brain.calibration != measured() {
                    self.wrong("calibration results missing or out of order");
                }
                vec![0; 4]
            }
            0x6c => {
                self.brain.calibration.push(p.to_vec());
                vec![0; 4]
            }
            0xc8 => {
                let mut r = vec![0u8; 20];
                r[4..6].copy_from_slice(b"00");
                r[16] = 51;
                for i in 0..51u32 {
                    // Channels 12 to 14 are only listened on.
                    let f = if (11..14).contains(&i) {
                        0x0301
                    } else {
                        0x0f0fu32
                    };
                    r.extend(f.to_le_bytes());
                }
                r
            }
            0x28 => self.mac_context(p),
            0x08 => {
                match (word(p, 4), self.brain.channel) {
                    (1, None) | (2, Some(_)) => self.brain.channel = Some(p[17]),
                    (3, Some(_)) if !self.brain.bound => self.brain.channel = None,
                    _ => self.wrong("PHY_CONTEXT_CMD out of order"),
                }
                vec![0; 4]
            }
            0x2b => {
                let ready = self.brain.interface && self.brain.channel.is_some();
                match (word(p, 4), self.brain.bound) {
                    (1, false) if ready => self.brain.bound = true,
                    (3, true) if !self.brain.stations.contains_key(&0) => self.brain.bound = false,
                    _ => self.wrong("BINDING_CONTEXT_CMD out of order"),
                }
                vec![0; 4]
            }
            0x18 => self.station(p),
            0x19 => {
                if self.brain.stations.remove(&p[0]).is_none() {
                    self.wrong("REMOVE_STA of no station");
                }
                if p[0] == 0 {
                    self.brain.keys.clear();
                    self.brain.pn = None;
                    self.brain.group_management = false;
                }
                vec![0; 4]
            }
            0x17 => self.key(p),
            0x1f => {
                self.brain.group_management = word(p, 0) & (1 << 11) == 0;
                vec![0; 4]
            }
            0x4e => {
                match self.brain.stations.get_mut(&p[0]) {
                    Some(s) => {
                        s.table = Some(std::array::from_fn(|i| word(p, 20 + 4 * i)));
                        s.color = (p[4] >> 1) & 7;
                    }
                    None => self.wrong("LQ_CMD without a station"),
                }
                vec![0; 4]
            }
            0x29 => self.time_event(cx, p),
            0xd2 => {
                // bf_enable_beacon_filter
                self.brain.filters = word(p, 16) != 0;
                vec![0; 4]
            }
            _ => vec![0; 4],
        })
    }

    fn nvm(&mut self, p: &[u8]) -> Vec<u8> {
        let half = |o: usize| u16::from_le_bytes([p[o], p[o + 1]]);
        let (section, offset, len) = (half(2), usize::from(half(4)), usize::from(half(6)));
        let list = self.cfg.op_mode.as_ref().map_or(&[][..], |m| &m.nvm);
        let data = list.iter().find(|s| s.0 == section).map(|s| &s.1);
        let part = data.and_then(|d| d.get(offset..)).unwrap_or(&[]);
        let part = &part[..part.len().min(len)];
        let status = u16::from(part.is_empty());
        let mut r = (offset as u16).to_le_bytes().to_vec();
        r.extend((part.len() as u16).to_le_bytes());
        r.extend(section.to_le_bytes());
        r.extend(status.to_le_bytes());
        r.extend(part);
        r
    }

    fn mac_context(&mut self, p: &[u8]) -> Vec<u8> {
        match (word(p, 4), self.brain.interface) {
            (1, false) => self.brain.interface = true,
            (2, true) => {}
            (3, true) if self.brain.stations.contains_key(&0) => {
                self.wrong("MAC_CONTEXT_CMD removes the interface under a station");
            }
            (3, true) => self.brain.interface = false,
            _ => self.wrong("MAC_CONTEXT_CMD out of order"),
        }
        // struct iwl_mac_data_sta: is_assoc
        self.brain.associated = word(p, 100) != 0;
        if self.brain.associated && word(p, 104 + 12) == 0 {
            self.wrong("associated without a beacon interval");
        }
        vec![0; 4]
    }

    fn station(&mut self, p: &[u8]) -> Vec<u8> {
        let (modify, mac, sta, mask, queues) = (p[0] == 1, word(p, 4), p[16], p[17], word(p, 40));
        let ready = self.brain.interface && self.brain.bound;
        let known = self.brain.stations.contains_key(&sta);
        if modify != known || (mac == 0 && !ready) || (mac != 0 && mac != 4) {
            self.wrong("ADD_STA out of order");
        }
        let taken = self.stats.scd_queues.iter().fold(0, |m, q| m | 1u32 << q);
        if queues & !taken != 0 {
            self.wrong("ADD_STA with a queue that was not set up");
        }
        let s = self.brain.stations.entry(sta).or_default();
        if !modify || mask & 0x80 != 0 {
            s.queues = queues;
        }
        vec![1, 0, 0, 0]
    }

    fn key(&mut self, p: &[u8]) -> Vec<u8> {
        let (sta, slot) = (p[0], p[1]);
        let flags = u16::from_le_bytes([p[2], p[3]]);
        if !self.brain.stations.contains_key(&sta) {
            self.wrong("ADD_STA_KEY without a station");
        }
        if flags & (1 << 11) != 0 {
            self.brain.keys.remove(&slot);
            return vec![1, 0, 0, 0];
        }
        if flags & 7 != 2 || self.brain.keys.contains_key(&slot) && slot == 0 {
            self.wrong("ADD_STA_KEY of no CCMP key, or over another");
        }
        self.brain
            .keys
            .insert(slot, p[4..20].try_into().unwrap_or_default());
        vec![1, 0, 0, 0]
    }

    fn time_event(&mut self, cx: &mut Ctx, p: &[u8]) -> Vec<u8> {
        let add = word(p, 4) == 1;
        let note = |uid: u32, action: u32| -> Vec<u8> {
            [0, 1, uid, 0, action, 1]
                .iter()
                .flat_map(|w| u32::to_le_bytes(*w))
                .collect()
        };
        let mut uid = word(p, 8);
        if add {
            if !self.brain.bound || self.brain.event.is_some() {
                self.wrong("TIME_EVENT_CMD without a channel, or twice");
            }
            self.brain.events += 1;
            uid = 100 + self.brain.events;
            self.brain.event = Some(uid);
            self.notify(cx, 0x2a, group::LEGACY, &note(uid, 1));
        } else if self.brain.event.take_if(|u| *u == uid).is_some() {
            self.notify(cx, 0x2a, group::LEGACY, &note(uid, 2));
        }
        [0, 0, uid, 0]
            .iter()
            .flat_map(|w| u32::to_le_bytes(*w))
            .collect()
    }

    /// The protected time runs out.
    pub fn end_protection(&mut self, cx: &mut Ctx) {
        if let Some(uid) = self.brain.event.take() {
            let n: Vec<u8> = [0, 2, uid, 0, 2, 1]
                .iter()
                .flat_map(|w| u32::to_le_bytes(*w))
                .collect();
            self.notify(cx, 0x2a, group::LEGACY, &n);
        }
    }

    fn scan_request(&mut self, cx: &mut Ctx, p: &[u8]) -> Vec<u8> {
        // struct iwl_scan_req_umac (v7) with 52 channels and its tail.
        if p.len() != 48 + 52 * 8 + 12 + 528 + 680 {
            self.wrong("SCAN_REQ_UMAC of the wrong size");
            return vec![0; 4];
        }
        if !self.brain.scan_configured || self.brain.scanning.is_some() {
            self.wrong("SCAN_REQ_UMAC out of order");
        }
        let uid = word(p, 4);
        let n = usize::from(p[45]);
        let channels: Vec<u8> = (0..n).map(|i| p[48 + 8 * i + 4]).collect();
        self.brain.scanning = Some(uid);
        let Some(m) = self.cfg.op_mode.clone() else {
            return vec![0; 4];
        };
        for net in &m.networks {
            if channels.contains(&net.channel) {
                self.receive(cx, net.channel, net.signal, &net.beacon, false);
            }
        }
        if !m.endless_scans {
            self.brain.scanning = None;
            self.scan_done(cx, uid, 1);
        }
        vec![0; 4]
    }

    fn scan_done(&mut self, cx: &mut Ctx, uid: u32, status: u8) {
        let mut n = uid.to_le_bytes().to_vec();
        n.extend([0, 0, status, 0]);
        n.extend([0; 8]);
        self.notify(cx, 0x0f, group::LEGACY, &n);
    }

    /// What the radio checks of a frame, and its `struct iwl_tx_resp_v3`.
    pub(crate) fn op_sent(&mut self, cx: &mut Ctx, qid: u16, seq: Seq, cmd: &[u8], read: u32) {
        let tx = &cmd[4..];
        let sta = tx[16];
        let owner = self
            .brain
            .stations
            .get(&sta)
            .filter(|s| s.queues & (1 << qid) != 0)
            .cloned();
        let Some(s) = owner else {
            self.wrong("a frame on a queue its station does not have");
            return;
        };
        let flags = word(tx, 4);
        let frame = &tx[56..];
        let header = if frame[0] & 0x8c == 0x88 { 26 } else { 24 };
        let padded = header % 4 != 0;
        if padded != (flags & (1 << 20) != 0) || padded != (tx[3] & 0x20 != 0) {
            self.wrong("the header's padding is not announced");
        }
        if tx[17] & 7 == 2 {
            let iv = &frame[header + header % 4..];
            let pn = [iv[7], iv[6], iv[5], iv[4], iv[1], iv[0]]
                .iter()
                .fold(0u64, |n, b| n << 8 | u64::from(*b));
            if self.brain.pn.is_some_and(|last| pn <= last) || pn == 0 {
                self.wrong("a packet number used twice");
            }
            self.brain.pn = Some(pn);
            if self.brain.keys.get(&0).map(|k| &k[..]) != Some(&tx[20..36]) {
                self.wrong("a frame under a key the station does not have");
            }
            if frame[1] & 0x40 == 0 {
                self.wrong("an enciphered frame without the Protected bit");
            }
        }
        // TX_CMD_FLG_STA_RATE: by the station's table.
        let rate = if flags & (1 << 4) != 0 {
            if let Some(t) = s.table {
                t[usize::from(tx[18]).min(15)]
            } else {
                self.wrong("a frame by a rate table that was not sent");
                0
            }
        } else {
            word(tx, 12)
        };
        let mut r = vec![0u8; 44];
        r[0] = 1;
        r[3] = if self.brain.deaf { 15 } else { 0 };
        r[4..8].copy_from_slice(&rate.to_le_bytes());
        r[32] = s.color << 4;
        // TX_STATUS_SUCCESS, TX_STATUS_FAIL_LONG_LIMIT
        r[36] = if self.brain.deaf { 0x83 } else { 1 };
        r[40..44].copy_from_slice(&(read & 0xfff).to_le_bytes());
        self.push_rx(cx, op::TX_CMD, group::LEGACY, seq, r);
    }
}
