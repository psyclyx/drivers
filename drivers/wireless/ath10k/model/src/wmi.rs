//! Synthetic WCN3990 WMI firmware. Decode messages from the DMA bus and
//! verify service negotiation independently of the host's WMI schemas.
use super::{Fault, Model};
use ath10k::Engine;
use eth::MacAddr;
use hw::{BusAddr, ByteSource};
use qca_fw::{
    htc::svc,
    wmi::{self, Tlvs, Writer},
};
use sim::Ctx;
use std::collections::{BTreeMap, BTreeSet};
mod operation;
pub use operation::{Discovery, Filters, Interface, Path, Roaming, Service};

const ABI: [u32; 6] = [0x0100_0000, 53, 0x5f41_4351, 0x4c4d, 0, 0];
const REQUESTS: [[u32; 4]; 3] = [[7, 11, 0, 3], [2, 32, 1, 0], [5, 13, 2, 0]];
const LENGTHS: [u32; 3] = [36, 160, 544];

/// Service state learned from WMI commands.
#[derive(Debug, Default)]
pub struct Radio {
    /// Autonomous Wi-Fi Aware engine.
    pub nan: Discovery,
    /// Live approved data paths keyed by NDI.
    pub paths: BTreeMap<u8, Path>,
    /// Country selector type and its value after acceptance.
    pub country: Option<(u32, u32)>,
    /// Station, cadence and delay for country scans.
    pub discovery: Option<[u32; 3]>,
    /// Cellular modem activity.
    pub modem: bool,
    /// Beacon times, missed ones and their eight words of history.
    pub reception: [u32; 10],
    /// Coexistence reports requested.
    pub avoidance: bool,
    /// Active SAR profile and explicit committed rows.
    pub limits: (u32, Vec<[u32; 5]>),
    /// Successful INIT.
    pub live: bool,
    /// Submitted host memory chunks.
    pub chunks: Vec<(u32, BusAddr, u32)>,
    /// Service 176 in the target's original extension bitmap.
    pub uniform_htt_length: bool,
    /// Target resource words.
    pub resources: Vec<u32>,
    /// WMI commands including the INIT.
    pub commands: Vec<u32>,
    /// Selected vdev, FFT length exponent and last trigger state.
    pub spectral: Option<(u8, u8, u8)>,
    /// Active packet-log mask.
    pub log_filter: u32,
    /// Subscribed event and log identifiers, including the type bit.
    pub subscriptions: BTreeSet<u32>,
    /// Virtual interfaces, keyed by vdev.
    pub ports: BTreeMap<u8, Interface>,
    /// Peer IDs, keyed by interface and station.
    pub peers: BTreeMap<(u8, MacAddr), u16>,
    /// Configured key slots. Key material is excluded.
    pub slots: BTreeSet<(u8, MacAddr, u8, bool)>,
    /// Ongoing scan, as scan ID, owner, vdev.
    pub scan: Option<[u32; 3]>,
    /// Regulatory scan list frequencies.
    pub channels: Vec<u32>,
    /// Frames fetched through MGMT_TX.
    pub management: Vec<Vec<u8>>,
    /// None when awake, Some(true) for WOW and Some(false) for normal target suspend.
    pub sleeping: Option<bool>,
    /// D0 variant of wireless sleep.
    pub d0: bool,
    /// Last wireless sleep pause and policy words.
    pub policy: [u32; 2],
    /// Flags in the last wireless resume command.
    pub resume_flags: u32,
}

impl Model {
    /// Observe the WLAN state.
    pub const fn radio(&self) -> &Radio {
        &self.radio
    }
    /// Emit a WMI event on CE2. The header and TLVs are supplied by the caller.
    pub fn event(&mut self, cx: &mut Ctx, bytes: &[u8]) {
        if let Some(eid) = self.endpoint(svc::WMI_CONTROL) {
            self.message(cx, Engine::Event, eid, bytes, None);
        }
    }
    fn response(
        &mut self,
        cx: &mut Ctx,
        id: u32,
        credit: Option<u8>,
        f: impl FnOnce(&mut Writer<'_>),
    ) {
        let Some(eid) = self.endpoint(svc::WMI_CONTROL) else {
            return;
        };
        if self.fault == Fault::DropEvent(id) {
            if credit.is_some() {
                self.message(cx, Engine::Event, eid, &[], credit);
            }
            return;
        }
        let mut b = [0; 2016];
        let mut w = Writer::command(&mut b, id).unwrap();
        f(&mut w);
        let n = w.finish();
        self.message(cx, Engine::Event, eid, &b[..n], credit);
    }

    pub(super) fn advertise(&mut self, cx: &mut Ctx) {
        let wide = if self.fault == Fault::Narrow {
            0
        } else {
            1 << 19
        };
        let (neighbors, channels) = if self.cfg.roaming {
            (1 << 20, 1 << 12)
        } else {
            (0, 0)
        };
        self.radio.uniform_htt_length =
            self.endpoint(0x301).is_some() && self.fault != Fault::LegacyHttLength;
        let flags = wide | 1 << 14 | 1 << 20 | u32::from(self.radio.uniform_htt_length) << 16;
        self.response(cx, 3, None, |w| {
            w.words(559, &[128, neighbors, flags, 0, channels]).unwrap();
        });
        let mut v = [0u32; 26];
        v[0] = 0x1234;
        v[1..7].copy_from_slice(&ABI);
        if self.fault == Fault::BadAbi {
            v[3] ^= 1;
        }
        v[7] = 11;
        v[8] = 6;
        v[9] = 2;
        v[10] = 0x1bff;
        v[11] = 0x60;
        v[13] = (-3i32).cast_unsigned();
        v[14] = 28;
        v[17] = 1024;
        v[18] = 3;
        v[19] = 64;
        let mut features = [0u32; 32];
        for i in [
            0, 1, 3, 4, 6, 8, 11, 13, 16, 17, 18, 20, 29, 30, 50, 62, 65, 67, 72, 76, 79, 81, 92,
            101, 108, 116, 117, 118, 119,
        ] {
            if i != 65 || self.fault != Fault::HostReorder {
                features[i / 4] |= 1 << (i % 4);
            }
        }
        if self.fault != Fault::NoNan {
            features[52 / 4] |= 1;
            if self.fault != Fault::NoNanData {
                features[96 / 4] |= 1;
            }
        }
        if self.cfg.roaming {
            features[0] |= 1 << 2;
        }
        // ICNSS2 requests an uninterrupted region for the first
        // fixed-size request and the peer-relative table.
        let mut requests = REQUESTS;
        if self.endpoint(0x301).is_some() {
            requests[0][2] = 8;
            requests[2][2] = 10;
        }
        self.response(cx, 1, None, |w| {
            w.words(32, &v).unwrap();
            w.words(33, &[0, 0, 0, 0, 0, 2412, 2484, 5180, 5825])
                .unwrap();
            w.words(16, &features).unwrap();
            let mut mem = Writer::array(w.reserve(18, 3 * 20).unwrap());
            for request in requests {
                mem.words(34, &request).unwrap();
            }
            w.words(16, &[0]).unwrap();
        });
    }

    fn init(&mut self, cx: &mut Ctx, body: &[u8], credit: Option<u8>) -> Option<()> {
        let header = Tlvs::find(body, 74).ok()?;
        if self.radio.live
            || header.len() != 28
            || header.u32_at(24) != 3
            || ABI
                .iter()
                .enumerate()
                .any(|(i, &v)| header.u32_at(4 * i) != v)
        {
            return None;
        }
        let resources = Tlvs::find(body, 75).ok()?;
        if resources.len() != 176 {
            return None;
        }
        self.radio.resources = resources
            .as_chunks::<4>()
            .0
            .iter()
            .map(|&b| u32::from_le_bytes(b))
            .collect();
        let v = &self.radio.resources;
        let offload = if self.fault == Fault::HostReorder {
            0
        } else {
            4
        };
        if v[..9] != [4, 33, offload, offload, 2, 66, 16, 7, 7]
            || v[13] > 2
            || v[22] != 2
            || v[28] == 0
            || v[34] != 22
            || v[43]
                != if self.radio.uniform_htt_length {
                    0xc_0200
                } else {
                    0x4_0200
                }
        {
            return None;
        }
        let chunks = Tlvs::find(body, 18).ok()?;
        if chunks.len() != 60 {
            return None;
        }
        let mut end = None;
        for (i, tlv) in Tlvs::new(chunks).enumerate() {
            let tlv = tlv.ok()?;
            if tlv.tag != 76 || tlv.value.len() != 16 || i >= 3 {
                return None;
            }
            let x = tlv.value;
            let addr = BusAddr(u64::from(x.u32_at(4)) | u64::from(x.u32_at(12)) << 32);
            let bytes = x.u32_at(8);
            if !addr.is_aligned(4)
                || end.is_some_and(|last| last != addr)
                || x.u32_at(0) != REQUESTS[i][0]
                || bytes != LENGTHS[i]
            {
                return None;
            }
            let mut contents = vec![0; bytes as usize];
            cx.read(addr, &mut contents);
            if contents.iter().any(|&v| v != 0) {
                return None;
            }
            end = Some(addr.offset(u64::from(bytes)));
            self.radio.chunks.push((x.u32_at(0), addr, bytes));
        }
        let status = if let Fault::InitStatus(v) = self.fault {
            v
        } else {
            0
        };
        self.radio.live = status == 0;
        self.response(cx, 2, credit, |w| {
            let mut v = [0u32; 9];
            v[..6].copy_from_slice(&ABI);
            v[6] = 0x0302_0102;
            v[7] = 0x0504;
            v[8] = status;
            w.words(35, &v).unwrap();
        });
        Some(())
    }

    pub(super) fn command(&mut self, cx: &mut Ctx, bytes: &[u8], credit: Option<u8>) {
        let Ok((id, body)) = wmi::split(bytes) else {
            self.violations.push("short WMI command");
            return;
        };
        self.radio.commands.push(id);
        if Tlvs::new(body).any(|r| r.is_err()) {
            self.violations.push("malformed WMI TLVs");
            return;
        }
        if id == 1 {
            if self.init(cx, body, credit).is_none() {
                self.violations.push("invalid INIT");
            }
        } else if !self.radio.live || self.operation(cx, id, body, credit).is_none() {
            self.violations.push("invalid WMI operation");
        }
    }
}
