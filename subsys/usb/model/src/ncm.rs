//! A CDC-NCM function (NCM 1.0, CDC 1.2, ECM 1.2) as a [`ClassFunction`]:
//! a communication interface with an interrupt notification endpoint and
//! the NCM functional descriptors, and a data interface whose altsetting
//! 0 has no endpoints and altsetting 1 has the bulk pair.
//!
//! The descriptors, the GET replies and the NTBs it sends are built here
//! byte by byte from the specification; host NTBs are decoded with
//! `usb_ncm::wire` and checked independently (signature, header and
//! block length, NDP alignment and chain, datagram bounds and the
//! `wNdpOutDivisor`/`wNdpOutPayloadRemainder` rule, the datagram limit).
//! Frames the host sends are kept in [`NcmFunction::received`] and, with
//! [`NcmFunction::loopback`], sent back.

use std::collections::VecDeque;

use usb::wire::ch9::{SetupPacket, Speed};
use usb_ncm::wire::ntb::{Dpe, NdpHeader, NtbFormat, Nth};

use crate::devices::{ClassFunction, Ctrl, Pkt, VirtualDevice};

/// Notification endpoint address.
pub const EP_NOTIFY: u8 = 0x81;
/// Bulk IN address.
pub const EP_IN: u8 = 0x82;
/// Bulk OUT address.
pub const EP_OUT: u8 = 0x03;
/// `iMACAddress`.
pub const MAC_STRING: u8 = 4;

/// The device's NTB parameters (NCM 6.2.1), as the model announces them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Params {
    /// bmNtbFormatsSupported.
    pub formats: u16,
    /// dwNtbInMaxSize.
    pub in_max: u32,
    /// wNdpInDivisor.
    pub in_divisor: u16,
    /// wNdpInPayloadRemainder.
    pub in_remainder: u16,
    /// wNdpInAlignment.
    pub in_alignment: u16,
    /// dwNtbOutMaxSize.
    pub out_max: u32,
    /// wNdpOutDivisor.
    pub out_divisor: u16,
    /// wNdpOutPayloadRemainder.
    pub out_remainder: u16,
    /// wNdpOutAlignment.
    pub out_alignment: u16,
    /// wNtbOutMaxDatagrams.
    pub out_max_datagrams: u16,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            formats: 0x3,
            in_max: 32768,
            in_divisor: 4,
            in_remainder: 0,
            in_alignment: 4,
            out_max: 32768,
            out_divisor: 4,
            out_remainder: 0,
            out_alignment: 4,
            out_max_datagrams: 0,
        }
    }
}

/// How the function is built.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NcmModelConfig {
    /// What GET_NTB_PARAMETERS returns.
    pub params: Params,
    /// bmNetworkCapabilities.
    pub capabilities: u8,
    /// wMaxSegmentSize.
    pub max_segment_size: u16,
    /// The device's MaxDatagramSize before the host sets one.
    pub max_datagram_size: u16,
    /// The `iMACAddress` text.
    pub mac: String,
    /// Emit the union descriptor.
    pub union: bool,
    /// Emit an interface association descriptor.
    pub iad: bool,
    /// Emit the notification endpoint.
    pub notify_endpoint: bool,
    /// Its wMaxPacketSize (8 splits a SPEED_CHANGE in two).
    pub notify_maxp: u16,
    /// Link state reported when the data interface is selected.
    pub link_up: bool,
    /// Link speeds reported (downlink, uplink) in bit/s.
    pub speed: (u32, u32),
}

impl Default for NcmModelConfig {
    fn default() -> Self {
        Self {
            params: Params::default(),
            // ETH_FILTER | MAX_DATAGRAM_SIZE | CRC_MODE.
            capabilities: 0x19,
            max_segment_size: 1514,
            max_datagram_size: 1514,
            mac: "02005E101701".into(),
            union: true,
            iad: true,
            notify_endpoint: true,
            notify_maxp: 16,
            link_up: true,
            speed: (1_000_000_000, 1_000_000_000),
        }
    }
}

/// Ways to break the next IN NTB.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Corrupt {
    /// Wrong NTH signature.
    NthSignature,
    /// wBlockLength above anything the host allows.
    BlockLength,
    /// Wrong NDP signature.
    NdpSignature,
    /// NDP index past the end.
    NdpOffset,
    /// The first datagram runs past the end.
    DatagramPastEnd,
}

/// Fault switches (one-shot unless noted).
#[derive(Debug, Clone, Default)]
pub struct NcmFaults {
    /// STALL GET_NTB_PARAMETERS.
    pub stall_get_params: bool,
    /// STALL SET_NTB_FORMAT.
    pub stall_set_format: bool,
    /// STALL SET_NTB_INPUT_SIZE.
    pub stall_input_size: bool,
    /// STALL SET_INTERFACE(data, 1) (persistent).
    pub refuse_data_alt: bool,
    /// STALL the next bulk IN transfer.
    pub stall_in: bool,
    /// STALL the next bulk OUT transfer.
    pub stall_out: bool,
    /// Corrupt the next IN NTB.
    pub corrupt_in: Option<Corrupt>,
}

/// One fault to arm with [`NcmFunction::inject`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NcmFault {
    /// STALL GET_NTB_PARAMETERS.
    StallGetParams,
    /// STALL SET_NTB_FORMAT.
    StallSetFormat,
    /// STALL SET_NTB_INPUT_SIZE.
    StallInputSize,
    /// STALL SET_INTERFACE(data, 1) (persistent).
    RefuseDataAlt,
    /// STALL the next bulk IN transfer.
    StallIn,
    /// STALL the next bulk OUT transfer.
    StallOut,
    /// Corrupt the next IN NTB.
    CorruptIn(Corrupt),
}

/// The function's state.
#[derive(Debug, Clone)]
pub struct NcmFunction {
    /// Construction parameters.
    pub cfg: NcmModelConfig,
    /// Faults.
    pub faults: NcmFaults,
    /// Data interface altsetting.
    pub data_alt: u8,
    /// NTB format (SET_NTB_FORMAT).
    pub format: NtbFormat,
    /// NTB input size (SET_NTB_INPUT_SIZE).
    pub in_size: u32,
    /// CRC mode (SET_CRC_MODE).
    pub crc_mode: u16,
    /// MaxDatagramSize.
    pub max_datagram_size: u16,
    /// Packet filter, once set.
    pub packet_filter: Option<u16>,
    /// Class requests seen: (bRequest, wValue, data).
    pub requests: Vec<(u8, u16, Vec<u8>)>,
    /// SET_INTERFACE calls seen: (interface, alt).
    pub set_interfaces: Vec<(u8, u8)>,
    /// Send every received frame back.
    pub loopback: bool,
    /// Frames decoded from host NTBs.
    pub received: Vec<Vec<u8>>,
    /// Host NTBs and their datagram counts.
    pub out_ntbs: Vec<(usize, usize)>,
    /// What the checks found wrong with host NTBs.
    pub out_errors: Vec<String>,
    /// Zero-length OUT transfers seen.
    pub zlps: usize,
    /// Frames waiting to go to the host.
    pub to_host: VecDeque<Vec<u8>>,
    /// Raw NTBs waiting to go to the host (sent before `to_host`).
    pub raw_in: VecDeque<Vec<u8>>,
    /// Notification packets waiting.
    pub notifications: VecDeque<Vec<u8>>,
    /// Next IN wSequence.
    pub in_seq: u16,
    /// Next OUT wSequence expected.
    pub out_seq: Option<u16>,
}

fn le16(v: &mut Vec<u8>, x: u16) {
    v.extend_from_slice(&x.to_le_bytes());
}
fn le32(v: &mut Vec<u8>, x: u32) {
    v.extend_from_slice(&x.to_le_bytes());
}
fn put16(v: &mut [u8], at: usize, x: u16) {
    v[at..at + 2].copy_from_slice(&x.to_le_bytes());
}
fn put32(v: &mut [u8], at: usize, x: u32) {
    v[at..at + 4].copy_from_slice(&x.to_le_bytes());
}
fn pow2_at_least_4(v: u16) -> bool {
    v >= 4 && v.is_power_of_two()
}

impl NcmFunction {
    /// The construction parameters.
    #[must_use]
    pub const fn config(&self) -> &NcmModelConfig {
        &self.cfg
    }

    /// Arm `fault` (one-shot unless its doc says otherwise).
    pub fn inject(&mut self, fault: NcmFault) {
        let f = &mut self.faults;
        match fault {
            NcmFault::StallGetParams => f.stall_get_params = true,
            NcmFault::StallSetFormat => f.stall_set_format = true,
            NcmFault::StallInputSize => f.stall_input_size = true,
            NcmFault::RefuseDataAlt => f.refuse_data_alt = true,
            NcmFault::StallIn => f.stall_in = true,
            NcmFault::StallOut => f.stall_out = true,
            NcmFault::CorruptIn(c) => f.corrupt_in = Some(c),
        }
    }

    /// A function in the Default state.
    #[must_use]
    pub fn new(cfg: NcmModelConfig) -> Self {
        Self {
            format: NtbFormat::Ntb16,
            in_size: cfg.params.in_max,
            crc_mode: 0,
            max_datagram_size: cfg.max_datagram_size,
            packet_filter: None,
            requests: Vec::new(),
            set_interfaces: Vec::new(),
            loopback: false,
            received: Vec::new(),
            out_ntbs: Vec::new(),
            out_errors: Vec::new(),
            zlps: 0,
            to_host: VecDeque::new(),
            raw_in: VecDeque::new(),
            notifications: VecDeque::new(),
            in_seq: 0,
            out_seq: None,
            data_alt: 0,
            faults: NcmFaults::default(),
            cfg,
        }
    }

    /// A high/full/super-speed device with this function (the Linux NCM
    /// gadget's ids).
    #[must_use]
    pub fn device(speed: Speed, cfg: NcmModelConfig) -> VirtualDevice {
        VirtualDevice::with_class(speed, 0x0525, 0xa4a1, Box::new(Self::new(cfg)))
    }

    /// Requests seen with code `req`.
    #[must_use]
    pub fn requests_of(&self, req: u8) -> Vec<(u16, Vec<u8>)> {
        self.requests
            .iter()
            .filter(|r| r.0 == req)
            .map(|r| (r.1, r.2.clone()))
            .collect()
    }

    fn notify(&mut self, kind: u8, value: u16, payload: &[u8]) {
        let mut v = vec![0xa1, kind];
        le16(&mut v, value);
        le16(&mut v, 0);
        le16(&mut v, payload.len() as u16);
        v.extend_from_slice(payload);
        let mp = usize::from(self.cfg.notify_maxp.max(8));
        for c in v.chunks(mp) {
            self.notifications.push_back(c.to_vec());
        }
    }

    /// Queue NETWORK_CONNECTION(`up`).
    pub fn set_link(&mut self, up: bool) {
        self.cfg.link_up = up;
        self.notify(0x00, u16::from(up), &[]);
    }

    /// Queue CONNECTION_SPEED_CHANGE.
    pub fn speed_change(&mut self, downlink: u32, uplink: u32) {
        self.cfg.speed = (downlink, uplink);
        let mut p = Vec::new();
        le32(&mut p, downlink);
        le32(&mut p, uplink);
        self.notify(0x2a, 0, &p);
    }

    /// Queue a frame for the host.
    pub fn send_to_host(&mut self, frame: Vec<u8>) {
        self.to_host.push_back(frame);
    }

    fn reset_data(&mut self) {
        self.format = NtbFormat::Ntb16;
        self.in_size = self.cfg.params.in_max;
        self.crc_mode = 0;
        self.to_host.clear();
        self.raw_in.clear();
        self.notifications.clear();
        self.in_seq = 0;
        self.out_seq = None;
    }

    fn params_reply(&self) -> Vec<u8> {
        let p = &self.cfg.params;
        let mut v = Vec::with_capacity(28);
        le16(&mut v, 28);
        le16(&mut v, p.formats);
        le32(&mut v, p.in_max);
        le16(&mut v, p.in_divisor);
        le16(&mut v, p.in_remainder);
        le16(&mut v, p.in_alignment);
        le16(&mut v, 0);
        le32(&mut v, p.out_max);
        le16(&mut v, p.out_divisor);
        le16(&mut v, p.out_remainder);
        le16(&mut v, p.out_alignment);
        le16(&mut v, p.out_max_datagrams);
        v
    }

    /// Check and unpack one host NTB (NCM 3.2-3.4).
    fn parse_out(&mut self, data: &[u8]) -> Result<Vec<Vec<u8>>, String> {
        let f = self.format;
        let nth = Nth::parse(f, data).ok_or("NTB shorter than its NTH")?;
        if nth.signature != f.nth_sign() {
            return Err(format!("NTH signature {:#x} for {f:?}", nth.signature));
        }
        if usize::from(nth.header_length) != f.nth_size() {
            return Err(format!("wHeaderLength {}", nth.header_length));
        }
        if nth.block_length as usize != data.len() {
            return Err(format!(
                "wBlockLength {} but {} bytes arrived",
                nth.block_length,
                data.len()
            ));
        }
        let p = self.cfg.params;
        if p.out_max != 0 && nth.block_length > p.out_max {
            return Err(format!("NTB of {} above dwNtbOutMaxSize", nth.block_length));
        }
        if let Some(want) = self.out_seq
            && want != nth.sequence
        {
            self.out_errors
                .push(format!("wSequence {} expected {want}", nth.sequence));
        }
        self.out_seq = Some(nth.sequence.wrapping_add(1));
        let mut frames = Vec::new();
        let mut off = nth.ndp_index as usize;
        let mut ndps = 0;
        let ndp_align =
            if pow2_at_least_4(p.out_alignment) && u32::from(p.out_alignment) < p.out_max {
                usize::from(p.out_alignment)
            } else {
                4
            };
        let div_ok = pow2_at_least_4(p.out_divisor) && u32::from(p.out_divisor) < p.out_max;
        while off != 0 {
            ndps += 1;
            if ndps > 8 {
                return Err("NDP chain loops".into());
            }
            if off < f.nth_size() || !off.is_multiple_of(ndp_align) {
                return Err(format!("NDP at {off} misplaced (alignment {ndp_align})"));
            }
            let h = NdpHeader::parse(f, data, off).ok_or("NDP past the end")?;
            if h.signature != f.ndp_nocrc_sign() {
                return Err(format!("NDP signature {:#x}", h.signature));
            }
            let entries = h.frames(f).ok_or("NDP wLength too small")? + 1;
            if off + usize::from(h.length) > data.len() {
                return Err("NDP runs past the end".into());
            }
            for i in 0..entries {
                let e = Dpe::parse(f, data, off + f.ndp_size() + i * f.dpe_size())
                    .ok_or("entry past the end")?;
                if e.is_null() {
                    break;
                }
                let (s, l) = (e.index as usize, e.length as usize);
                if s + l > data.len() || s < f.nth_size() {
                    return Err(format!("datagram {s}+{l} outside the NTB"));
                }
                if l > usize::from(self.max_datagram_size) {
                    self.out_errors
                        .push(format!("datagram of {l} above MaxDatagramSize"));
                }
                if div_ok {
                    let d = usize::from(p.out_divisor);
                    let r = usize::from(if p.out_remainder < p.out_divisor {
                        p.out_remainder
                    } else {
                        0
                    });
                    if (s + 14) % d != r % d {
                        self.out_errors.push(format!(
                            "datagram at {s}: payload not at remainder {r} of divisor {d}"
                        ));
                    }
                }
                frames.push(data[s..s + l].to_vec());
            }
            off = h.next_index as usize;
        }
        if p.out_max_datagrams != 0 && frames.len() > usize::from(p.out_max_datagrams) {
            self.out_errors.push(format!(
                "{} datagrams above wNtbOutMaxDatagrams {}",
                frames.len(),
                p.out_max_datagrams
            ));
        }
        Ok(frames)
    }

    /// Build the next IN NTB from `to_host`, at most `limit` bytes: the
    /// NTH, datagrams aligned to the IN divisor/remainder, the NDP last.
    fn build_in(&mut self, limit: usize) -> Option<Vec<u8>> {
        let f = self.format;
        let p = self.cfg.params;
        let div = usize::from(p.in_divisor.max(4));
        let rem = usize::from(p.in_remainder) % div;
        let ndp_align = usize::from(p.in_alignment.max(4));
        // The first offset at or after `x` that is `r` modulo `m`.
        let align = |x: usize, m: usize, r: usize| x + (r + m - x % m) % m;
        let limit = match f {
            NtbFormat::Ntb16 => limit.min(0xffff),
            NtbFormat::Ntb32 => limit,
        };
        // How many frames fit?
        let mut pos = f.nth_size();
        let mut placed = Vec::new();
        for fr in &self.to_host {
            let at = align(pos, div, rem);
            let end = at + fr.len();
            let ndp_at = align(end, ndp_align, 0);
            let total = ndp_at + f.ndp_size() + (placed.len() + 2) * f.dpe_size();
            if total > limit {
                break;
            }
            placed.push(at);
            pos = end;
        }
        if placed.is_empty() {
            return None;
        }
        let ndp_at = align(pos, ndp_align, 0);
        let n = placed.len();
        let ndp_len = f.ndp_size() + (n + 1) * f.dpe_size();
        let total = ndp_at + ndp_len;
        let mut v = vec![0u8; total];
        let mut entries = Vec::new();
        for &at in &placed {
            let fr = self.to_host.pop_front().unwrap();
            v[at..at + fr.len()].copy_from_slice(&fr);
            entries.push((at, fr.len()));
        }
        // NTH.
        let (nth_sig, ndp_sig) = match f {
            NtbFormat::Ntb16 => (0x484D_434E, 0x304D_434E),
            NtbFormat::Ntb32 => (0x686D_636E, 0x306D_636E),
        };
        put32(&mut v, 0, nth_sig);
        put16(&mut v, 4, f.nth_size() as u16);
        put16(&mut v, 6, self.in_seq);
        self.in_seq = self.in_seq.wrapping_add(1);
        match f {
            NtbFormat::Ntb16 => {
                put16(&mut v, 8, total as u16);
                put16(&mut v, 10, ndp_at as u16);
            }
            NtbFormat::Ntb32 => {
                put32(&mut v, 8, total as u32);
                put32(&mut v, 12, ndp_at as u32);
            }
        }
        // NDP.
        put32(&mut v, ndp_at, ndp_sig);
        put16(&mut v, ndp_at + 4, ndp_len as u16);
        let mut e = ndp_at + f.ndp_size();
        for (at, len) in entries {
            match f {
                NtbFormat::Ntb16 => {
                    put16(&mut v, e, at as u16);
                    put16(&mut v, e + 2, len as u16);
                }
                NtbFormat::Ntb32 => {
                    put32(&mut v, e, at as u32);
                    put32(&mut v, e + 4, len as u32);
                }
            }
            e += f.dpe_size();
        }
        if let Some(c) = self.faults.corrupt_in.take() {
            match c {
                Corrupt::NthSignature => put32(&mut v, 0, 0xdead_beef),
                Corrupt::BlockLength => match f {
                    NtbFormat::Ntb16 => put16(&mut v, 8, 0xffff),
                    NtbFormat::Ntb32 => put32(&mut v, 8, 0x00ff_ffff),
                },
                Corrupt::NdpSignature => put32(&mut v, ndp_at, 0x3131_3131),
                Corrupt::NdpOffset => match f {
                    NtbFormat::Ntb16 => put16(&mut v, 10, (total + 4) as u16),
                    NtbFormat::Ntb32 => put32(&mut v, 12, (total + 4) as u32),
                },
                Corrupt::DatagramPastEnd => {
                    let e = ndp_at + f.ndp_size();
                    match f {
                        NtbFormat::Ntb16 => put16(&mut v, e + 2, total as u16),
                        NtbFormat::Ntb32 => put32(&mut v, e + 4, total as u32),
                    }
                }
            }
        }
        Some(v)
    }

    fn class_request(&mut self, s: SetupPacket, out: &[u8]) -> Ctrl {
        let caps = self.cfg.capabilities;
        let intf = s.index as u8;
        self.requests.push((s.request, s.value, out.to_vec()));
        if intf != 0 {
            return Ctrl::Stall;
        }
        let f = &mut self.faults;
        let stall = match s.request {
            0x80 => std::mem::take(&mut f.stall_get_params),
            0x84 => std::mem::take(&mut f.stall_set_format),
            0x86 => std::mem::take(&mut f.stall_input_size),
            _ => false,
        };
        if stall {
            return Ctrl::Stall;
        }
        match (s.request_type, s.request) {
            // GET_NTB_PARAMETERS.
            (0xa1, 0x80) => Ctrl::Ok(self.params_reply()),
            // GET_NTB_FORMAT.
            (0xa1, 0x83) => Ctrl::Ok(vec![u8::from(self.format == NtbFormat::Ntb32), 0]),
            // SET_NTB_FORMAT: only with the data interface in alt 0 (6.2.5).
            (0x21, 0x84) => {
                let ok = self.data_alt == 0
                    && match s.value {
                        0 => true,
                        1 => self.cfg.params.formats & 2 != 0,
                        _ => false,
                    };
                if ok {
                    self.format = if s.value == 1 {
                        NtbFormat::Ntb32
                    } else {
                        NtbFormat::Ntb16
                    };
                    Ctrl::Ok(Vec::new())
                } else {
                    Ctrl::Stall
                }
            }
            // GET_NTB_INPUT_SIZE.
            (0xa1, 0x85) => Ctrl::Ok(self.in_size.to_le_bytes().to_vec()),
            // SET_NTB_INPUT_SIZE: 2048 ..= dwNtbInMaxSize (6.2.7).
            (0x21, 0x86) => {
                if out.len() != 4 && out.len() != 8 {
                    return Ctrl::Stall;
                }
                let v = u32::from_le_bytes([out[0], out[1], out[2], out[3]]);
                if (2048..=self.cfg.params.in_max).contains(&v) {
                    self.in_size = v;
                    Ctrl::Ok(Vec::new())
                } else {
                    Ctrl::Stall
                }
            }
            // GET/SET_MAX_DATAGRAM_SIZE (6.2.8, 6.2.9).
            (0xa1, 0x87) if caps & 0x08 != 0 => {
                Ctrl::Ok(self.max_datagram_size.to_le_bytes().to_vec())
            }
            (0x21, 0x88) if caps & 0x08 != 0 => {
                if out.len() != 2 {
                    return Ctrl::Stall;
                }
                let v = u16::from_le_bytes([out[0], out[1]]);
                if (1514..=self.cfg.max_segment_size.max(1514)).contains(&v) {
                    self.max_datagram_size = v;
                    Ctrl::Ok(Vec::new())
                } else {
                    Ctrl::Stall
                }
            }
            // GET/SET_CRC_MODE (6.2.10, 6.2.11).
            (0xa1, 0x89) if caps & 0x10 != 0 => Ctrl::Ok(self.crc_mode.to_le_bytes().to_vec()),
            (0x21, 0x8a) if caps & 0x10 != 0 && s.value <= 1 => {
                self.crc_mode = s.value;
                Ctrl::Ok(Vec::new())
            }
            // SET_ETHERNET_PACKET_FILTER (ECM 6.2.4).
            (0x21, 0x43) if caps & 0x01 != 0 => {
                self.packet_filter = Some(s.value);
                Ctrl::Ok(Vec::new())
            }
            _ => Ctrl::Stall,
        }
    }
}

impl ClassFunction for NcmFunction {
    fn device_class(&self) -> (u8, u8, u8) {
        if self.cfg.iad {
            (0xef, 2, 1)
        } else {
            (0, 0, 0)
        }
    }

    fn descriptors(&self, speed: Speed) -> (Vec<u8>, u8) {
        let ss = speed >= Speed::Super;
        let mps: u16 = match speed {
            Speed::Low | Speed::Full => 64,
            Speed::High => 512,
            _ => 1024,
        };
        let ep = |v: &mut Vec<u8>, addr: u8, attr: u8, maxp: u16, interval: u8| {
            v.extend_from_slice(&[7, 5, addr, attr]);
            le16(v, maxp);
            v.push(interval);
            if ss {
                // SuperSpeed companion: no bursts; interrupt bytes per interval.
                v.extend_from_slice(&[6, 0x30, 0, 0]);
                le16(v, if attr == 3 { maxp } else { 0 });
            }
        };
        let c = &self.cfg;
        let mut v = Vec::new();
        if c.iad {
            v.extend_from_slice(&[8, 0x0b, 0, 2, 2, 0x0d, 0, 0]);
        }
        v.extend_from_slice(&[9, 4, 0, 0, u8::from(c.notify_endpoint), 2, 0x0d, 0, 0]);
        // Header (CDC 1.10), union, Ethernet, NCM 1.00.
        v.extend_from_slice(&[5, 0x24, 0x00, 0x10, 0x01]);
        if c.union {
            v.extend_from_slice(&[5, 0x24, 0x06, 0, 1]);
        }
        v.extend_from_slice(&[13, 0x24, 0x0f, MAC_STRING, 0, 0, 0, 0]);
        le16(&mut v, c.max_segment_size);
        v.extend_from_slice(&[0, 0, 0]);
        v.extend_from_slice(&[6, 0x24, 0x1a, 0x00, 0x01, c.capabilities]);
        if c.notify_endpoint {
            let interval = if speed >= Speed::High { 8 } else { 16 };
            ep(&mut v, EP_NOTIFY, 3, c.notify_maxp, interval);
        }
        // Data interface: alt 0 without endpoints, alt 1 with the bulk pair.
        v.extend_from_slice(&[9, 4, 1, 0, 0, 0x0a, 0, 1, 0]);
        v.extend_from_slice(&[9, 4, 1, 1, 2, 0x0a, 0, 1, 0]);
        ep(&mut v, EP_IN, 2, mps, 0);
        ep(&mut v, EP_OUT, 2, mps, 0);
        (v, 2)
    }

    fn string(&self, index: u8) -> Option<String> {
        (index == MAC_STRING).then(|| self.cfg.mac.clone())
    }

    fn control(&mut self, setup: SetupPacket, out: &[u8], _now_ns: u64) -> Ctrl {
        if setup.request_type & 0x60 == 0x20 {
            self.class_request(setup, out)
        } else {
            Ctrl::Stall
        }
    }

    fn set_interface(&mut self, interface: u8, alt: u8) -> bool {
        self.set_interfaces.push((interface, alt));
        match (interface, alt) {
            (0, 0) => true,
            (1, 0) => {
                self.data_alt = 0;
                self.reset_data();
                true
            }
            (1, 1) => {
                if self.faults.refuse_data_alt {
                    return false;
                }
                self.data_alt = 1;
                // NCM 7.1: SPEED_CHANGE, then NETWORK_CONNECTION.
                if self.cfg.notify_endpoint {
                    let (d, u) = self.cfg.speed;
                    self.speed_change(d, u);
                    let up = self.cfg.link_up;
                    self.set_link(up);
                }
                true
            }
            _ => false,
        }
    }

    fn transfer(&mut self, ep: u8, _stream: u16, data: &[u8], max: usize, _now_ns: u64) -> Pkt {
        match ep {
            EP_NOTIFY => match self.notifications.pop_front() {
                Some(n) if n.len() > max => Pkt::Babble,
                Some(n) => Pkt::Data(n),
                None => Pkt::Nak,
            },
            EP_OUT if self.data_alt == 1 => {
                if std::mem::take(&mut self.faults.stall_out) {
                    return Pkt::Stall;
                }
                if data.is_empty() {
                    self.zlps += 1;
                    return Pkt::Data(Vec::new());
                }
                match self.parse_out(data) {
                    Ok(frames) => {
                        self.out_ntbs.push((data.len(), frames.len()));
                        for f in frames {
                            if self.loopback {
                                self.to_host.push_back(f.clone());
                            }
                            self.received.push(f);
                        }
                    }
                    Err(e) => self.out_errors.push(e),
                }
                Pkt::Data(Vec::new())
            }
            EP_IN if self.data_alt == 1 => {
                if std::mem::take(&mut self.faults.stall_in) {
                    return Pkt::Stall;
                }
                if let Some(r) = self.raw_in.pop_front() {
                    return if r.len() > max {
                        Pkt::Babble
                    } else {
                        Pkt::Data(r)
                    };
                }
                let limit = max.min(self.in_size as usize);
                self.build_in(limit).map_or(Pkt::Nak, Pkt::Data)
            }
            _ => Pkt::Stall,
        }
    }

    fn bus_reset(&mut self) {
        self.data_alt = 0;
        self.reset_data();
        self.max_datagram_size = self.cfg.max_datagram_size;
        self.packet_filter = None;
        self.notifications.clear();
    }

    fn clone_box(&self) -> Box<dyn ClassFunction> {
        Box::new(self.clone())
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}
