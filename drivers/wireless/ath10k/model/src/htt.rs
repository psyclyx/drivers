//! Independent target side of the HTT v3 64-bit protocol.
use super::{BusAddr, ByteSource, Ctx, Engine, Fault, Model, svc};
use ath10k::htt::{Attention, Format, encryption};
mod stats;

/// One transmitted packet reconstructed via the fragment descriptors.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Transmitted {
    /// MSDU ID.
    pub id: u16,
    /// Vdev ID.
    pub vdev: u8,
    /// Traffic identifier.
    pub tid: u8,
    /// TX mode.
    pub mode: u8,
    /// Checksum offload requested.
    pub checksum: bool,
    /// Payload read from host mappings.
    pub packet: Vec<u8>,
}

/// Receive completion format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Delivery {
    /// 64-bit address list.
    Ordered,
    /// Compact offload header plus address list.
    Offload,
    /// Legacy RX_IND with contiguous buffer chains.
    Sequential,
}
/// One synthetic reception.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reception<'a> {
    /// Decapsulated bytes before DMA.
    pub packet: &'a [u8],
    /// Hardware decapsulation mode.
    pub format: Format,
    /// RX status other than ownership.
    pub status: Attention,
    /// First MSDU in its MPDU.
    pub first: bool,
    /// Last MSDU in its MPDU.
    pub last: bool,
    /// Key number and packet number of an MPDU protected with CCMP.
    pub seal: Option<(u8, u64)>,
}
impl<'a> Reception<'a> {
    /// Single Ethernet II MSDU.
    #[must_use]
    pub const fn ethernet(packet: &'a [u8]) -> Self {
        Self {
            packet,
            format: Format::Ethernet,
            status: Attention::NONE,
            first: true,
            last: true,
            seal: None,
        }
    }
}

/// Data-plane state advertised to the emulator.
#[derive(Debug, Default)]
pub struct DataPlane {
    /// Negotiated major revision.
    pub version: Option<u8>,
    /// Base address of the TX extension bank.
    pub bank: BusAddr,
    /// Configured IDs.
    pub descriptors: u16,
    /// Flow steering enable and indication bound, absent for a shared EID.
    pub rfs: Option<(bool, u8)>,
    /// DMA stride in bytes from the ring configuration.
    pub slot_bytes: usize,
    /// Start of a normal packet in its first slot.
    pub payload: usize,
    /// Whether extended PHY and MAC sections are enabled.
    pub extended: bool,
    /// Receive pointer array.
    pub ring: BusAddr,
    /// Receive ring capacity.
    pub entries: u16,
    /// Receive index in DDR.
    pub index: BusAddr,
    /// Next receive entry.
    pub head: u16,
    /// A-MPDU and A-MSDU limits.
    pub aggregation: Option<(u8, u8)>,
    /// Preamble and signal words for the next RX descriptor.
    pub signal: Option<[u32; 3]>,
    /// Cleared counter mask.
    pub cleared: u16,
    /// Enabled radio and PPDU tag mask.
    pub ppdu: (u8, u16),
    /// Reconstructed transmitted packets.
    pub sent: Vec<Transmitted>,
}
impl DataPlane {
    fn next(&mut self, cx: &Ctx) -> BusAddr {
        let addr = BusAddr(cx.read_u64_le(self.ring.offset(u64::from(self.head) * 8)));
        self.head = (self.head + 1) & (self.entries - 1);
        addr
    }
}
impl Model {
    /// HTT configuration and transmitted frames.
    pub const fn data(&self) -> &DataPlane {
        &self.data
    }

    /// Set PPDU_START info1 through info3 for the next RX descriptor.
    pub fn signal(&mut self, words: [u32; 3]) {
        self.data.signal = Some(words);
    }

    pub(super) fn htt_command(&mut self, cx: &mut Ctx, eid: u8, b: &[u8], fragments: u16) {
        let separate = self.endpoint(0x301).is_some() && self.endpoint(0x302).is_some();
        match b.first().copied() {
            Some(0) if b == [0; 4] => {
                if self.fault == Fault::NoVersion {
                    return;
                }
                let major = if let Fault::Version(v) = self.fault {
                    v
                } else {
                    3
                };
                self.data.version = Some(major);
                let minor = if let Fault::Minor(v) = self.fault {
                    v
                } else {
                    52
                };
                self.message(cx, Engine::Data, eid, &[0, minor, major, 0], None);
            }
            Some(6) if self.data.version.is_some() && self.data.descriptors == 0 => {
                let len = if separate { 52 } else { 64 };
                if b.len() != len
                    || b[1..4] != [0, 1, 72]
                    || b.u16_at(36) != 0
                    || b.u16_at(38) == u16::MAX
                    || !separate && b[60] != 1
                {
                    self.violations.push("invalid HTT bank descriptor");
                    return;
                }
                self.data.bank = BusAddr(b.u64_at(4));
                self.data.descriptors = b.u16_at(38) + 1;
            }
            Some(0x0f)
                if separate
                    && self.data.descriptors > 0
                    && self.data.rfs.is_none()
                    && self.data.entries == 0
                    && matches!(b, [0x0f, 0..=1, 4..=32, 0]) =>
            {
                self.data.rfs = Some((b[1] != 0, b[2]));
            }
            Some(2)
                if b.len() == 48
                    && self.data.descriptors > 0
                    && self.data.entries == 0
                    && self.data.rfs.is_some() == separate =>
            {
                let index = BusAddr(b.u64_at(4));
                let payload = if separate { 138 } else { 90 };
                let offsets = [74u16, payload, 27, 37, 4, 26, 7, 12, 1, 2];
                let stride = if separate { 2112 } else { 2048 };
                let flags = b.u16_at(24);
                if b[1] != 1
                    || !b.u16_at(20).is_power_of_two()
                    || b.u16_at(22) != stride
                    || !(flags == 65535 || separate && flags == 0x0ff2)
                    || u32::from(b.u16_at(26)) != cx.read_u32_le(index)
                    || !offsets
                        .iter()
                        .enumerate()
                        .all(|(i, &v)| b.u16_at(28 + 2 * i) == v)
                {
                    self.violations.push("invalid HTT receive ring");
                    return;
                }
                self.data.slot_bytes = usize::from(stride);
                self.data.payload = 4 * usize::from(payload);
                self.data.extended = flags == 65535;
                self.data.index = index;
                self.data.ring = BusAddr(b.u64_at(12));
                self.data.entries = b.u16_at(20);
                self.data.head = 0;
            }
            Some(5) if b.len() == 4 && self.data.entries > 0 => {
                self.data.aggregation = Some((b[1], b[2]));
            }
            Some(1) if b.len() >= 20 && fragments == 2 && self.data.aggregation.is_some() => {
                self.packet(cx, eid, b);
            }
            Some(3 | 0x10 | 0x11) if self.data.aggregation.is_some() => {
                if self.statistics(cx, eid, b).is_none() {
                    self.violations.push("invalid HTT stats request");
                }
            }
            Some(8 | 9) if self.data.aggregation.is_some() => {
                if self.wdi_command(cx, eid, b).is_none() {
                    self.violations.push("invalid WDI operation");
                }
            }
            _ => self.violations.push("unexpected HTT command"),
        }
    }

    fn packet(&mut self, cx: &mut Ctx, eid: u8, b: &[u8]) {
        let len = usize::from(b.u16_at(4));
        let id = b.u16_at(6);
        let flags = b.u16_at(2);
        let mode = b[1] >> 5;
        let checksum = flags & 0x6000 == 0x6000;
        let addr = BusAddr(b.u64_at(8));
        let compact = self.data.rfs.is_some();
        let postponed = flags & (1 << 11) != 0;
        if id >= self.data.descriptors || postponed == compact || b.u16_at(16) != 0xffff {
            self.violations.push("invalid HTT TX descriptor");
            return;
        }
        let mut packet = vec![0; len];
        if mode == 3 {
            cx.read(addr, &mut packet);
        } else {
            if addr != self.data.bank.offset(72 * u64::from(id)) {
                self.violations.push("wrong extension descriptor");
                return;
            }
            let mut ext = [0; 72];
            cx.read(addr, &mut ext);
            if (ext.u32_at(12) & 0x001f_0000 != 0) != checksum {
                self.violations.push("checksum flags disagree");
            }
            let mut pos = 0;
            for frag in ext[24..].as_chunks::<8>().0 {
                let size = usize::from(frag.u16_at(6));
                if size == 0 {
                    break;
                }
                if pos + size > len {
                    self.violations.push("fragment overrun");
                    return;
                }
                cx.read(
                    BusAddr(frag.u64_at(0) & 0xffff_ffff_ffff),
                    &mut packet[pos..pos + size],
                );
                pos += size;
            }
            if pos != len {
                self.violations.push("incomplete TX packet");
                return;
            }
        }
        if compact && packet.len() >= 14 {
            let ty = u16::from_be_bytes([packet[12], packet[13]]);
            if mode == 4 && ty < 0x0600 || b[1] & 16 != 0 && (ty == 0x8100 || packet[0] & 1 != 0) {
                self.violations.push("invalid Ethernet classification");
            }
        }
        let n = len.min(if compact { 64 } else { 50 });
        let prefix = if compact { n } else { n.next_multiple_of(4) };
        if b.len() != 20 + prefix || b[20..20 + n] != packet[..n] {
            self.violations.push("bad HTT classification prefix");
            return;
        }
        let vdev = (flags & 63) as u8;
        if self
            .radio
            .ports
            .get(&vdev)
            .is_some_and(|port| port.role[0] == 7)
            && self.data_route(vdev).is_none()
        {
            self.violations
                .push("NDI transmit without a confirmed peer");
            return;
        }
        self.data.sent.push(Transmitted {
            id,
            vdev,
            tid: ((flags >> 6) & 31) as u8,
            mode,
            checksum,
            packet,
        });
        if self.fault != Fault::NoTxStatus {
            let report = if self.fault == Fault::TxStatus {
                u16::MAX
            } else {
                id
            };
            let [lo, hi] = report.to_le_bytes();
            self.message(
                cx,
                Engine::Data,
                eid,
                &[7, 0x80, 1, 8, lo, hi, 0xff, 0xff, 37, 0, 0, 0],
                None,
            );
        }
    }

    /// Fill posted buffers in DMA order. For ordered deliveries the
    /// optional reversal changes only the order of the reported addresses.
    /// Return false if the receiver has not posted enough space.
    pub fn receive(
        &mut self,
        cx: &mut Ctx,
        engine: Engine,
        kind: Delivery,
        packets: &[Reception<'_>],
        reverse: bool,
    ) -> bool {
        self.receive_on(cx, engine, kind, packets, reverse, (2, 33))
    }

    fn data_route(&self, vdev: u8) -> Option<(u8, u16)> {
        let peer = self
            .radio
            .paths
            .get(&vdev)
            .filter(|path| path.active)?
            .peer?;
        Some((vdev, *self.radio.peers.get(&(vdev, peer))?))
    }

    /// Receive one Ethernet MSDU from the negotiated, mapped NAN data
    /// peer, using its actual HTT peer ID and local interface index.
    pub fn nan_receive(&mut self, cx: &mut Ctx, vdev: u8, packet: &[u8]) -> bool {
        let Some(route) = self.data_route(vdev) else {
            return false;
        };
        self.receive_on(
            cx,
            Engine::Data,
            Delivery::Ordered,
            &[Reception::ethernet(packet)],
            false,
            route,
        )
    }

    fn receive_on(
        &mut self,
        cx: &mut Ctx,
        engine: Engine,
        kind: Delivery,
        packets: &[Reception<'_>],
        reverse: bool,
        (vdev, peer): (u8, u16),
    ) -> bool {
        let [lo, hi] = peer.to_le_bytes();
        let service = match (engine, self.data.rfs) {
            (Engine::Data, _) | (Engine::Data2 | Engine::Data3, None) => svc::HTT_DATA_MSG,
            (Engine::Data2, Some((true, _))) => 0x301,
            (Engine::Data3, Some((true, _))) => 0x302,
            _ => return false,
        };
        let Some(eid) = self.endpoint(service) else {
            return false;
        };
        if self.data.aggregation.is_none()
            || !self.presence.is_present()
            || packets.is_empty()
            || packets.len() > 160
            || self.data.rfs.is_some_and(|(steer, max)| {
                if kind == Delivery::Sequential {
                    steer
                } else {
                    packets.len() > usize::from(max)
                }
            })
        {
            return false;
        }
        let tail = cx.read_u32_le(self.data.index) as u16;
        let avail = tail.wrapping_sub(self.data.head) & (self.data.entries - 1);
        let offload = kind == Delivery::Offload;
        let stride = self.data.slot_bytes;
        let capacity = stride - if offload { 7 } else { self.data.payload };
        let mut slots = 0;
        for packet in packets {
            let n = packet.packet.len();
            if n == 0 || n > 16383 || n > capacity && kind != Delivery::Sequential {
                return false;
            }
            slots += 1 + n.saturating_sub(capacity).div_ceil(stride);
        }
        if slots > usize::from(avail) {
            return false;
        }
        let mut records = Vec::new();
        let mut mpdus = 0u8;
        for p in packets {
            let base = self.data.next(cx);
            let len = p.packet.len();
            let first = len.min(capacity);
            let chains = (len - first).div_ceil(stride);
            if p.last {
                mpdus += 1;
            }
            if offload {
                cx.write(base, &[len as u8, (len >> 8) as u8, lo, hi, vdev, 6, 1]);
                cx.write(base.offset(7), p.packet);
            } else {
                if cx.read_u32_le(base.offset(4)) != 0 {
                    self.violations.push("stale RX ownership");
                }
                cx.write(base.offset(10), &[chains as u8]);
                let (cipher, key, number) = match p.seal {
                    Some((key, number)) => (encryption::CCMP, key, number),
                    None => (encryption::NONE, 0, 0),
                };
                let sealed = u32::from(p.seal.is_some()) << 13;
                cx.write_u32_le(
                    base.offset(16),
                    u32::from(cipher) << 28 | sealed | (9 << 16) | u32::from(peer),
                );
                cx.write_u32_le(base.offset(20), number as u32);
                cx.write_u32_le(base.offset(24), 6 << 28 | (number >> 32) as u32 & 0xffff);
                // As measured on a phone: the plain number, not the octet of the IV.
                cx.write_u32_le(base.offset(52), u32::from(key));
                cx.write_u32_le(base.offset(28), len as u32);
                cx.write_u32_le(base.offset(36), (p.format as u32) << 8 | 0x1400);
                cx.write_u32_le(
                    base.offset(64),
                    u32::from(p.first) << 14 | u32::from(p.last) << 15,
                );
                if self.data.extended {
                    cx.write(
                        base.offset(108),
                        &[28, 0, 0, 0, 22, 0, 0, 0, 128, 0, 0, 0, 128, 0, 0, 0],
                    );
                    cx.write(base.offset(124), &[29]);
                    let [a, b, c] = self.data.signal.take().unwrap_or([4 << 24 | 3, 0, 0]);
                    cx.write_u32_le(base.offset(128), a);
                    cx.write_u32_le(base.offset(132), b);
                    cx.write_u32_le(base.offset(136), c);
                    let timestamp = if self.data.rfs.is_some() { 232 } else { 212 };
                    cx.write_u32_le(base.offset(timestamp), 0xabba_beef);
                }
                cx.write(base.offset(self.data.payload as u64), &p.packet[..first]);
                for bytes in p.packet[first..].chunks(stride) {
                    let more = self.data.next(cx);
                    cx.write(more, bytes);
                }
                let done = if self.fault == Fault::NoDone {
                    0
                } else {
                    1 << 31
                };
                cx.write_u32_le(base.offset(4), done | p.status.0 | 3);
            }
            let addr = if self.fault == Fault::RxAddress {
                base.0 + 8
            } else {
                base.0
            };
            let mut record = [0; 12];
            record[..8].copy_from_slice(&addr.to_le_bytes());
            record[8..10].copy_from_slice(&(len as u16).to_le_bytes());
            records.push(record);
        }
        let message = if kind == Delivery::Sequential {
            let mut b = vec![0; 52];
            b[..8].copy_from_slice(&[1, 6, lo, hi, 0, 0, 0, 1]);
            b[48] = mpdus;
            b
        } else {
            let mut b = vec![
                0x12,
                6 | u8::from(offload) << 5,
                lo,
                hi,
                vdev,
                0,
                packets.len() as u8,
                0,
            ];
            if reverse {
                records.reverse();
            }
            b.extend_from_slice(records.as_flattened());
            b
        };
        self.message(cx, engine, eid, &message, None);
        true
    }
}
