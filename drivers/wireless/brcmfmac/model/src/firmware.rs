//! Firmware-facing PCIe ring protocol. Decode descriptors using the
//! byte offsets on the bus, independently of the host serializers.
mod aggregate;
use super::{BrcmfmacModel, D2H, Fault, H2D, INDEX, INFO, RINGS, SHARED};
use brcmfmac::Features;
use hw::{BusAddr, Instant};
use sim::Ctx;
use std::collections::{BTreeMap, VecDeque};

#[derive(Clone, Copy)]
struct Ring {
    base: BusAddr,
    bytes: u16,
    depth: u16,
    index: u16,
    phase: u8,
    epoch: u8,
    art: bool,
}
impl Ring {
    fn new(base: u64, depth: u16, bytes: u16) -> Self {
        Self {
            base: BusAddr(base),
            depth,
            bytes,
            index: 0,
            phase: 0x80,
            epoch: 1,
            art: false,
        }
    }
    fn next(self) -> u16 {
        if self.index + 1 == self.depth {
            0
        } else {
            self.index + 1
        }
    }
    fn slot(self) -> BusAddr {
        self.base
            .offset(u64::from(self.index) * u64::from(self.bytes))
    }
    fn advance(&mut self) {
        self.index = self.next();
        if self.index == 0 {
            self.phase ^= 0x80;
        }
        self.epoch = (self.epoch + 1) % 253;
    }
}
struct Buffer {
    ticket: u32,
    addr: BusAddr,
    bytes: u16,
}
struct Delayed {
    at: Instant,
    addr: BusAddr,
    value: u32,
}
#[derive(Default)]
pub(super) struct Queues {
    rings: BTreeMap<u16, Ring>,
    rx: VecDeque<Buffer>,
    event: VecDeque<Buffer>,
    reply: VecDeque<Buffer>,
    pending: VecDeque<(u16, [u8; 40])>,
    extension: [Option<[u8; 40]>; 5],
    delayed: Vec<Delayed>,
    event_seq: u16,
    pub(super) d3: bool,
}

fn half(bytes: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([bytes[at], bytes[at + 1]])
}
fn word(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}
fn addr(bytes: &[u8], at: usize) -> BusAddr {
    BusAddr((u64::from(word(bytes, at + 4)) << 32) | u64::from(word(bytes, at)))
}
fn response(kind: u8, interface: u8, ticket: u32, status: i16, flow: u16) -> [u8; 40] {
    let mut r = [0; 40];
    r[0] = kind;
    r[1] = interface;
    r[4..8].copy_from_slice(&ticket.to_le_bytes());
    r[8..10].copy_from_slice(&status.to_le_bytes());
    r[10..12].copy_from_slice(&flow.to_le_bytes());
    r
}

impl BrcmfmacModel {
    pub(super) fn enable_queues(&mut self) {
        if !self.queues.rings.is_empty() {
            return;
        }
        self.check_aggregation();
        for i in 0..5u16 {
            let off = RINGS + u32::from(i) * 16;
            let ring = Ring::new(
                u64::from_le_bytes(self.ram.get(off + 8)),
                self.ram.half(off + 4),
                self.ram.half(off + 6),
            );
            self.queues.rings.insert(i, ring);
        }
    }
    fn index_offset(&self, id: u16, write: bool) -> (u32, u32) {
        let (vector, offset) = match id {
            0 | 1 => (0, id),
            2..=4 => (2, id - 2),
            _ => (0, id - 3),
        };
        let stride = if self.cfg.features.contains(Features::SHORT) {
            2
        } else {
            4
        };
        (vector + u32::from(!write), u32::from(offset) * stride)
    }
    fn index(&self, cx: &Ctx, id: u16, write: bool) -> u16 {
        let (vector, offset) = self.index_offset(id, write);
        if self.cfg.features.contains(Features::DMA_INDEX) {
            let mut bytes = [0; 2];
            let base = u64::from_le_bytes(self.ram.get(INFO + 20 + 8 * vector));
            cx.read(BusAddr(base + u64::from(offset)), &mut bytes);
            u16::from_le_bytes(bytes)
        } else {
            self.ram.half(INDEX + vector * 256 + offset)
        }
    }
    /// Override an index produced by firmware.
    pub fn device_index(&mut self, cx: &mut Ctx, id: u16, value: u16) {
        if !self.dma_enabled() {
            return;
        }
        let (vector, offset) = self.index_offset(id, (2..=4).contains(&id));
        if self.cfg.features.contains(Features::DMA_INDEX) {
            let base = u64::from_le_bytes(self.ram.get(INFO + 20 + 8 * vector));
            cx.write(BusAddr(base + u64::from(offset)), &value.to_le_bytes());
        } else {
            self.ram
                .write(INDEX + vector * 256 + offset, &value.to_le_bytes());
        }
    }

    pub(super) fn doorbell_one(&mut self, cx: &mut Ctx) {
        if !self.dma_enabled() {
            return;
        }
        self.queues.d3 = false;
        self.ready += 1;
        if self.queues.rings.is_empty() {
            self.enable_queues();
        }
        let request = self.ram.word(H2D);
        if request != 0 && self.fault != Fault::Mailbox {
            self.ram.put(H2D, 0);
            self.power_request(cx, request);
        }
    }
    /// Inject a device mailbox indication.
    pub fn indicate(&mut self, cx: &mut Ctx, bits: u32) {
        if !self.dma_enabled() {
            return;
        }
        if self.cfg.features.contains(Features::MAILBOX) {
            self.ram.put(D2H, self.ram.word(D2H) | bits);
            self.status |= 2;
        } else {
            let mut r = response(36, 0, 0, 0, 0);
            r[12..16].copy_from_slice(&bits.to_le_bytes());
            self.queues.pending.push_back((2, r));
            self.flush(cx);
        }
    }
    fn power_request(&mut self, cx: &mut Ctx, request: u32) {
        self.mailbox.push(request);
        if self.fault == Fault::Sleep {
            return;
        }
        match request {
            1 => {
                self.indicate(cx, 1);
                self.queues.d3 = true;
            }
            0x20 => self.indicate(cx, 2),
            0x40 => self.indicate(cx, 4),
            _ => {}
        }
    }

    /// Consume all submitted entries. Normally triggered by a doorbell.
    pub fn work(&mut self, cx: &mut Ctx) {
        if self.fault == Fault::Pause || !self.dma_enabled() || self.queues.d3 {
            return;
        }
        let ids: Vec<_> = self
            .queues
            .rings
            .keys()
            .copied()
            .filter(|id| !(2..=4).contains(id))
            .collect();
        for id in ids {
            let Some(mut ring) = self.queues.rings.get(&id).copied() else {
                continue;
            };
            let head = self.index(cx, id, true);
            assert!(
                head < ring.depth,
                "ring={id} head={head} depth={}",
                ring.depth
            );
            while head != ring.index {
                let mut raw = [0; 88];
                cx.read(ring.slot(), &mut raw[..usize::from(ring.bytes)]);
                assert_eq!(raw[2], ring.phase);
                if id < 2 {
                    assert_eq!(raw[3], ring.epoch);
                }
                ring.advance();
                self.queues.rings.insert(id, ring);
                self.device_index(cx, id, ring.index);
                self.handle(cx, id, &raw[..usize::from(ring.bytes)]);
            }
        }
        self.events(cx);
        self.flush(cx);
    }

    fn events(&mut self, cx: &mut Ctx) {
        if self.station.as_ref().is_some_and(|s| s.hold_interface) {
            return;
        }
        while !self.queues.event.is_empty() {
            let Some((interface, frame)) =
                self.station.as_mut().and_then(|s| s.pending.pop_front())
            else {
                break;
            };
            if !self.event(cx, interface, &frame) {
                self.station
                    .as_mut()
                    .unwrap()
                    .pending
                    .push_front((interface, frame));
                break;
            }
        }
    }

    fn handle(&mut self, cx: &mut Ctx, id: u16, msg: &[u8]) {
        let ticket = word(msg, 4);
        match msg[0] {
            3 | 5 | 7 | 21 | 23 => {
                let flow = half(msg, if msg[0] == 3 { 22 } else { 8 });
                let status = if self.fault == Fault::Flow { -5 } else { 0 };
                if status == 0 {
                    if msg[0] == 3 {
                        let mut ring = Ring::new(addr(msg, 32).0, half(msg, 28), half(msg, 30));
                        let tags = self.ram.word(SHARED + 116);
                        assert_eq!(self.ram.word(SHARED + 84) & (1 << 27) != 0, tags != 0);
                        assert_eq!(self.ram.word(SHARED + 84) & (1 << 24) != 0, tags & 2 != 0);
                        assert_eq!(
                            ring.bytes,
                            match tags {
                                0 => 48,
                                2 => 56,
                                8 => 80,
                                10 => 88,
                                _ => panic!("unexpected TXPOST extension"),
                            }
                        );
                        ring.art = msg[21] & 0x10 != 0;
                        assert!(!ring.art || tags & 8 != 0);
                        self.queues.rings.insert(flow + 3, ring);
                        self.device_index(cx, flow + 3, 0);
                    }
                    if msg[0] == 5 {
                        self.queues.rings.remove(&(flow + 3));
                    }
                    if msg[0] == 23 {
                        assert_eq!(half(msg, 38), 1);
                    }
                }
                self.queues
                    .pending
                    .push_back((2, response(msg[0] + 1, msg[1], 0, status, flow)));
            }
            9 => self.ioctl(cx, msg),
            11 | 13 => {
                let buffer = Buffer {
                    ticket,
                    addr: addr(msg, 16),
                    bytes: half(msg, 8),
                };
                if msg[0] == 11 {
                    self.queues.reply.push_back(buffer);
                } else {
                    self.queues.event.push_back(buffer);
                }
            }
            15 => {
                self.transmit(cx, id, msg);
                self.queues
                    .pending
                    .push_back((3, response(16, msg[1], ticket, 0, id - 3)));
            }
            17 => self.queues.rx.push_back(Buffer {
                ticket,
                addr: addr(msg, 24),
                bytes: half(msg, 10),
            }),
            0x31 => self.post_pair(id, msg),
            35 => self.power_request(cx, word(msg, 8)),
            _ => panic!("unexpected H2D message"),
        }
    }
    fn transmit(&mut self, cx: &Ctx, id: u16, msg: &[u8]) {
        assert!(id >= 5 && msg[23] == 1 && msg[22] & 1 != 0);
        let art = self.queues.rings[&id].art;
        assert_eq!(art, msg[44] & 0x80 != 0);
        let checksum = self.ram.word(SHARED + 116) & 2 != 0;
        let n = usize::from(half(msg, 42));
        self.tx_posts.push(msg.to_vec());
        if art {
            let off = if checksum {
                assert_eq!(msg[48..52], [1, 0, 0, 0]);
                52
            } else {
                48
            };
            assert_eq!(msg[8..22], [0; 14]);
            assert_eq!(msg[off..off + 4], [3, 0, 0, 0]);
            assert!(msg[off + 30..].iter().all(|b| *b == 0));
            let mut frame = msg[off + 4..off + 30].to_vec();
            frame.resize(26 + n, 0);
            cx.read(addr(msg, 32), &mut frame[26..]);
            if let Some(station) = self.station.as_ref() {
                let radio = station.art.as_ref().expect("ART interface");
                assert!(radio.monitor && radio.enable);
                assert_eq!(radio.interface, msg[1]);
                assert_eq!(radio.bssid, frame[16..22]);
                assert_eq!(radio.mac, frame[10..16]);
            }
            self.radio_transmitted.push(frame);
        } else {
            if let Some(group) = self
                .station
                .as_ref()
                .and_then(|s| s.direct.as_ref()?.groups.get(&msg[1]))
            {
                assert!(!group.disabled);
                assert!(group.joined.is_some() || group.up);
                assert_eq!(&msg[14..20], &group.address);
            }
            let mut frame = msg[8..22].to_vec();
            if msg[22] & 0x10 != 0 {
                let mut subframe = vec![0; n];
                cx.read(addr(msg, 32), &mut subframe);
                assert!(n > 22);
                assert_eq!(subframe[..12], frame[..12]);
                assert_eq!(
                    u16::from_be_bytes([subframe[12], subframe[13]]) as usize,
                    n - 14
                );
                assert_eq!(subframe[14..19], [0xaa, 0xaa, 3, 0, 0]);
                let bridge = matches!(u16::from_be_bytes([frame[12], frame[13]]), 0x80f3 | 0x8137);
                assert_eq!(subframe[19], if bridge { 0xf8 } else { 0 });
                assert_eq!(subframe[20..22], frame[12..14]);
                frame.extend_from_slice(&subframe[22..]);
            } else {
                frame.resize(14 + n, 0);
                cx.read(addr(msg, 32), &mut frame[14..]);
            }
            if checksum && msg[48] == 1 {
                Self::checksum(&msg[49..52], &mut frame[14..]);
                assert!(msg[52..].iter().all(|&b| b == 0));
            } else {
                assert!(msg[48..].iter().all(|&b| b == 0));
            }
            if let Some(engine) = self.station.as_mut().and_then(|s| s.twt.as_mut()) {
                engine.account(msg[1], &frame, false);
            }
            self.transmitted.push(frame);
        }
    }
    fn checksum(fields: &[u8], packet: &mut [u8]) {
        let v4 = packet[0] >> 4 == 4;
        let ip = if v4 {
            usize::from(packet[0] & 15) * 4
        } else {
            40
        };
        let tcp = packet[if v4 { 9 } else { 6 }] == 6;
        assert_eq!(
            fields[0],
            0x20 | if v4 { 1 } else { 2 } | if tcp { 4 } else { 8 }
        );
        assert_eq!(usize::from(fields[1]), ip);
        assert_eq!(fields[2], if tcp { packet[ip + 12] >> 4 << 2 } else { 8 });
        let mut sum = raw_ip::Sum::default();
        sum.add(&packet[ip..]);
        let mut value = sum.checksum();
        if value == 0 && !tcp {
            value = u16::MAX;
        }
        let offset = ip + if tcp { 16 } else { 6 };
        packet[offset..offset + 2].copy_from_slice(&value.to_be_bytes());
    }
    fn ioctl(&mut self, cx: &mut Ctx, msg: &[u8]) {
        let command = word(msg, 8);
        let mut input = vec![0; usize::from(half(msg, 14))];
        if !input.is_empty() {
            cx.read(addr(msg, 24), &mut input);
        }
        let (status, mut payload) = self.replies.pop_front().unwrap_or_else(|| {
            self.station
                .as_mut()
                .map(|s| s.command(msg[1], command, &input))
                .unwrap_or_default()
        });
        self.commands.push((command, input));
        if self.station.as_ref().is_some_and(|s| s.early_interface) {
            self.events(cx);
        }
        let mut ack = response(10, msg[1], word(msg, 4), 0, 0);
        ack[12..16].copy_from_slice(&command.to_le_bytes());
        self.queues.pending.push_back((2, ack));
        let out = self
            .queues
            .reply
            .pop_front()
            .expect("missing control response buffer");
        payload.truncate(usize::from(half(msg, 16).min(out.bytes)));
        if !payload.is_empty() {
            cx.write(out.addr, &payload);
        }
        let mut r = response(12, msg[1], out.ticket, status, 0);
        let transaction = half(msg, 12).wrapping_add(u16::from(self.fault == Fault::Transaction));
        r[12..14].copy_from_slice(&(payload.len() as u16).to_le_bytes());
        r[14..16].copy_from_slice(&transaction.to_le_bytes());
        r[16..20].copy_from_slice(&command.to_le_bytes());
        self.queues.pending.push_back((2, r));
    }

    /// Receive an Ethernet frame. Returns false when no posted buffer
    /// can fit the frame including its headroom.
    pub fn receive(&mut self, cx: &mut Ctx, interface: u8, frame: &[u8], offset: u16) -> bool {
        self.receive_with_flags(cx, interface, frame, offset, 0)
    }
    /// Post one RX completion, including radio and checksum metadata.
    pub fn receive_with_flags(
        &mut self,
        cx: &mut Ctx,
        interface: u8,
        frame: &[u8],
        offset: u16,
        flags: u16,
    ) -> bool {
        self.receive_many(cx, interface, &[(frame, offset, flags)]) == 1
    }
    /// Fill posted buffers in order, stopping at the first shortfall.
    /// Each input is a frame, offset and RX flags. Eligible adjacent
    /// completions share the negotiated number of DMA records.
    pub fn receive_many(
        &mut self,
        cx: &mut Ctx,
        interface: u8,
        frames: &[(&[u8], u16, u16)],
    ) -> usize {
        let count = frames
            .iter()
            .take_while(|&&(frame, offset, flags)| {
                self.queue_rx(cx, interface, frame, offset, flags)
            })
            .count();
        if count != 0 {
            self.flush(cx);
        }
        count
    }
    fn queue_rx(
        &mut self,
        cx: &mut Ctx,
        interface: u8,
        frame: &[u8],
        offset: u16,
        flags: u16,
    ) -> bool {
        if !self.dma_enabled() || self.queues.d3 {
            return false;
        }
        let start = if offset == 0 {
            self.cfg.headroom
        } else {
            offset
        };
        let Some(buf) = self.queues.rx.pop_front() else {
            return false;
        };
        if usize::from(start) + frame.len() > usize::from(buf.bytes) {
            self.queues.rx.push_front(buf);
            return false;
        }
        if let Some(engine) = self.station.as_mut().and_then(|s| s.twt.as_mut()) {
            engine.account(interface, frame, true);
        }
        cx.write(buf.addr.offset(u64::from(start)), frame);
        let mut r = response(18, interface, buf.ticket, 0, 4);
        let len = if self.fault == Fault::Length {
            u16::MAX
        } else {
            frame.len() as u16
        };
        r[14..16].copy_from_slice(&len.to_le_bytes());
        r[16..18].copy_from_slice(&offset.to_le_bytes());
        r[18..20].copy_from_slice(&flags.to_le_bytes());
        self.queues.pending.push_back((4, r));
        true
    }
    /// Deliver an event into the next posted event buffer.
    pub fn event(&mut self, cx: &mut Ctx, interface: u8, event: &[u8]) -> bool {
        if !self.dma_enabled() || self.queues.d3 {
            return false;
        }
        let Some(buf) = self.queues.event.pop_front() else {
            return false;
        };
        if usize::from(self.cfg.headroom) + event.len() > usize::from(buf.bytes) {
            self.queues.event.push_front(buf);
            return false;
        }
        cx.write(buf.addr.offset(u64::from(self.cfg.headroom)), event);
        let mut r = response(14, interface, buf.ticket, 0, 0);
        r[12..14].copy_from_slice(&(event.len() as u16).to_le_bytes());
        r[14..16].copy_from_slice(&self.queues.event_seq.to_le_bytes());
        self.queues.event_seq = self.queues.event_seq.wrapping_add(1);
        self.queues.pending.push_back((2, r));
        self.flush(cx);
        true
    }

    pub(super) fn flush(&mut self, cx: &mut Ctx) {
        if !self.dma_enabled() {
            return;
        }
        self.release_extensions(cx);
        let mut left = self.queues.pending.len();
        while left != 0 {
            left -= 1;
            let Some((id, mut r)) = self.queues.pending.pop_front() else {
                break;
            };
            let read = self.index(cx, id, false);
            let mut next = self.queues.rings[&id];
            next.advance();
            if read == next.index || self.queues.extension[usize::from(id)].is_some() {
                self.queues.pending.push_back((id, r));
                continue;
            }
            let tail = self.pack(id, &mut r, read != next.next(), &mut left);
            let ring = self.queues.rings.get_mut(&id).expect("completion ring");
            r[2] = ring.phase;
            r[3] = ring.epoch;
            if self.fault == Fault::Packet {
                r[4..8].fill(0xff);
            }
            let end = usize::from(ring.bytes);
            let last = end - 4;
            if self.cfg.features.contains(Features::SEQUENCE) {
                r[last] = ring.epoch;
            } else if self.cfg.features.contains(Features::XOR) {
                let checksum = (0..last).step_by(4).fold(0, |acc, i| acc ^ word(&r, i));
                r[last..end].copy_from_slice(&checksum.to_le_bytes());
            }
            if let Fault::Split(delay) = self.fault {
                let at = cx.now() + delay;
                self.queues.delayed.push(Delayed {
                    at,
                    addr: ring.slot().offset(last as u64),
                    value: word(&r, last),
                });
                r[last] ^= 0xff;
                cx.wake_at(at);
            }
            cx.write(ring.slot(), &r[..end]);
            ring.advance();
            if let Some(tail) = tail {
                if self.fault == Fault::HoldExtension {
                    self.queues.extension[usize::from(id)] = Some(tail);
                } else {
                    cx.write(ring.slot(), &tail[..end]);
                    ring.advance();
                }
            }
            let next = ring.index;
            self.device_index(cx, id, next);
            self.status |= 1 << (id - 2);
        }
    }
    pub(super) fn tick_queues(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.queues.delayed.retain(|d| {
            if d.at > cx.now() {
                return true;
            }
            cx.write_u32_le(d.addr, d.value);
            false
        });
        self.queues.delayed.iter().map(|d| d.at).min()
    }
}
