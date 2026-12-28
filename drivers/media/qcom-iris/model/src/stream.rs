//! Sessions of the firmware: buffers, streaming state and scripted pictures.
use crate::{Check, HISTORY, Model, Seen, protocol::packet};
use sim::Ctx;
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use vidc_hfi::gen2::{
    Payload, Sequence,
    id::{buffer_firmware as fw, buffer_host as host, command, information, property as p},
};

const BITSTREAM: u32 = 1;
const RAW: u32 = 2;

/// What one input buffer holds.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Item {
    /// A stream header in front of the picture.
    pub sequence: Option<Sequence>,
    /// Output payload, or `None` for an input that makes no picture.
    pub data: Option<Vec<u8>>,
    /// Coding type of the picture.
    pub kind: u32,
    /// Keep the picture as a reference, so it returns read-only.
    pub reference: bool,
    /// Report damage.
    pub corrupt: bool,
}
impl Item {
    /// A picture without a header.
    pub fn picture(data: &[u8]) -> Self {
        Self {
            data: Some(data.to_vec()),
            kind: 1,
            ..Self::default()
        }
    }
    /// Put a stream header in front.
    #[must_use]
    pub const fn header(mut self, sequence: Sequence) -> Self {
        self.sequence = Some(sequence);
        self
    }
    /// Keep the picture as a reference.
    #[must_use]
    pub const fn referenced(mut self) -> Self {
        self.reference = true;
        self
    }
}
/// Payload the core read from an input buffer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Session.
    pub session: u32,
    /// Slot number.
    pub index: u32,
    /// Payload bytes in the buffer.
    pub bytes: u32,
    /// First payload bytes.
    pub data: Vec<u8>,
    /// Time stamp.
    pub timestamp: u64,
    /// Host flags.
    pub flags: u32,
}
#[derive(Clone, Copy, Debug)]
struct Lease {
    index: u32,
    address: u64,
    size: u32,
    start: u32,
    bytes: u32,
    timestamp: u64,
    flags: u32,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Work {
    kind: u32,
    port: u32,
    index: u32,
    address: u64,
    size: u32,
}
/// One open session.
#[derive(Default)]
pub(crate) struct Stream {
    pub(crate) properties: BTreeMap<(u32, u32), Vec<u32>>,
    pub(crate) watched: Vec<u32>,
    pub(crate) work: Vec<Work>,
    // Drain accepted, last buffer not delivered yet.
    pub(crate) ending: bool,
    changing: bool,
    sequence: Option<Sequence>,
    input: VecDeque<Lease>,
    output: VecDeque<Lease>,
    streaming: [bool; 3],
    paused: [bool; 3],
    // Addresses the firmware still reads, oldest first.
    references: VecDeque<u64>,
    // Every address that was a reference in this session.
    known: BTreeSet<u64>,
}
impl Stream {
    fn word(&self, port: u32, code: u32) -> Option<u32> {
        self.properties
            .get(&(port, code))
            .and_then(|w| w.first())
            .copied()
    }
    // One is decode H.264, two its encoder, and so on.
    fn decoding(&self) -> bool {
        self.word(0, p::CODEC).is_some_and(|c| c % 2 == 1)
    }
    const fn source(decoding: bool) -> u32 {
        if decoding { BITSTREAM } else { RAW }
    }
    fn has(&self, kinds: &[u32]) -> bool {
        kinds
            .iter()
            .all(|kind| self.work.iter().any(|w| w.kind == *kind))
    }
}
fn description(kind: u32, l: &Lease, flags: u32) -> Vec<u32> {
    let mut words = vec![
        kind,
        l.index,
        l.address as u32,
        (l.address >> 32) as u32,
        0,
        l.size,
        l.start,
        l.bytes,
        l.timestamp as u32,
        (l.timestamp >> 32) as u32,
        flags,
    ];
    words.resize(16, 0);
    words
}

impl Model {
    pub(crate) fn buffer(&mut self, s: &Seen, id: u32) -> Check<()> {
        if s.tag != 5 || s.words.len() != 16 || s.flags & 1 == 0 {
            return Err("buffer packet");
        }
        let w = &s.words;
        let lease = Lease {
            index: w[1],
            address: u64::from(w[2]) | u64::from(w[3]) << 32,
            size: w[5],
            start: w[6],
            bytes: w[7],
            timestamp: u64::from(w[8]) | u64::from(w[9]) << 32,
            flags: w[10],
        };
        self.dma(lease.address, lease.size)?;
        if w[4] != 0 || u64::from(lease.start) + u64::from(lease.bytes) > lease.size.into() {
            return Err("buffer payload");
        }
        let kind = w[0];
        let stream = self.sessions.get_mut(&s.session).ok_or("session")?;
        let decoding = stream.decoding();
        // Pixels go through a context bank of their own.
        let bank = lease.flags & (host::CB_NON_SECURE | host::CB_NON_SECURE_PIXEL);
        let pixels = matches!(kind, RAW | 5 | 6 | 13);
        let expected = if pixels {
            host::CB_NON_SECURE_PIXEL
        } else {
            host::CB_NON_SECURE
        };
        if bank != expected {
            return Err("context bank of a buffer");
        }
        if !matches!(kind, BITSTREAM | RAW) {
            let port = match (decoding, kind) {
                (true, 12) | (false, 9) => 0,
                (true, 5 | 7 | 8 | 10 | 11) | (false, 6 | 7 | 8 | 10 | 11) => BITSTREAM,
                (true, 6) | (false, 13) => RAW,
                _ => return Err("work buffer of the other direction"),
            };
            if port != s.port || lease.address & 0xfff != 0 {
                return Err("work buffer port or alignment");
            }
            let work = Work {
                kind,
                port,
                index: lease.index,
                address: lease.address,
                size: lease.size,
            };
            let end = work.address + u64::from(work.size);
            if self
                .sessions
                .values()
                .flat_map(|v| &v.work)
                .any(|o| o.address < end && work.address < o.address + u64::from(o.size))
            {
                return Err("work buffers overlap");
            }
            let stream = self.sessions.get_mut(&s.session).ok_or("session")?;
            if kind == 10 && decoding && stream.word(BITSTREAM, p::COMV_BUFFER_COUNT).is_none() {
                return Err("motion vector count missing");
            }
            stream.work.push(work);
            return Ok(());
        }
        if kind != s.port {
            return Err("client buffer port");
        }
        if s.port == Stream::source(decoding) {
            if !stream.streaming[s.port as usize] || lease.bytes == 0 {
                return Err("input outside streaming");
            }
            if stream.input.iter().any(|l| l.address == lease.address) {
                return Err("input queued twice");
            }
            stream.input.push_back(lease);
            return Ok(());
        }
        let referenced = stream.references.contains(&lease.address);
        if lease.flags & host::RELEASE != 0 {
            // The host may ask while the notice of the end is on its way.
            if !stream.known.contains(&lease.address) || s.flags & 2 == 0 {
                return Err("release of an unknown reference");
            }
            stream.references.retain(|a| *a != lease.address);
            let words = description(kind, &lease, fw::RELEASE_DONE);
            self.reply(
                s.session,
                &[packet(command::BUFFER, 1, 5, s.port, id, &words)],
            );
            return Ok(());
        }
        if !stream.streaming[s.port as usize] {
            return Err("output outside streaming");
        }
        if stream.output.iter().any(|l| l.address == lease.address) {
            return Err("output queued twice");
        }
        if referenced && lease.flags & host::READONLY == 0 {
            return Err("reference queued without its mark");
        }
        stream.output.push_back(lease);
        Ok(())
    }
    pub(crate) fn control(&mut self, _: &mut Ctx, s: &Seen) -> Check<()> {
        let leak = self.faults.leak;
        let stream = self.sessions.get_mut(&s.session).ok_or("session")?;
        let decoding = stream.decoding();
        let source = s.port == Stream::source(decoding);
        let port = s.port as usize;
        match s.code {
            command::START => {
                if port == 0 || stream.streaming[port] {
                    return Err("queue started twice");
                }
                let ready = match (decoding, source) {
                    (true, true) => {
                        let motion: &[u32] = match stream.word(0, p::CODEC) {
                            Some(5) => &[],
                            Some(7) => &[5, 10],
                            _ => &[10, 11],
                        };
                        stream.has(&[7, 8, 12])
                            && stream.has(motion)
                            && stream.word(0, p::STAGE).is_some()
                            && !stream.watched.is_empty()
                    }
                    (true, false) => {
                        let split = stream.word(RAW, p::OPB_ENABLE);
                        let format = stream.word(RAW, p::COLOR_FORMAT);
                        split.is_some()
                            && format.is_some()
                            && (matches!(format, Some(2 | 4)) || split == Some(1))
                    }
                    (false, true) => {
                        stream.word(RAW, p::RAW_RESOLUTION).is_some()
                            && stream.word(RAW, p::COLOR_FORMAT).is_some()
                    }
                    (false, false) => {
                        stream.has(&[6, 7, 8, 9, 11])
                            && stream.word(BITSTREAM, p::BITSTREAM_RESOLUTION).is_some()
                            && stream.word(BITSTREAM, p::FRAME_RATE).is_some()
                            && stream.word(BITSTREAM, p::RATE_CONTROL).is_some()
                    }
                };
                if !ready {
                    return Err("queue started without its settings");
                }
                stream.streaming[port] = true;
                stream.paused[port] = false;
            }
            command::PAUSE => stream.paused[port] = true,
            command::RESUME => {
                if !stream.streaming[port] || !stream.paused[port] {
                    return Err("resume of a running queue");
                }
                stream.paused[port] = false;
            }
            command::DRAIN => {
                if !source || !stream.streaming[port] {
                    return Err("drain of an idle queue");
                }
            }
            command::STOP => {
                if !stream.streaming[port] {
                    return Err("stop of an idle queue");
                }
                stream.streaming[port] = false;
                let queue = if source {
                    &mut stream.input
                } else {
                    stream.ending = false;
                    stream.changing = false;
                    &mut stream.output
                };
                let mut returned: Vec<_> = if leak {
                    Vec::new()
                } else {
                    queue
                        .drain(..)
                        .map(|l| description(s.port, &Lease { bytes: 0, ..l }, 0))
                        .collect()
                };
                stream.work.retain(|w| {
                    if w.port != s.port {
                        return true;
                    }
                    returned.push(description(
                        w.kind,
                        &Lease {
                            index: w.index,
                            address: w.address,
                            size: w.size,
                            start: 0,
                            bytes: 0,
                            timestamp: 0,
                            flags: 0,
                        },
                        0,
                    ));
                    false
                });
                for words in returned {
                    self.reply(
                        s.session,
                        &[packet(command::BUFFER, 1, 5, s.port, 0, &words)],
                    );
                }
            }
            _ => {
                self.sessions.remove(&s.session);
                self.scripts.remove(&s.session);
            }
        }
        Ok(())
    }
    /// The message that announces new stream settings.
    pub(crate) fn change(&mut self, session: u32, sequence: Sequence) -> Option<Vec<u32>> {
        let watched = self.sessions.get(&session)?.watched.clone();
        let mut packets: Vec<_> = watched
            .iter()
            .filter_map(|code| {
                let (tag, words) = match sequence.value(*code)? {
                    Payload::Word(v) => (1, vec![v]),
                    Payload::Packed64(v) => (13, v.to_vec()),
                    _ => return None,
                };
                Some(packet(*code, 0, tag, BITSTREAM, 0, &words))
            })
            .collect();
        packets.push(packet(command::SETTINGS_CHANGE, 1, 0, BITSTREAM, 0, &[]));
        Some(self.message(session, &packets))
    }
    /// Code as many pictures as buffers and pauses allow.
    pub(crate) fn advance(&mut self, cx: &mut Ctx) -> Check<()> {
        let ids: Vec<_> = self.sessions.keys().copied().collect();
        for id in ids {
            while self.step(cx, id)? {}
        }
        Ok(())
    }
    // Next output the firmware may write.
    fn destination(&mut self, id: u32) -> Option<Lease> {
        let stream = self.sessions.get_mut(&id)?;
        let port = if stream.decoding() { RAW } else { BITSTREAM } as usize;
        if !stream.streaming[port] || stream.paused[port] {
            return None;
        }
        let index = stream
            .output
            .iter()
            .position(|l| !stream.references.contains(&l.address))?;
        stream.output.remove(index)
    }
    fn step(&mut self, cx: &mut Ctx, id: u32) -> Check<bool> {
        let Some(stream) = self.sessions.get_mut(&id) else {
            return Ok(false);
        };
        let decoding = stream.decoding();
        let source = Stream::source(decoding);
        let sink = 3 - source;
        // The last buffer of the old settings or of a drain. Remaining input
        // comes first.
        let empty = stream.input.is_empty() || stream.paused[source as usize];
        if stream.streaming[sink as usize]
            && !stream.paused[sink as usize]
            && (stream.changing || (stream.ending && empty))
        {
            let (flag, notice) = if stream.changing {
                (fw::PSC_LAST, information::PSC_LAST)
            } else {
                (fw::LAST, information::DRAIN_LAST)
            };
            if stream.changing {
                stream.changing = false;
            } else {
                stream.ending = false;
                stream.paused[source as usize] = true;
            }
            let packet = match self.destination(id) {
                Some(l) => packet(command::BUFFER, 1, 5, sink, 0, &description(sink, &l, flag)),
                None => packet(notice, 2, 0, sink, 0, &[]),
            };
            self.sessions.get_mut(&id).ok_or("session")?.paused[sink as usize] = true;
            self.reply(id, &[packet]);
            return Ok(true);
        }
        if !stream.streaming[source as usize] || stream.paused[source as usize] {
            return Ok(false);
        }
        let Some(input) = stream.input.front().copied() else {
            return Ok(false);
        };
        let item = self
            .scripts
            .get(&id)
            .and_then(|s| s.front())
            .cloned()
            .unwrap_or_else(|| Item::picture(&[]));
        if let Some(sequence) = item.sequence
            && stream.sequence != Some(sequence)
            && decoding
        {
            stream.sequence = Some(sequence);
            stream.paused[source as usize] = true;
            stream.changing = stream.streaming[sink as usize];
            let message = self.change(id, sequence).ok_or("session")?;
            self.messages.push_back(message);
            return Ok(true);
        }
        let output = if item.data.is_some() {
            let Some(output) = self.destination(id) else {
                return Ok(false);
            };
            Some(output)
        } else {
            None
        };
        if let Some(script) = self.scripts.get_mut(&id) {
            script.pop_front();
        }
        let stream = self.sessions.get_mut(&id).ok_or("session")?;
        stream.input.pop_front();
        let mut data = vec![0; (input.bytes as usize).min(self.cfg.sample)];
        cx.read(
            hw::BusAddr(input.address + u64::from(input.start)),
            &mut data,
        );
        if self.samples.len() == HISTORY {
            self.samples.pop_front();
        }
        self.samples.push_back(Sample {
            session: id,
            index: input.index,
            bytes: input.bytes,
            data,
            timestamp: input.timestamp,
            flags: input.flags,
        });
        let mut packets = Vec::new();
        if output.is_none() {
            packets.push(packet(p::NO_OUTPUT, 0, 1, source, 0, &[1]));
        }
        let words = description(source, &Lease { bytes: 0, ..input }, 0);
        packets.push(packet(command::BUFFER, 1, 5, source, 0, &words));
        self.reply(id, &packets);
        let Some(output) = output else {
            return Ok(true);
        };
        let data = item.data.unwrap_or_default();
        if data.len() > output.size as usize {
            return Err("scripted picture larger than its buffer");
        }
        if !data.is_empty() {
            cx.write(hw::BusAddr(output.address), &data);
        }
        let stream = self.sessions.get_mut(&id).ok_or("session")?;
        let mut flags = 0;
        let mut dropped = None;
        if item.reference {
            flags = fw::READONLY;
            stream.references.push_back(output.address);
            stream.known.insert(output.address);
            if stream.references.len() > self.cfg.references {
                dropped = stream.references.pop_front();
            }
        }
        // A buffer that is queued again needs no notice.
        let dropped = dropped.filter(|a| stream.output.iter().all(|l| l.address != *a));
        let lease = Lease {
            start: 0,
            bytes: data.len() as u32,
            timestamp: input.timestamp,
            ..output
        };
        let mut packets = vec![
            packet(p::PICTURE_TYPE, 0, 1, sink, 0, &[item.kind]),
            packet(p::WORST_COMPRESSION_RATIO, 0, 1, sink, 0, &[2 << 16]),
        ];
        if item.corrupt {
            packets.push(packet(information::DATA_CORRUPT, 2, 0, sink, 0, &[]));
        }
        packets.push(packet(
            command::BUFFER,
            1,
            5,
            sink,
            0,
            &description(sink, &lease, flags),
        ));
        self.reply(id, &packets);
        if let Some(address) = dropped {
            self.unreferenced(id, address);
        }
        Ok(true)
    }
    // Notice that a delivered picture is not a reference any more. It names
    // no queued buffer.
    fn unreferenced(&mut self, session: u32, address: u64) {
        let lease = Lease {
            index: u32::MAX,
            address,
            size: 0,
            start: 0,
            bytes: 0,
            timestamp: 0,
            flags: 0,
        };
        let words = description(RAW, &lease, 0);
        self.reply(session, &[packet(command::BUFFER, 1, 5, RAW, 0, &words)]);
    }
    /// Drop the firmware reference to a picture that is not queued.
    pub fn forget(&mut self, cx: &mut Ctx, session: u32, address: u64) -> bool {
        let Some(stream) = self.sessions.get_mut(&session) else {
            return false;
        };
        let before = stream.references.len();
        stream.references.retain(|a| *a != address);
        if stream.references.len() == before {
            return false;
        }
        self.unreferenced(session, address);
        self.publish(cx);
        true
    }
}
