//! Firmware side of the fixed Linux OX queue directory.
use crate::{Check, Model, Seen, r};
use hw::BusAddr;
use sim::Ctx;
use vidc_hfi::{MessageId, Opcode};
const SHARED: u64 = 3 << 20;
const WORDS: u32 = 204_800;
const LAST: u64 = SHARED - 4096;

#[derive(Clone, Copy)]
struct Ring {
    header: BusAddr,
    data: BusAddr,
    read: u32,
    write: u32,
}
impl Ring {
    fn load(cx: &Ctx, base: BusAddr, q: u32) -> Check<Self> {
        let header = base.offset(288 + 56 * u64::from(q));
        let data = base.offset(456 + 819_200 * u64::from(q));
        for (i, v) in [1, data.0 as u32, 0x0101_0000 | q, WORDS, 0]
            .iter()
            .enumerate()
        {
            if cx.read_u32_le(header.offset(4 * i as u64)) != *v {
                return Err("invalid queue directory entry");
            }
        }
        let read = cx.read_u32_le(header.offset(48));
        let write = cx.read_u32_le(header.offset(52));
        if read >= WORDS || write >= WORDS {
            return Err("queue pointer out of range");
        }
        Ok(Self {
            header,
            data,
            read,
            write,
        })
    }
    fn used(self) -> u32 {
        (WORDS + self.write - self.read) % WORDS
    }
    fn addr(self, i: u32) -> BusAddr {
        self.data.offset(4 * u64::from(i % WORDS))
    }
    fn read_packet(self, cx: &mut Ctx) -> Check<Option<Vec<u32>>> {
        if self.read == self.write {
            cx.write_u32_le(self.header.offset(32), 1);
            return Ok(None);
        }
        let bytes = cx.read_u32_le(self.addr(self.read));
        let n = bytes / 4;
        if !bytes.is_multiple_of(4) || !(8..=1024).contains(&bytes) || n > self.used() {
            return Err("bad packet boundary");
        }
        let packet = (0..n)
            .map(|i| cx.read_u32_le(self.addr(self.read + i)))
            .collect();
        let next = (self.read + n) % WORDS;
        cx.write_u32_le(self.header.offset(32), u32::from(next == self.write));
        cx.write_u32_le(self.header.offset(48), next);
        Ok(Some(packet))
    }
    fn write_packet(self, cx: &mut Ctx, words: &[u32]) -> Check<bool> {
        if words.is_empty() || words.len() >= WORDS as usize {
            return Err("invalid response size");
        }
        if words.len() as u32 >= WORDS - self.used() {
            cx.write_u32_le(self.header.offset(36), 1);
            return Ok(false);
        }
        for (i, &word) in words.iter().enumerate() {
            cx.write_u32_le(self.addr(self.write + i as u32), word);
        }
        cx.write_u32_le(self.header.offset(36), 0);
        cx.write_u32_le(
            self.header.offset(52),
            (self.write + words.len() as u32) % WORDS,
        );
        Ok(true)
    }
}
impl Model {
    pub(super) fn directory(&self, cx: &Ctx) -> Check<(BusAddr, bool)> {
        let base = self.dma(self.reg(r::UC_REGION_ADDR), SHARED as u32)?;
        if base.0 & 4095 != 0
            || self.reg(r::UC_REGION_SIZE) != SHARED as u32
            || self.reg(r::QTBL_ADDR) != base.0 as u32
            || self.reg(r::QTBL_INFO) != 1
            || u64::from(self.reg(r::SFR_ADDR)) != base.0 + LAST
            || cx.read_u32_le(base.offset(LAST)) != 4096
        {
            return Err("invalid shared region");
        }
        for (i, &v) in [0, 456, 288, 56, 3, 3].iter().enumerate() {
            if cx.read_u32_le(base.offset(4 * i as u64)) != v {
                return Err("invalid table header");
            }
        }
        let mut label = [0; 13];
        cx.read(base.offset(32), &mut label);
        if label != *b"msm_v4l2_vidc" {
            return Err("invalid table name");
        }
        let mut fresh = true;
        for i in 0..3 {
            let ring = Ring::load(cx, base, i)?;
            fresh &= ring.read == 0 && ring.write == 0;
        }
        if self.reg(r::MMAP_ADDR) != 0 {
            let area = base.offset(SHARED - 8192);
            let count = cx.read_u32_le(area);
            if self.reg(r::MMAP_ADDR) != area.0 as u32
                || !(1..=255).contains(&count)
                || cx.read_u32_le(area.offset(4)) != area.0 as u32 + 8
            {
                return Err("invalid trace table");
            }
            for i in 0..count {
                let p = area.offset(8 + u64::from(i) * 16);
                let (addr, pa, n) = (
                    cx.read_u32_le(p),
                    cx.read_u32_le(p.offset(4)),
                    cx.read_u32_le(p.offset(8)),
                );
                if addr == 0
                    || pa == 0
                    || n == 0
                    || (addr | pa | n) & 4095 != 0
                    || cx.read_u32_le(p.offset(12)) != 0
                {
                    return Err("invalid trace range");
                }
            }
        }
        Ok((base, fresh))
    }
    fn ring(&self, cx: &Ctx, q: u32) -> Check<Ring> {
        Ring::load(cx, self.base.ok_or("no directory")?, q)
    }
    /// Publish an arbitrary wire packet, including malformed data. Returns
    /// false if no such queue is available or there is insufficient space.
    pub fn post(&mut self, cx: &mut Ctx, debug: bool, data: &[u32]) -> bool {
        let Ok(ring) = self.ring(cx, if debug { 2 } else { 1 }) else {
            return false;
        };
        if ring.write_packet(cx, data) != Ok(true) {
            return false;
        }
        // Sequence changes hold decoded pictures until CONTINUE, including
        // sequence reports injected as raw property lists.
        if !debug
            && let &[_, id, sid, event, _, _, ..] = data
            && id == MessageId::Event as u32
            && event == vidc_hfi::EventId::Sequence as u32
            && let Some(session) = self.sessions.get_mut(&sid)
        {
            session.awaiting_continue = true;
        }
        if !debug && !self.faults.mute && cx.read_u32_le(ring.header.offset(32)) == 1 {
            self.irq(4);
        }
        true
    }
    /// Publish a firmware debug string, padded to a whole number of words.
    pub fn report(&mut self, cx: &mut Ctx, kind: u32, time: u64, bytes: &[u8]) -> bool {
        if bytes.len() > 12 * 1024 - 24 {
            return false;
        }
        let mut words = vec![
            0,
            MessageId::Debug as u32,
            kind,
            bytes.len() as u32,
            (time >> 32) as u32,
            time as u32,
        ];
        for chunk in bytes.chunks(4) {
            let mut word = [0; 4];
            word[..chunk.len()].copy_from_slice(chunk);
            words.push(u32::from_le_bytes(word));
        }
        words[0] = words.len() as u32 * 4;
        self.post(cx, true, &words)
    }
    pub(super) fn reply(&mut self, id: MessageId, body: &[u32]) {
        if self.faults.drop == Some(id) {
            self.faults.drop = None;
            return;
        }
        let mut words = vec![8 + 4 * body.len() as u32, id as u32];
        words.extend_from_slice(body);
        self.messages.push_back(words);
    }
    pub(super) fn publish(&mut self, cx: &mut Ctx) {
        while let Some(packet) = self.messages.pop_front() {
            if !self.post(cx, false, &packet) {
                self.messages.push_front(packet);
                break;
            }
        }
    }
    pub(super) fn process(&mut self, cx: &mut Ctx) -> Check<()> {
        loop {
            let ring = self.ring(cx, 0)?;
            let Some(packet) = ring.read_packet(cx)? else {
                break;
            };
            if cx.read_u32_le(ring.header.offset(36)) == 1 && !self.faults.mute {
                self.irq(4);
            }
            let opcode = Opcode::from_raw(packet[1]).ok_or("unknown opcode")?;
            let fields = &packet[2..];
            self.commands.push(Seen {
                opcode,
                fields: fields.to_vec(),
            });
            self.execute(cx, opcode, fields)?;
            if opcode == Opcode::Init && !self.initialized {
                // Drop commands queued behind an unsuccessful system initialization.
                cx.write_u32_le(ring.header.offset(48), ring.write);
                cx.write_u32_le(ring.header.offset(32), 1);
                break;
            }
        }
        self.publish(cx);
        Ok(())
    }
}
