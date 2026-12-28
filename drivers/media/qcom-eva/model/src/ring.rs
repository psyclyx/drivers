//! Firmware side of the shared memory.
use crate::{Check, Model, r};
use hw::BusAddr;
use sim::Ctx;
const SHARED: u64 = 4 << 20;
const WORDS: u32 = 204_800;
pub(crate) const SFR: u64 = SHARED - (1 << 20);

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
            .into_iter()
            .enumerate()
        {
            if cx.read_u32_le(header.offset(4 * i as u64)) != v {
                return Err("queue header");
            }
        }
        let read = cx.read_u32_le(header.offset(48));
        let write = cx.read_u32_le(header.offset(52));
        if read >= WORDS || write >= WORDS {
            return Err("queue index");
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
    fn at(self, i: u32) -> BusAddr {
        self.data.offset(4 * u64::from(i % WORDS))
    }
    fn pop(self, cx: &mut Ctx) -> Check<Option<Vec<u32>>> {
        if self.read == self.write {
            cx.write_u32_le(self.header.offset(32), 1);
            return Ok(None);
        }
        let bytes = cx.read_u32_le(self.at(self.read));
        let n = bytes / 4;
        if !bytes.is_multiple_of(4) || !(8..=2400).contains(&bytes) || n > self.used() {
            return Err("packet size");
        }
        let words = (0..n)
            .map(|i| cx.read_u32_le(self.at(self.read + i)))
            .collect();
        let next = (self.read + n) % WORDS;
        cx.write_u32_le(self.header.offset(32), u32::from(next == self.write));
        cx.write_u32_le(self.header.offset(48), next);
        Ok(Some(words))
    }
    fn push(self, cx: &mut Ctx, words: &[u32]) -> bool {
        if words.len() as u32 >= WORDS - self.used() {
            cx.write_u32_le(self.header.offset(36), 1);
            return false;
        }
        for (i, word) in words.iter().enumerate() {
            cx.write_u32_le(self.at(self.write + i as u32), *word);
        }
        cx.write_u32_le(self.header.offset(36), 0);
        let next = (self.write + words.len() as u32) % WORDS;
        cx.write_u32_le(self.header.offset(52), next);
        true
    }
}
impl Model {
    /// Check the boot registers and the queue table. The value tells whether
    /// all queues are unused.
    pub(crate) fn directory(&self, cx: &Ctx) -> Check<(BusAddr, bool)> {
        let base = self.dma(self.reg(r::UC_REGION_ADDR).into(), SHARED as u32)?;
        if base.0 & 0xf_ffff != 0
            || self.reg(r::UC_REGION_SIZE) != SHARED as u32
            || self.reg(r::QTBL_ADDR) != base.0 as u32
            || self.reg(r::QTBL_INFO) != 1
            || u64::from(self.reg(r::SFR_ADDR)) != base.0 + SFR
            || cx.read_u32_le(base.offset(SFR)) != 1 << 20
            || self.reg(r::DSP_QTBL_ADDR) != 0
            || self.reg(r::DSP_UC_ADDR) != 0
            || self.reg(r::DSP_UC_SIZE) != 0
            || self.reg(r::CPU_ERR_CTL) != 3
            || self.reg(r::SOC_VERSION) == 0
            || self.reg(r::SPARE_0) == 0
        {
            return Err("shared region");
        }
        for (i, v) in [0, 456, 288, 56, 3, 3].into_iter().enumerate() {
            if cx.read_u32_le(base.offset(4 * i as u64)) != v {
                return Err("queue table header");
            }
        }
        let mut label = [0; 8];
        cx.read(base.offset(32), &mut label);
        if label != *b"msm_cvp\0" {
            return Err("queue table name");
        }
        let mut fresh = true;
        for i in 0..3 {
            let ring = Ring::load(cx, base, i)?;
            fresh &= ring.read == 0 && ring.write == 0;
        }
        Ok((base, fresh))
    }
    /// Publish any words in the message or log queue. `false` if there is no
    /// queue or no room.
    pub fn post(&mut self, cx: &mut Ctx, log: bool, words: &[u32]) -> bool {
        let Some(ring) = self
            .base
            .and_then(|base| Ring::load(cx, base, if log { 2 } else { 1 }).ok())
        else {
            return false;
        };
        if !ring.push(cx, words) {
            return false;
        }
        if !log && !self.faults.mute && cx.read_u32_le(ring.header.offset(32)) == 1 {
            self.raise(1 << 2);
        }
        true
    }
    /// Publish a log line.
    pub fn say(&mut self, cx: &mut Ctx, text: &str) -> bool {
        let mut words = vec![0, 0x0210_1005, 2, text.len() as u32, 0, 1];
        words.extend(text.as_bytes().chunks(4).map(|chunk| {
            let mut word = [0; 4];
            word[..chunk.len()].copy_from_slice(chunk);
            u32::from_le_bytes(word)
        }));
        words[0] = words.len() as u32 * 4;
        self.post(cx, true, &words)
    }
    pub(crate) fn publish(&mut self, cx: &mut Ctx) {
        while let Some(words) = self.messages.pop_front() {
            if !self.post(cx, false, &words) {
                self.messages.push_front(words);
                break;
            }
        }
    }
    pub(crate) fn process(&mut self, cx: &mut Ctx) -> Check<()> {
        let base = self.base.ok_or("doorbell without queues")?;
        loop {
            let ring = Ring::load(cx, base, 0)?;
            let Some(words) = ring.pop(cx)? else {
                break;
            };
            if cx.read_u32_le(ring.header.offset(36)) == 1 && !self.faults.mute {
                self.raise(1 << 2);
            }
            self.execute(cx, &words)?;
        }
        self.publish(cx);
        Ok(())
    }
}
