//! A small assembler for command streams: what a process, well behaved or
//! hostile, puts into an indirect buffer. It shares nothing with the
//! driver's encoder.

use crate::{
    cp::a2d,
    pm4::{event, op, parity},
};

/// Commands under construction.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Stream {
    words: Vec<u32>,
}

fn halves(v: u64) -> [u32; 2] {
    [v as u32, (v >> 32) as u32]
}

impl Stream {
    /// No commands yet.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    /// The dwords so far.
    #[must_use]
    pub fn words(&self) -> &[u32] {
        &self.words
    }
    /// The bytes to put in memory.
    #[must_use]
    pub fn bytes(&self) -> Vec<u8> {
        self.words.iter().flat_map(|w| w.to_le_bytes()).collect()
    }

    /// Any dword, header or not.
    #[must_use]
    pub fn raw(mut self, word: u32) -> Self {
        self.words.push(word);
        self
    }
    /// Any operation with any payload.
    #[must_use]
    pub fn op(mut self, op: u8, payload: &[u32]) -> Self {
        let (o, n) = (u32::from(op), payload.len() as u32);
        let header = 7 << 28 | parity(o) << 23 | o << 16 | parity(n) << 15 | n;
        self.words.push(header);
        self.words.extend(payload);
        self
    }
    /// Write consecutive registers, allowed or not.
    #[must_use]
    pub fn poke(mut self, reg: u32, values: &[u32]) -> Self {
        let n = values.len() as u32;
        let header = 4 << 28 | parity(reg) << 27 | reg << 8 | parity(n) << 7 | n;
        self.words.push(header);
        self.words.extend(values);
        self
    }
    /// `dwords` of padding, header included.
    #[must_use]
    pub fn nop(self, dwords: usize) -> Self {
        self.op(op::NOP, &vec![0; dwords - 1])
    }

    /// The CP writes `values` to memory, past all caches.
    #[must_use]
    pub fn write(self, iova: u64, values: &[u32]) -> Self {
        let mut payload = halves(iova).to_vec();
        payload.extend(values);
        self.op(op::MEM_WRITE, &payload)
    }
    /// The CP copies one dword.
    #[must_use]
    pub fn copy(self, to: u64, from: u64) -> Self {
        let ([a, b], [c, d]) = (halves(to), halves(from));
        self.op(op::MEM_TO_MEM, &[0, a, b, c, d])
    }
    /// The CP stores a register, readable or not.
    #[must_use]
    pub fn peek(self, reg: u32, to: u64) -> Self {
        let [lo, hi] = halves(to);
        self.op(op::REG_TO_MEM, &[reg | 1 << 18, lo, hi])
    }
    fn surface(self, to: u64, from: u64, color: u32) -> Self {
        self.poke(a2d::DEST, &halves(to))
            .poke(a2d::SOURCE, &halves(from))
            .poke(a2d::COLOR, &[color])
    }
    /// A compute shader stores `color` in `dwords` dwords. The data sits in
    /// the shader cache until [`flush`](Self::flush).
    #[must_use]
    pub fn shade(self, to: u64, dwords: u32, color: u32) -> Self {
        self.surface(to, 0, color)
            .op(op::EXEC_CS, &[0, dwords, 1, 1])
    }
    /// A compute shader copies, reading and writing through the shader
    /// cache.
    #[must_use]
    pub fn shade_copy(self, to: u64, from: u64, dwords: u32) -> Self {
        self.surface(to, from, 0)
            .op(op::EXEC_CS, &[0, dwords, 1, 1])
    }
    /// The render backend fills memory. The data sits in the colour cache
    /// until [`flush_color`](Self::flush_color).
    #[must_use]
    pub fn fill(self, to: u64, dwords: u32, color: u32) -> Self {
        self.surface(to, 0, color)
            .poke(a2d::EXTENT, &[dwords - 1])
            .op(op::BLIT, &[3])
    }
    /// Write the colour cache back, then `value` to `iova`.
    #[must_use]
    pub fn flush_color(self, iova: u64, value: u32) -> Self {
        self.timestamp(event::CCU_FLUSH_COLOR_TS, iova, value)
    }
    /// Write the shader cache back, then `value` to `iova`.
    #[must_use]
    pub fn flush(self, iova: u64, value: u32) -> Self {
        self.timestamp(event::CACHE_FLUSH_TS, iova, value)
    }
    /// Event `kind` with a timestamp. Bit 31 of `kind` asks for an
    /// interrupt.
    #[must_use]
    pub fn timestamp(self, kind: u32, iova: u64, value: u32) -> Self {
        let [lo, hi] = halves(iova);
        self.op(op::EVENT_WRITE, &[kind, lo, hi, value])
    }
    /// Event `kind` alone.
    #[must_use]
    pub fn event(self, kind: u32) -> Self {
        self.op(op::EVENT_WRITE, &[kind])
    }
    /// Pretend that submission `value` is done: write to the fence and raise
    /// its interrupt.
    #[must_use]
    pub fn forge_fence(self, fence: u64, value: u32) -> Self {
        self.timestamp(event::CACHE_FLUSH_TS | 1 << 31, fence, value)
    }

    /// Wait until the dword at `iova` is `value`.
    #[must_use]
    pub fn wait_mem(self, iova: u64, value: u32) -> Self {
        let [lo, hi] = halves(iova);
        self.op(op::WAIT_REG_MEM, &[3 | 1 << 4, lo, hi, value, !0, 16])
    }
    /// Wait for the pipeline to drain.
    #[must_use]
    pub fn wait_idle(self) -> Self {
        self.op(op::WAIT_FOR_IDLE, &[])
    }
    /// Call another buffer. `size` goes in unmasked, privilege bit and all.
    #[must_use]
    pub fn call(self, iova: u64, size: u32) -> Self {
        let [lo, hi] = halves(iova);
        self.op(op::INDIRECT_BUFFER, &[lo, hi, size])
    }
    /// Loop forever, making progress all the time, so that the hang detector
    /// stays quiet. `base` is where this stream will be mapped.
    #[must_use]
    pub fn spin(self, base: u64) -> Self {
        let [lo, hi] = halves(base + self.words.len() as u64 * 4);
        self.op(op::INDIRECT_BUFFER_CHAIN, &[lo, hi, 4])
    }
    /// Stop making progress for good: wait for a condition that is never
    /// true.
    #[must_use]
    pub fn stall(self) -> Self {
        // Until (scratch register & 0) != 0.
        self.op(op::WAIT_REG_MEM, &[4, 0x883, 0, 0, 0, 16])
    }
}
