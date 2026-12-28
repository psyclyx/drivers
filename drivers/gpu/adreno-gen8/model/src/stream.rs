//! User command streams.
use adreno_gen8::pm4;

/// What a stream's `CP_NOP` stands for, if its first payload word says so:
/// the model has no shader core.
pub(crate) const WORK: u32 = 0x574f_524b;
pub(crate) const DRAW: u32 = 0x4452_4157;
pub(crate) const HANG: u32 = 0x4841_4e47;
pub(crate) const SPIN: u32 = 0x5350_494e;
/// The same for the visibility thread.
pub(crate) const BIN: u32 = 0x5649_535f;
pub(crate) const BINNING: u32 = 0x5649_534e;

/// Builds a stream.
#[derive(Debug, Clone, Default)]
pub struct Stream(Vec<u32>);

impl Stream {
    /// An empty one.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    fn op(mut self, opcode: u8, payload: &[u32]) -> Self {
        self.0.push(pm4::type7(opcode, payload.len() as u16));
        self.0.extend(payload);
        self
    }
    /// The command processor stores a word at once.
    #[must_use]
    pub fn store(self, va: u64, value: u32) -> Self {
        self.op(pm4::CP_MEM_WRITE, &[va as u32, (va >> 32) as u32, value])
    }
    /// A draw stores a word. It stays in the thread's cache until that is
    /// cleaned.
    #[must_use]
    pub fn draw(self, va: u64, value: u32) -> Self {
        self.op(pm4::CP_NOP, &[DRAW, va as u32, (va >> 32) as u32, value])
    }
    /// Draws that take this long.
    #[must_use]
    pub fn work(self, nanos: u32) -> Self {
        self.op(pm4::CP_NOP, &[WORK, nanos])
    }
    /// The visibility pass stores a word, into the cache of its thread.
    #[must_use]
    pub fn bin(self, va: u64, value: u32) -> Self {
        self.op(pm4::CP_NOP, &[BIN, va as u32, (va >> 32) as u32, value])
    }
    /// A visibility pass that takes this long.
    #[must_use]
    pub fn binning(self, nanos: u32) -> Self {
        self.op(pm4::CP_NOP, &[BINNING, nanos])
    }
    /// A draw that never ends.
    #[must_use]
    pub fn hang(self) -> Self {
        self.op(pm4::CP_NOP, &[HANG])
    }
    /// A loop that never ends and always moves.
    #[must_use]
    pub fn spin(self) -> Self {
        self.op(pm4::CP_NOP, &[SPIN])
    }
    /// Write a register, by number.
    #[must_use]
    pub fn register(mut self, number: u32, value: u32) -> Self {
        self.0.extend([pm4::type4(number, 1), value]);
        self
    }
    /// Any packet.
    #[must_use]
    pub fn packet(self, opcode: u8, payload: &[u32]) -> Self {
        self.op(opcode, payload)
    }
    /// Any word.
    #[must_use]
    pub fn raw(mut self, word: u32) -> Self {
        self.0.push(word);
        self
    }
    /// Run a second-level stream.
    #[must_use]
    pub fn call(self, va: u64, dwords: u32) -> Self {
        let to = [va as u32, (va >> 32) as u32, dwords];
        self.op(pm4::CP_INDIRECT_BUFFER, &to)
    }
    /// The words so far.
    #[must_use]
    pub fn words(&self) -> &[u32] {
        &self.0
    }
    /// The same as bytes.
    #[must_use]
    pub fn bytes(&self) -> Vec<u8> {
        self.0.iter().flat_map(|w| w.to_le_bytes()).collect()
    }
}
