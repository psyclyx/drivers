//! Bounded membership of byte-sized protocol identifiers.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub(crate) struct Bits([u64; 4]);
impl Bits {
    pub(crate) fn contains(self, id: u8) -> bool {
        self.0[usize::from(id / 64)] & (1u64 << (id % 64)) != 0
    }
    pub(crate) fn insert(&mut self, id: u8) -> bool {
        let word = &mut self.0[usize::from(id / 64)];
        let mask = 1u64 << (id % 64);
        let new = *word & mask == 0;
        *word |= mask;
        new
    }
    pub(crate) fn remove(&mut self, id: u8) {
        self.0[usize::from(id / 64)] &= !(1u64 << (id % 64));
    }
    pub(crate) fn any(self) -> bool {
        self.0 != [0; 4]
    }
}
