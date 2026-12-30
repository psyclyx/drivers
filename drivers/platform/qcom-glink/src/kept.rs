//! What the two sides have agreed, in an SMEM item of its own. The peer goes on running when its
//! controller here ends, and takes no second VERSION. Whoever comes next continues from here.
//!
//! There are two copies, and the older one is written over. A copy counts if its sum is right.
use crate::{memory::Memory, wire::VERSION};

const COPIES: usize = 2;
/// Sum, number, version, TX head, RX tail, features.
pub(crate) const FRONT: usize = 6;
const MAGIC: u32 = 0x6b65_7074 ^ VERSION as u32;

/// Bytes of an item for this many words.
pub(crate) const fn size(words: usize) -> usize {
    COPIES * words * 4
}
fn sum(words: impl Iterator<Item = u32>) -> u32 {
    words.fold(MAGIC, |s, w| s.rotate_left(5) ^ w.wrapping_mul(0x9e37_79b1))
}
/// Both copies in this item.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Kept {
    pub(crate) at: usize,
    pub(crate) words: usize,
    /// Of the last copy.
    pub(crate) number: u32,
}
impl Kept {
    fn copy(&self, number: u32) -> usize {
        self.at + number as usize % COPIES * self.words * 4
    }
    fn good(&self, m: &impl Memory, copy: usize) -> Option<u32> {
        let word = |i: usize| m.word(copy + i * 4);
        let good = word(0) == sum((1..self.words).map(word));
        good.then(|| word(1))
    }
    /// Where the newest good copy is.
    pub(crate) fn newest(&mut self, m: &impl Memory) -> Option<usize> {
        let [a, b] = [0, 1].map(|n| self.good(m, self.copy(n)));
        let number = match (a, b) {
            (Some(a), Some(b)) if a.wrapping_sub(b) < u32::MAX / 2 => a,
            (_, Some(b)) => b,
            (Some(a), None) => a,
            (None, None) => return None,
        };
        self.number = number;
        Some(self.copy(number))
    }
    /// Nobody has agreed on anything.
    pub(crate) fn clear(&mut self, m: &mut impl Memory) {
        for n in 0..COPIES as u32 {
            let copy = self.copy(n);
            let now = m.word(copy);
            let right = sum((1..self.words).map(|i| m.word(copy + i * 4)));
            if now == right {
                m.put(copy, !right);
            }
        }
    }
    /// Write the next copy. `word` gives all but the sum and the number.
    pub(crate) fn save(&mut self, m: &mut impl Memory, word: impl Fn(usize) -> u32) {
        self.number = self.number.wrapping_add(1);
        let (copy, number) = (self.copy(self.number), self.number);
        let word = |i| if i == 1 { number } else { word(i) };
        // Not good until the end.
        m.put(copy, !sum((1..self.words).map(word)));
        for i in 1..self.words {
            m.put(copy + i * 4, word(i));
        }
        m.put(copy, sum((1..self.words).map(word)));
    }
}
