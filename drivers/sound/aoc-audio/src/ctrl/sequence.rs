//! Prevent a delayed reply from matching a new command after sequence wrap.
use aoc_command::Header;

/// Last command sent without a definitive reply. A newer send replaces
/// this record but cannot reuse its counter within the same boot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pending {
    /// A transport failure interrupted publication. Delivery is unknown.
    Sending(Header),
    /// The queue accepted the command. The remote effect is unknown.
    Waiting(Header),
}
impl Pending {
    /// Original command, including its service-local counter.
    pub const fn request(self) -> Header {
        match self {
            Self::Sending(h) | Self::Waiting(h) => h,
        }
    }
}

/// Keep one bit per counter, independent of firmware command sizes.
/// A matching reply releases the current counter. Abandoned commands
/// cannot be correlated after their header is replaced.
pub(super) struct Sequence {
    used: [u64; 4],
    pub(super) next: u8,
    pub(super) pending: Option<Pending>,
}
impl Sequence {
    pub(super) const fn new() -> Self {
        Self {
            used: [0; 4],
            next: 0,
            pending: None,
        }
    }
    fn bit(counter: u8) -> (usize, u64) {
        (usize::from(counter / 64), 1u64 << (counter % 64))
    }
    /// Search the end of the current word, then four complete words
    /// ending with its prefix. The protocol has exactly 256 counters.
    pub(super) fn available(&self) -> Option<u8> {
        let first = usize::from(self.next / 64);
        let mut free = !self.used[first] & (u64::MAX << (self.next % 64));
        for offset in 0..=4 {
            let index = (first + offset) % 4;
            if offset != 0 {
                free = !self.used[index];
            }
            if free != 0 {
                return Some(index as u8 * 64 + free.trailing_zeros() as u8);
            }
        }
        None
    }
    pub(super) fn count(&self) -> u16 {
        self.used.iter().map(|word| word.count_ones() as u16).sum()
    }
    pub(super) fn sending(&mut self, request: Header) {
        let (word, bit) = Self::bit(request.counter);
        self.used[word] |= bit;
        self.next = request.counter.wrapping_add(1);
        self.pending = Some(Pending::Sending(request));
    }
    pub(super) fn resolve(&mut self) {
        if let Some(old) = self.pending.take() {
            let (word, bit) = Self::bit(old.request().counter);
            self.used[word] &= !bit;
        }
    }
    pub(super) fn drained(&mut self, bytes: &[u8]) {
        if let Some(old) = self.pending
            && let Ok(packet) = aoc_command::Packet::parse(bytes)
            && packet.header.matches(old.request())
        {
            self.resolve();
        }
    }
}
#[cfg(kani)]
#[kani::proof]
#[kani::unwind(6)]
fn selection_and_resolution() {
    let mut seq = Sequence {
        used: kani::any(),
        next: kani::any(),
        pending: None,
    };
    let prior = seq.used;
    if let Some(id) = seq.available() {
        let (word, bit) = Sequence::bit(id);
        assert_eq!(prior[word] & bit, 0);
        seq.sending(Header::command(id, 1, 0).unwrap());
        assert_ne!(seq.used[word] & bit, 0);
        seq.resolve();
        for (i, old) in prior.into_iter().enumerate() {
            assert_eq!(seq.used[i], old);
        }
        assert_eq!(seq.next, id.wrapping_add(1));
    } else {
        for word in prior {
            assert_eq!(word, u64::MAX);
        }
    }
}
