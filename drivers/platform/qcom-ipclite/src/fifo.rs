//! The arithmetic of a queue: free bytes, filled bytes and the next index
//! (`ipcmem_tx_avail()`, `ipcmem_rx_avail()`, `ipcmem_rx_advance()`).
use crate::layout::QUEUE_LEN;

/// `FIFO_FULL_RESERVE`: a full queue must not look like an empty one.
const RESERVE: u32 = 8;
/// Bytes of a message.
pub(crate) const MESSAGE: u32 = 8;

/// Both sides move by whole messages only. Anything else was not written by
/// a sane processor.
pub(crate) const fn sane(index: u32) -> bool {
    index < QUEUE_LEN && index.is_multiple_of(MESSAGE)
}

/// Bytes to read.
pub(crate) const fn filled(head: u32, tail: u32) -> u32 {
    if head < tail {
        QUEUE_LEN - tail + head
    } else {
        head - tail
    }
}

/// Is there room for a message?
pub(crate) const fn has_room(head: u32, tail: u32) -> bool {
    QUEUE_LEN - filled(head, tail) >= RESERVE + MESSAGE
}

/// The index one message on.
pub(crate) const fn next(index: u32) -> u32 {
    (index + MESSAGE) % QUEUE_LEN
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    extern crate std;
    use std::collections::VecDeque;

    proptest! {
        /// Against a queue of values, started anywhere.
        #[test]
        fn like_a_queue(start in 0..QUEUE_LEN / 8, ops in prop::collection::vec(0u32..1200, 1..12)) {
            let (mut head, mut tail) = (start * 8, start * 8);
            let mut like = VecDeque::new();
            for (i, n) in ops.into_iter().enumerate() {
                for k in 0..n {
                    if i % 2 == 0 {
                        prop_assert_eq!(has_room(head, tail), like.len() < 1023);
                        if has_room(head, tail) {
                            like.push_back(head);
                            head = next(head);
                        }
                    } else {
                        prop_assert_eq!(filled(head, tail) >= MESSAGE, !like.is_empty());
                        if let Some(at) = like.pop_front() {
                            prop_assert_eq!(at, tail, "message {}", k);
                            tail = next(tail);
                        }
                    }
                    prop_assert!(sane(head) && sane(tail));
                    prop_assert_eq!(filled(head, tail) as usize, like.len() * 8);
                }
            }
        }
    }
}
