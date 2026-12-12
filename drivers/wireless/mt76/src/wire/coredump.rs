//! A firmware core dump (`mt7921_coredump_work()`): when the WM firmware
//! asserts it streams its memory to the host as unsolicited
//! `MCU_EVENT_COREDUMP` events; the host strips each event's header and
//! concatenates the payloads, up to `MT76_CONNAC_COREDUMP_SZ`, then resets
//! the device. Here the concatenation goes into the caller's buffer, with
//! Linux's rule for a fragment that does not fit (dropped, the dump
//! continues).

use super::mcu::RXD_LEN;

/// `MT76_CONNAC_COREDUMP_SZ`: Linux's dump buffer.
pub const MT76_CONNAC_COREDUMP_SZ: usize = 1300 * 1024;

/// A dump being collected into `buf`.
#[derive(Debug)]
pub struct Coredump<'a> {
    buf: &'a mut [u8],
    len: usize,
    fragments: u32,
    dropped: u32,
}

impl<'a> Coredump<'a> {
    /// Collect into `buf` (at most [`MT76_CONNAC_COREDUMP_SZ`] of it).
    pub fn new(buf: &'a mut [u8]) -> Self {
        let n = buf.len().min(MT76_CONNAC_COREDUMP_SZ);
        Self {
            buf: &mut buf[..n],
            len: 0,
            fragments: 0,
            dropped: 0,
        }
    }

    /// Add one `MCU_EVENT_COREDUMP` event (header included). Returns
    /// whether its payload was kept; one that would overflow the buffer is
    /// dropped and counted, as Linux does.
    pub fn push(&mut self, event: &[u8]) -> bool {
        let body = event.get(RXD_LEN..).unwrap_or(&[]);
        self.fragments += 1;
        let end = self.len + body.len();
        if end > self.buf.len() {
            self.dropped += 1;
            return false;
        }
        self.buf[self.len..end].copy_from_slice(body);
        self.len = end;
        true
    }

    /// The dump so far.
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }
    /// Fragments seen.
    #[must_use]
    pub const fn fragments(&self) -> u32 {
        self.fragments
    }
    /// Fragments dropped for lack of room.
    #[must_use]
    pub const fn dropped(&self) -> u32 {
        self.dropped
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    #[test]
    fn strips_headers_and_drops_what_does_not_fit() {
        let mut buf = [0u8; 10];
        let mut d = Coredump::new(&mut buf);
        let mut ev = vec![0u8; RXD_LEN];
        ev.extend_from_slice(b"abcdef");
        assert!(d.push(&ev));
        assert!(!d.push(&ev));
        ev.truncate(RXD_LEN + 4);
        assert!(d.push(&ev));
        assert_eq!(d.bytes(), b"abcdefabcd");
        assert_eq!((d.fragments(), d.dropped()), (3, 1));
        assert!(d.push(&[1, 2, 3]));
        assert_eq!(d.bytes().len(), 10);
    }

    proptest! {
        #[test]
        fn kept_bytes_are_the_kept_payloads_in_order(
            cap in 0usize..300,
            evs in proptest::collection::vec(proptest::collection::vec(any::<u8>(), 0..120), 0..8),
        ) {
            let mut buf = vec![0u8; cap];
            let mut d = Coredump::new(&mut buf);
            let mut want: Vec<u8> = Vec::new();
            for e in &evs {
                let body = e.get(RXD_LEN..).unwrap_or(&[]);
                let fits = want.len() + body.len() <= cap;
                prop_assert_eq!(d.push(e), fits);
                if fits {
                    want.extend_from_slice(body);
                }
            }
            prop_assert_eq!(d.bytes(), &want[..]);
        }
    }
}
