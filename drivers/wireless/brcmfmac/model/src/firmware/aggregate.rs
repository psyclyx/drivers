//! Independent aggregation of completed firmware work. The DMA ring
//! reserves a free slot and never splits an extension across doorbells
//! unless requested by the test.
use super::{BrcmfmacModel, Buffer, Fault, SHARED, addr, half, word};
use sim::Ctx;

impl BrcmfmacModel {
    /// Advertise IPC9 aggregation after firmware boot but before host
    /// ready. Every new firmware instance starts with no advertisement.
    pub fn offer_aggregation(&mut self, flags: u8, tx: u8, rx: u8) {
        assert!(self.running() && self.queues.rings.is_empty());
        self.ram.put(SHARED + 132, u32::from(flags));
        self.ram
            .put(SHARED + 136, u32::from(tx) | u32::from(rx) << 8);
    }
    pub(super) fn check_aggregation(&self) {
        let [flags, modes, txpost, rxpost] = self.ram.word(SHARED + 132).to_le_bytes();
        assert_eq!(modes & !(flags & 0x0e), 0);
        assert_eq!(txpost, 0);
        assert_eq!(rxpost, modes & 2);
        if modes != 0 {
            assert_eq!(self.cfg.version, 9);
        }
    }
    pub(super) fn post_pair(&mut self, id: u16, raw: &[u8]) {
        assert_eq!(id, 1);
        assert_eq!(raw.len(), 32);
        assert_eq!(self.ram.word(SHARED + 132) >> 24, 2);
        assert_eq!(raw[1], 2);
        assert_ne!(word(raw, 8), word(raw, 12));
        for i in 0..2 {
            let ticket = word(raw, 8 + i * 4);
            let bytes = half(raw, 4 + i * 2);
            assert_ne!(ticket, 0);
            assert_ne!(bytes, 0);
            self.queues.rx.push_back(Buffer {
                ticket,
                bytes,
                addr: addr(raw, 16 + i * 8),
            });
        }
    }
    pub(super) fn release_extensions(&mut self, cx: &mut Ctx) {
        if self.fault == Fault::HoldExtension {
            return;
        }
        for id in 3..=4u16 {
            if let Some(tail) = self.queues.extension[usize::from(id)].take() {
                let ring = self.queues.rings.get_mut(&id).unwrap();
                cx.write(ring.slot(), &tail[..usize::from(ring.bytes)]);
                ring.advance();
                let index = ring.index;
                self.device_index(cx, id, index);
                self.status |= 1 << (id - 2);
            }
        }
    }
    pub(super) fn pack(
        &mut self,
        id: u16,
        first: &mut [u8; 40],
        room: bool,
        left: &mut usize,
    ) -> Option<[u8; 40]> {
        let enabled = self.ram.word(SHARED + 132).to_le_bytes()[1];
        let [tx, rx, ..] = self.ram.word(SHARED + 136).to_le_bytes();
        let (kind, count, stride, limit) = match id {
            3 if enabled & 4 != 0 => (0x30, 4, 4, tx),
            4 if enabled & 8 != 0 && short_rx(first) => (0x32, 2, 8, rx),
            _ => return None,
        };
        let limit = if room {
            usize::from(limit)
        } else {
            count.min(usize::from(limit))
        };
        assert!(limit <= count + usize::from(self.queues.rings[&id].bytes) / stride);
        let mut raw = [0; 64];
        raw[0] = kind;
        raw[4..8].copy_from_slice(&[first[1], first[8], first[10], first[11]]);
        let mut entry = *first;
        let mut n = 0;
        loop {
            let at = 8 + n * stride;
            if id == 3 {
                raw[at..at + 4].copy_from_slice(&entry[4..8]);
            } else {
                raw[at] = entry[16];
                raw[at + 1] = (entry[19] >> 3) & 1;
                raw[at + 2..at + 4].copy_from_slice(&entry[14..16]);
                raw[at + 4..at + 8].copy_from_slice(&entry[4..8]);
            }
            n += 1;
            if *left == 0 || n == limit {
                break;
            }
            let Some(&(ring, next)) = self.queues.pending.front() else {
                break;
            };
            if ring != id
                || next[..2] != first[..2]
                || next[8..12] != first[8..12]
                || (id == 4 && !short_rx(&next))
            {
                break;
            }
            entry = self.queues.pending.pop_front().unwrap().1;
            *left -= 1;
        }
        raw[1] = u8::try_from(n).unwrap();
        match self.fault {
            Fault::AggregateCount(count) => raw[1] = count,
            Fault::DuplicateAggregate if n > 1 => {
                let at = 8 + stride - 4;
                raw.copy_within(at..at + 4, at + (n - 1) * stride);
            }
            _ => {}
        }
        first.fill(0);
        first[..24].copy_from_slice(&raw[..24]);
        (n > count).then(|| raw[24..].try_into().unwrap())
    }
}
fn short_rx(item: &[u8; 40]) -> bool {
    item[17] == 0 && half(item, 18) & !0x800 == 0
}
