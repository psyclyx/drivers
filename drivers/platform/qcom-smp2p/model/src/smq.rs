//! SMQ peer for software bus tests. The peer owns the consumer of the
//! first half and the producer of the second. It does not parse payloads.

use qcom_smem::Item;
use sim::Bus;

/// Two adjacent channels with a common block count.
pub struct Endpoint {
    item: Item,
    half: usize,
    count: usize,
    sent: usize,
    free: usize,
}

impl Endpoint {
    /// Borrow the device view of an existing SMEM item.
    pub fn new(item: Item) -> Self {
        let half = item.len() / 2;
        let count = (half - 40) / 136;
        assert!((2..65535).contains(&count));
        let sent = 8 + count * 128;
        let free = sent + 16 + count * 4;
        Self {
            item,
            half,
            count,
            sent,
            free,
        }
    }
    fn get(&self, b: &Bus, word: usize) -> u32 {
        b.read_u32_le(self.item.bus_addr().offset(word as u64))
    }
    fn put(&self, b: &mut Bus, word: usize, value: u32) {
        b.write_u32_le(self.item.bus_addr().offset(word as u64), value);
    }
    /// Firmware offers its two halves or publishes a replacement producer.
    pub fn offer(&self, b: &mut Bus, epoch: u32) {
        let addr = self.item.bus_addr();
        b.write(addr.offset(1), &[1]);
        b.write(addr.offset(self.half as u64), &[1]);
        let rx = self.half + self.sent;
        for (base, magic) in [(self.free, 0xff00_ff02), (rx, 0xff00_ff01)] {
            self.put(b, base, magic);
            self.put(b, base + 4, epoch);
            self.put(b, base + 8, 0);
            self.put(b, base + 12, 0);
        }
    }
    /// Synchronize the consumer to the host's current producer generation.
    pub fn acknowledge(&self, b: &mut Bus) {
        self.put(b, self.free + 4, self.get(b, self.sent + 4));
        self.put(b, self.free + 8, 0);
        self.put(b, self.free + 12, 0);
    }
    /// Current host-owned magic and epoch of both directions.
    pub fn local(&self, b: &Bus) -> [(u32, u32); 2] {
        [self.sent, self.half + self.free].map(|base| (self.get(b, base), self.get(b, base + 4)))
    }
    /// Publish a message descriptor verbatim, including malformed fields.
    pub fn inject(&self, b: &mut Bus, first: u16, count: u16) {
        let base = self.half + self.sent;
        let write = self.get(b, base + 8) as usize;
        let next = (write + 1) % self.count;
        assert_ne!(next, self.get(b, self.half + self.free + 8) as usize);
        self.put(
            b,
            base + 16 + write * 4,
            (u32::from(count) << 16) | u32::from(first),
        );
        self.put(b, base + 8, next as u32);
    }
    /// Post a whole number of initialized blocks.
    pub fn post(&self, b: &mut Bus, first: u16, data: &[u8]) {
        assert!(!data.is_empty() && data.len().is_multiple_of(128));
        let count = data.len() / 128;
        assert!(usize::from(first) + count <= self.count);
        let offset = self.half + 8 + usize::from(first) * 128;
        b.write(self.item.bus_addr().offset(offset as u64), data);
        self.inject(b, first, count as u16);
    }
    /// Read a host message while retaining ownership of its blocks.
    pub fn take(&self, b: &mut Bus) -> Option<(u16, Vec<u8>)> {
        let read = self.get(b, self.free + 8) as usize;
        if read == self.get(b, self.sent + 8) as usize {
            return None;
        }
        let word = self.get(b, self.sent + 16 + read * 4);
        let count = (word >> 16) as usize;
        let first = word as u16;
        assert!(count > 0 && usize::from(first) + count <= self.count);
        let mut data = vec![0; count * 128];
        let offset = 8 + 128 * usize::from(first);
        b.read(self.item.bus_addr().offset(offset as u64), &mut data);
        self.put(b, self.free + 8, ((read + 1) % self.count) as u32);
        Some((first, data))
    }
    /// Return a block ID. May also be used to inject a bad release.
    pub fn release(&self, b: &mut Bus, first: u16) {
        let write = self.get(b, self.free + 12) as usize;
        let next = (write + 1) % self.count;
        assert_ne!(next, self.get(b, self.sent + 12) as usize);
        self.put(b, self.free + 16 + 4 * write, u32::from(first));
        self.put(b, self.free + 12, next as u32);
    }
    /// Consume one block ID released by the host.
    pub fn returned(&self, b: &mut Bus) -> Option<u16> {
        let base = self.half + self.sent;
        let read = self.get(b, base + 12) as usize;
        if read == self.get(b, self.half + self.free + 12) as usize {
            return None;
        }
        let word = self.get(b, self.half + self.free + 16 + read * 4);
        assert!(word < self.count as u32);
        self.put(b, base + 12, ((read + 1) % self.count) as u32);
        Some(word as u16)
    }
}
