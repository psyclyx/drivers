//! Build synthetic firmware directories and act on the remote end.
use super::word;
use google_aoc::Kind;

/// Description of one firmware service.
pub struct Entry<'a> {
    /// Endpoint name.
    pub name: &'a str,
    /// Service protocol.
    pub kind: Kind,
    /// Route index.
    pub irq: u8,
    /// Signal ring writes.
    pub push: bool,
    /// Input slot size and count.
    pub up: (u32, u32),
    /// Output slot size and count.
    pub down: (u32, u32),
}
/// Remote region. All methods take the bytes starting at IPC base.
#[derive(Clone, Copy, Debug)]
pub struct Region {
    /// Control fields offset.
    pub header: usize,
    /// Payload offset.
    pub data: usize,
    size: usize,
    slots: usize,
    kind: Kind,
}
fn put(b: &mut [u8], i: usize, v: u32) {
    b[i..i + 4].copy_from_slice(&v.to_le_bytes());
}
impl Region {
    /// Use the dedicated payload store with this service's counters.
    /// The supplied layout and IPC base refer to the same carveout.
    #[must_use]
    pub fn heap(
        mut self,
        layout: google_aoc::heap::Layout,
        area: google_aoc::heap::Area,
        ipc: usize,
    ) -> Option<Self> {
        let window = layout.window(area);
        if self.kind != Kind::Ring || self.size > window.buffer.len as usize {
            return None;
        }
        self.data = window.offset.checked_sub(ipc)?;
        Some(self)
    }
    /// Consume an exact prefix of published output without copying it.
    /// Reject lapped data. Use [Self::recv] to resynchronize instead.
    pub fn consume(&self, b: &mut [u8], n: u32) -> bool {
        if self.kind != Kind::Ring {
            return false;
        }
        let (tx, rx) = self.counts(b);
        let pending = tx.wrapping_sub(rx);
        let h = self.header;
        let pos = word(&b[h + 24..]);
        if n > pending || pending as usize > self.size || pos as usize >= self.size {
            return false;
        }
        let next = (u64::from(pos) + u64::from(n)) % self.size as u64;
        put(b, h + 24, next as u32);
        put(b, h + 16, rx.wrapping_add(n));
        true
    }
    /// Set both cursors and both counters to the same position.
    pub fn set_empty(&self, b: &mut [u8], counter: u32, pos: u32) {
        let h = self.header;
        put(b, h + 12, counter);
        put(b, h + 16, counter);
        put(b, h + 20, pos);
        put(b, h + 24, pos);
    }
    /// Read the producer and consumer counts.
    pub fn counts(&self, b: &[u8]) -> (u32, u32) {
        (word(&b[self.header + 12..]), word(&b[self.header + 16..]))
    }
    /// Emulate a remote queue or ring producer.
    pub fn send(&self, b: &mut [u8], bytes: &[u8]) -> bool {
        let (tx, rx) = self.counts(b);
        let h = self.header;
        let mut pos = word(&b[h + 20..]) as usize;
        let n = match self.kind {
            Kind::Queue => {
                if bytes.len() > u16::MAX as usize
                    || bytes.len() + 8 > self.size
                    || tx.wrapping_sub(rx) as usize >= self.slots
                {
                    return false;
                }
                let start = self.data + tx as usize % self.slots * self.size;
                b[start..start + 8].fill(0);
                b[start..start + 2].copy_from_slice(&(bytes.len() as u16).to_le_bytes());
                b[start + 8..start + 8 + bytes.len()].copy_from_slice(bytes);
                pos = (pos + 1) % self.size;
                1
            }
            Kind::Ring => {
                for &c in bytes {
                    b[self.data + pos] = c;
                    pos = (pos + 1) % self.size;
                }
                bytes.len() as u32
            }
            Kind::Buffer => return false,
        };
        put(b, h + 12, tx.wrapping_add(n));
        put(b, h + 20, pos as u32);
        true
    }
    /// Consume one remote-bound packet or all readable ring output.
    pub fn recv(&self, b: &mut [u8]) -> Option<Vec<u8>> {
        let (tx, rx) = self.counts(b);
        let h = self.header;
        if tx == rx {
            return None;
        }
        let mut pos = word(&b[h + 24..]) as usize;
        let (out, n) = match self.kind {
            Kind::Queue => {
                let start = self.data + rx as usize % self.slots * self.size;
                let len = usize::from(u16::from_le_bytes([b[start], b[start + 1]]));
                assert!(len + 8 <= self.size && b[start + 2..start + 8] == [0; 6]);
                pos = (pos + 1) % self.size;
                (b[start + 8..start + 8 + len].to_vec(), 1)
            }
            Kind::Ring => {
                let n = tx.wrapping_sub(rx);
                let available = (n as usize).min(self.size);
                pos = (pos + ((n as usize - available) % self.size)) % self.size;
                let mut out = Vec::new();
                for _ in 0..available {
                    out.push(b[self.data + pos]);
                    pos = (pos + 1) % self.size;
                }
                (out, n)
            }
            Kind::Buffer => return None,
        };
        put(b, h + 16, rx.wrapping_add(n));
        put(b, h + 24, pos as u32);
        Some(out)
    }
}
/// Pair of independent directions.
pub struct Service {
    /// Remote producer.
    pub up: Region,
    /// Remote consumer.
    pub down: Region,
}
/// A reusable layout, including its pristine firmware publication.
pub struct Layout {
    /// Raw control, descriptor and payload bytes.
    pub bytes: Vec<u8>,
    /// Directions in directory order.
    pub services: Vec<Service>,
}
impl Layout {
    /// Build descriptors with an extended stride to exercise stride handling.
    pub fn new(entries: &[Entry<'_>]) -> Self {
        let mut bytes = vec![0; 144 + 96 * entries.len()];
        let mut services = vec![];
        for (offset, value) in [
            (0, 0xa0c0_0a0c),
            (4, 12),
            (8, 3),
            (12, 1),
            (16, 6),
            (20, 7),
            (24, entries.len() as u32),
            (28, 96),
            (32, 144),
            (132, 88),
            (136, 1),
        ] {
            put(&mut bytes, offset, value);
        }
        for (i, e) in entries.iter().enumerate() {
            let start = 144 + i * 96;
            assert!(e.name.len() < 32);
            bytes[start..start + e.name.len()].copy_from_slice(e.name.as_bytes());
            let kind = match e.kind {
                Kind::Queue => 0,
                Kind::Ring => 1,
                Kind::Buffer => 2,
            };
            put(
                &mut bytes,
                start + 32,
                kind << 16 | u32::from(e.irq) << 19 | u32::from(e.push) << 24,
            );
            let mut region = |header, (size, slots): (u32, u32)| {
                let data = bytes.len();
                let len = (size * slots) as usize;
                bytes.resize((data + len).next_multiple_of(4), 0);
                put(&mut bytes, header, data as u32);
                put(&mut bytes, header + 4, size);
                put(&mut bytes, header + 8, slots);
                Region {
                    header,
                    data,
                    size: size as usize,
                    slots: slots as usize,
                    kind: e.kind,
                }
            };
            services.push(Service {
                up: region(start + 36, e.up),
                down: region(start + 64, e.down),
            });
        }
        Self { bytes, services }
    }
    /// Publish into an IPC mapping.
    pub fn publish(&self, b: &mut [u8]) {
        b[..self.bytes.len()].copy_from_slice(&self.bytes);
    }
}
