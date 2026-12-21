//! I²C targets with byte indices and fixed-width registers.
use crate::Target;
use hw::Instant;
/// Register behavior for [`Indexed`]. Implementations supply wire bytes
/// in transmission order, keeping byte order and side effects local to
/// the model. A word transfer calls each hook exactly once per word.
pub trait Registers<const N: usize>: 'static {
    /// Read one register on the first byte of a read.
    fn read(&mut self, address: u8) -> [u8; N];
    /// Commit one complete register on the last byte of a write. Return ACK.
    fn write(&mut self, address: u8, value: [u8; N]) -> bool;
    /// Index after a complete word. Override for a FIFO.
    fn next(&self, address: u8) -> u8 {
        address.wrapping_add(1)
    }
    /// Active interrupt output.
    fn irq_asserted(&self) -> bool {
        false
    }
    /// Update timed events.
    fn tick(&mut self, _now: Instant) -> Option<Instant> {
        None
    }
}
/// Handle START, index writes, repeated START, register-width framing
/// and auto-increment for a register device. A partial write is dropped
/// on STOP or repeated START.
pub struct Indexed<D, const N: usize = 1> {
    /// Device state, accessible to test stimuli and assertions.
    pub device: D,
    ptr: u8,
    lane: usize,
    index: bool,
    word: [u8; N],
}
impl<D: Registers<N>, const N: usize> Indexed<D, N> {
    /// Attach a device, initially addressing register 0.
    pub fn new(device: D) -> Self {
        const {
            assert!(N > 0);
        }
        Self {
            device,
            ptr: 0,
            lane: 0,
            index: false,
            word: [0; N],
        }
    }
    fn advance(&mut self) -> bool {
        self.lane += 1;
        if self.lane == N {
            self.lane = 0;
            self.ptr = self.device.next(self.ptr);
            true
        } else {
            false
        }
    }
}
impl<D: Registers<N>, const N: usize> Target for Indexed<D, N> {
    fn start(&mut self, read: bool) -> bool {
        self.index = !read;
        self.lane = 0;
        true
    }
    fn write(&mut self, byte: u8) -> bool {
        if self.index {
            self.ptr = byte;
            self.index = false;
            return true;
        }
        let reg = self.ptr;
        self.word[self.lane] = byte;
        !self.advance() || self.device.write(reg, self.word)
    }
    fn read(&mut self) -> u8 {
        if self.lane == 0 {
            self.word = self.device.read(self.ptr);
        }
        let value = self.word[self.lane];
        self.advance();
        value
    }
    fn stop(&mut self) {
        self.lane = 0;
    }
    fn irq_asserted(&self) -> bool {
        self.device.irq_asserted()
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.device.tick(now)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[derive(Default)]
    struct File {
        writes: Vec<(u8, u16)>,
        reads: Vec<u8>,
    }
    impl Registers<2> for File {
        fn read(&mut self, address: u8) -> [u8; 2] {
            self.reads.push(address);
            [address, !address]
        }
        fn write(&mut self, address: u8, value: [u8; 2]) -> bool {
            if address == 3 {
                return false;
            }
            self.writes.push((address, u16::from_be_bytes(value)));
            true
        }
    }
    #[test]
    fn words() {
        let mut t = Indexed::new(File::default());
        t.start(false);
        for byte in [0xff, 1, 2, 3, 4, 5] {
            assert!(t.write(byte));
        }
        t.stop();
        assert_eq!(t.device.writes, [(255, 258), (0, 772)]);
        t.start(false);
        assert!(t.write(3));
        assert!(t.write(1));
        assert!(!t.write(2));
        t.start(false);
        assert!(t.write(4));
        assert!(t.write(0));
        t.start(true);
        assert_eq!([t.read(), t.read(), t.read()], [4, 251, 5]);
        assert_eq!(t.device.reads, [4, 5]);
        assert_eq!(t.device.writes.len(), 2);
    }
}
