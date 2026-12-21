//! Native BAM descriptor execution. Decode the raw DMA bytes without
//! sharing the driver's FIFO or command parsers.
use crate::{Fault, Target};
use dma::bam::Flags;
use hw::BusAddr;
use sim::Ctx;

#[derive(Default)]
pub(crate) struct Channel {
    pub(crate) ctrl: u32,
    pub(crate) halt: u32,
    pub(crate) status: u32,
    pub(crate) enable: u32,
    pub(crate) base: u64,
    pub(crate) size: u16,
    pub(crate) threshold: u32,
    pub(crate) head: u16,
    pub(crate) tail: u16,
    pub(crate) locks: bool,
    pub(crate) stalled: bool,
    pub(crate) blocked_enable: bool,
    pub(crate) blocked_reset: bool,
    pub(crate) blocked_halt: bool,
    pub(crate) corrupt: Option<Fault>,
}
impl Channel {
    pub(crate) fn reset(&mut self) {
        if self.blocked_reset {
            return;
        }
        *self = Self {
            stalled: self.stalled,
            blocked_enable: self.blocked_enable,
            blocked_halt: self.blocked_halt,
            corrupt: self.corrupt,
            ..Self::default()
        };
    }
    pub(crate) fn running(&self) -> bool {
        self.ctrl & 2 != 0
    }
    pub(crate) fn enabled(&self) -> u32 {
        self.status & self.enable
    }
    pub(crate) fn unlock_group(&self) -> usize {
        ((self.ctrl >> 16) & 31) as usize
    }
    pub(crate) fn kick(&mut self, offset: u16) {
        if !self.running()
            || self.size < 16
            || !self.size.is_multiple_of(8)
            || !self.base.is_multiple_of(8)
            || !offset.is_multiple_of(8)
            || offset >= self.size
        {
            self.status |= 0x10;
            return;
        }
        self.tail = offset;
    }
    fn advance(&mut self) {
        self.head = if self.head + 8 == self.size {
            0
        } else {
            self.head + 8
        };
    }
    pub(crate) fn step<T: Target>(
        &mut self,
        cx: &mut Ctx,
        id: u8,
        target: &mut T,
        group: &mut Option<u8>,
        commands: bool,
    ) -> usize {
        if !self.running() || self.stalled || self.halt & 1 != 0 || self.status & 0xd0 != 0 {
            return 0;
        }
        let mut processed = 0;
        while self.head != self.tail && self.head < self.size {
            let descriptor = BusAddr(self.base + u64::from(self.head));
            let low = cx.bus().read_u32_le(descriptor);
            let high = cx.bus().read_u32_le(descriptor.offset(4));
            let addr = BusAddr(u64::from(low) | (u64::from(high >> 16 & 15) << 32));
            let len = high as u16;
            let mut flags = Flags((high >> 16) as u16 & 0xfff0);
            let producer = self.ctrl & 8 != 0;
            if !producer && group.is_some_and(|owner| owner != id) {
                break;
            }
            if flags.contains(Flags::CMD) {
                let lock = flags.contains(Flags::LOCK);
                let unlock = flags.contains(Flags::UNLOCK);
                if producer
                    || !commands
                    || (lock && self.locks)
                    || (unlock && !self.locks)
                    || !len.is_multiple_of(16)
                    || !execute(cx, target, addr, len)
                {
                    self.status |= 0x10;
                    break;
                }
                if lock || unlock {
                    self.locks = lock;
                    *group = lock.then_some(id);
                }
            } else if producer {
                let mut data = vec![0; usize::from(len)];
                let Some(result) = target.produce(cx, id, &mut data) else {
                    break;
                };
                if result.bytes > data.len() {
                    self.status |= 0x10;
                    break;
                }
                cx.bus().write(addr, &data[..result.bytes]);
                if result.eot {
                    flags |= Flags::EOT;
                }
                let mut actual = result.bytes as u32;
                match self.corrupt.take() {
                    Some(Fault::Long(_)) => actual = u32::from(len) + 1,
                    Some(Fault::Address(_)) => cx.bus().write_u32_le(descriptor, low ^ 4),
                    _ => {}
                }
                let writeback = (high & 0x000f_0000) | u32::from(flags.0) << 16 | actual;
                cx.bus().write_u32_le(descriptor.offset(4), writeback);
            } else {
                let mut data = vec![0; usize::from(len)];
                cx.bus().read(addr, &mut data);
                if !target.consume(cx, id, &data, flags) {
                    break;
                }
            }
            self.advance();
            if flags.contains(Flags::INT) {
                self.status |= 1;
            }
            if flags.contains(Flags::EOT) {
                self.status |= 1 << 5;
            }
            processed += 1;
        }
        processed
    }
}
fn execute<T: Target>(cx: &mut Ctx, target: &mut T, base: BusAddr, len: u16) -> bool {
    for offset in (0..len).step_by(16) {
        let at = base.offset(u64::from(offset));
        let word = cx.bus().read_u32_le(at);
        let addr = word & 0x00ff_ffff;
        let value = cx.bus().read_u32_le(at.offset(4));
        let mask = cx.bus().read_u32_le(at.offset(8));
        if cx.bus().read_u32_le(at.offset(12)) != 0 {
            return false;
        }
        match word >> 24 {
            0 => {
                if !target.write(cx, addr, value, mask) {
                    return false;
                }
            }
            1 if mask <= 15 && value.is_multiple_of(4) => {
                let Some(data) = target.read(cx, addr) else {
                    return false;
                };
                cx.bus()
                    .write_u32_le(BusAddr((u64::from(mask) << 32) | u64::from(value)), data);
            }
            _ => return false,
        }
    }
    true
}
