//! Small PL330 instruction interpreter, independent of the assembler.
use dma::Peripheral;
use hw::{BusAddr, Instant};
use sim::Ctx;
use std::collections::VecDeque;

#[derive(Default)]
pub(super) struct Fifo {
    pub peripheral: Option<Peripheral>,
    pub credits: u32,
    pub input: VecDeque<u8>,
    pub output: Vec<u8>,
}
impl Fifo {
    fn check(&self, addr: BusAddr, width: u32, beats: u32) -> Result<(), u32> {
        let Some(p) = self.peripheral else {
            return Err(1 << 4);
        };
        if addr != p.addr || width != u32::from(p.width) || beats > u32::from(p.burst) {
            return Err(1 << 5);
        }
        Ok(())
    }
}
#[derive(Default)]
pub(super) struct Engine {
    pub pc: u32,
    pub state: u32,
    pub ns: bool,
    pub src: u32,
    pub dst: u32,
    pub cc: u32,
    pub loops: [u32; 2],
    pub due: Option<Instant>,
    pub data: Vec<u8>,
    pub line: Option<u8>,
}
fn address(hi: u32, lo: u32) -> BusAddr {
    BusAddr(u64::from(hi) << 32 | u64::from(lo))
}
impl Engine {
    fn load(
        &mut self,
        cx: &Ctx,
        hi: u32,
        ports: &mut [Fifo; 32],
        p: Option<u8>,
    ) -> Result<(), u32> {
        let width = 1 << ((self.cc >> 1) & 7);
        let beats = ((self.cc >> 4) & 15) + 1;
        let n = width * beats;
        if !self.data.is_empty() {
            return Err(1 << 12);
        }
        let src = address(hi, self.src);
        if self.cc & 1 != 0 {
            if p.is_some() {
                return Err(1 << 4);
            }
            self.data.resize(n as usize, 0);
            cx.read(src, &mut self.data);
            self.src = self.src.wrapping_add(n);
        } else {
            let line = p.ok_or(1u32 << 4)?;
            if Some(line) != self.line {
                return Err(1 << 4);
            }
            let fifo = &mut ports[usize::from(line)];
            fifo.check(src, width, beats)?;
            if fifo.input.len() < n as usize {
                return Err(1 << 12);
            }
            self.data.extend(fifo.input.drain(..n as usize));
        }
        Ok(())
    }
    fn store(
        &mut self,
        cx: &mut Ctx,
        hi: u32,
        ports: &mut [Fifo; 32],
        p: Option<u8>,
    ) -> Result<(), u32> {
        let width = 1 << ((self.cc >> 15) & 7);
        let beats = ((self.cc >> 18) & 15) + 1;
        let n = width * beats;
        if self.data.len() != n as usize {
            return Err(1 << 12);
        }
        let dst = address(hi, self.dst);
        if self.cc & (1 << 14) != 0 {
            if p.is_some() {
                return Err(1 << 4);
            }
            cx.write(dst, &self.data);
            self.dst = self.dst.wrapping_add(n);
        } else {
            let line = self.line.ok_or(1u32 << 4)?;
            if p.is_some_and(|v| v != line) {
                return Err(1 << 4);
            }
            let fifo = &mut ports[usize::from(line)];
            fifo.check(dst, width, beats)?;
            fifo.output.extend_from_slice(&self.data);
        }
        self.line = None;
        self.data.clear();
        Ok(())
    }
    pub(super) fn run(
        &mut self,
        cx: &mut Ctx,
        high: [u32; 3],
        ports: &mut [Fifo; 32],
        executed: &mut u64,
        events: &mut u32,
    ) -> Result<(), u32> {
        self.state = 1;
        for _ in 0..128 {
            let pc = address(high[0], self.pc);
            let mut raw = [0u8; 6];
            cx.read(pc, &mut raw[..1]);
            let count = match raw[0] {
                0xbc => 6,
                0x20..=0x3f => 2,
                _ => 1,
            };
            if count > 1 {
                cx.read(pc, &mut raw[..count]);
            }
            let [op, arg, a, b, c, d] = raw;
            let mut next = self.pc.wrapping_add(count as u32);
            *executed = executed.saturating_add(1);
            match op {
                0 => {
                    self.state = 0;
                    return Ok(());
                }
                0xbc => {
                    let immediate = u32::from_le_bytes([a, b, c, d]);
                    match arg {
                        0 => self.src = immediate,
                        1 => self.cc = immediate,
                        2 => self.dst = immediate,
                        _ => return Err(2),
                    }
                }
                0x20 | 0x22 => self.loops[usize::from(op >> 1 & 1)] = u32::from(arg),
                0x38 | 0x3c | 0x28 | 0x2c => {
                    let counter = &mut self.loops[usize::from(op >> 2 & 1)];
                    if op & 16 == 0 || *counter != 0 {
                        if op & 16 != 0 {
                            *counter -= 1;
                        }
                        next = self.pc.wrapping_sub(u32::from(arg));
                    }
                }
                0x30 | 0x32 => {
                    let line = arg >> 3;
                    let fifo = &mut ports[usize::from(line)];
                    if fifo.credits == 0 {
                        self.state = 7;
                        return Ok(());
                    }
                    fifo.credits -= 1;
                    self.line = Some(line);
                }
                0x04 | 0x05 | 0x07 => self.load(cx, high[1], ports, None)?,
                0x25 | 0x27 => self.load(cx, high[1], ports, Some(arg >> 3))?,
                0x08 | 0x09 | 0x0b => self.store(cx, high[2], ports, None)?,
                0x29 | 0x2b => self.store(cx, high[2], ports, Some(arg >> 3))?,
                0x12 | 0x13 | 0x18 | 0x35 => {}
                0x34 => *events |= 1 << (arg >> 3),
                _ => return Err(1),
            }
            self.pc = next;
        }
        Ok(())
    }
}
