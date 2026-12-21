//! Execute CDM programs from mapped bus memory. External events latch
//! until consumed. Composite waits consume their selected subset.
use crate::CdmModel;
use cdm::{Command, Composite, Dmi, Interrupt, decode};
use hw::BusAddr;
use qcom_cdm::{Fifo, regs as r};
use sim::Ctx;

const INVALID: u32 = 1 << 16;
const AHB: u32 = 1 << 18;

/// Camera AHB write for delivery to a downstream model.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Write {
    /// Issuing context.
    pub fifo: Fifo,
    /// Byte address relative to the camera fabric.
    pub addr: u32,
    /// Register value.
    pub value: u32,
}
/// DMI side effect.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Table {
    /// Issuing context.
    pub fifo: Fifo,
    /// Camera-relative DMI port.
    pub addr: u32,
    /// Upload mode.
    pub mode: Dmi,
    /// Table bank.
    pub select: u8,
    /// Table bytes in upload order.
    pub data: Vec<u8>,
}
struct Block {
    words: Vec<u32>,
    at: usize,
}
impl Block {
    fn new(data: &[u8]) -> Self {
        Self {
            words: data
                .as_chunks::<4>()
                .0
                .iter()
                .map(|b| u32::from_le_bytes(*b))
                .collect(),
            at: 0,
        }
    }
}

pub(crate) struct Job {
    base: u32,
    word: u32,
    stack: Vec<Block>,
}
impl Job {
    pub(crate) fn new(base: u32, word: u32) -> Self {
        Self {
            base,
            word,
            stack: Vec::new(),
        }
    }
}
enum Step {
    Next,
    Blocked,
    Indirect(Block),
}

impl CdmModel {
    fn fetch(&mut self, cx: &Ctx, addr: u32, len: usize) -> Result<Vec<u8>, u32> {
        if !self.mapped.iter().any(|&(base, bytes)| {
            u64::from(addr) >= base
                && u64::from(addr) + len as u64 <= base.saturating_add(bytes as u64)
        }) {
            self.set(r::LAST_AHB_ERR_ADDR, addr);
            return Err(AHB);
        }
        let mut bytes = vec![0; len];
        if cx.try_read(BusAddr(u64::from(addr)), &mut bytes).is_err() {
            self.set(r::LAST_AHB_ERR_ADDR, addr);
            return Err(AHB);
        }
        Ok(bytes)
    }
    fn write_target(&mut self, fifo: Fifo, offset: u32, value: u32) -> Result<(), u32> {
        let addr = self.bases[fifo as usize] + offset;
        if self.ahb == Some(addr) {
            self.set(r::LAST_AHB_ERR_ADDR, addr);
            self.set(r::LAST_AHB_ERR_DATA, value);
            return Err(AHB);
        }
        self.set(r::LAST_AHB_ADDR, addr);
        self.set(r::LAST_AHB_DATA, value);
        self.targets.insert(addr, value);
        self.writes.push(Write { fifo, addr, value });
        Ok(())
    }
    fn step(&mut self, cx: &Ctx, f: Fifo, cmd: Command<'_>) -> Result<Step, u32> {
        match cmd {
            Command::Base(base) => {
                self.bases[f as usize] = base;
                self.set(r::CURRENT_USED_AHB_BASE, base);
            }
            Command::Continuous { offset, values } => {
                for (n, &v) in values.iter().enumerate() {
                    self.write_target(f, offset + 4 * n as u32, v)?;
                }
            }
            Command::Random(pairs) => {
                for &[offset, v] in pairs {
                    self.write_target(f, offset, v)?;
                }
            }
            Command::Indirect(src) => {
                let data = self.fetch(cx, src.addr(), src.bytes())?;
                return Ok(Step::Indirect(Block::new(&data)));
            }
            Command::Dmi {
                mode,
                offset,
                select,
                source,
            } => {
                let data = self.fetch(cx, source.addr(), source.bytes())?;
                self.tables.push(Table {
                    fifo: f,
                    addr: self.bases[f as usize] + offset,
                    mode,
                    select,
                    data,
                });
            }
            Command::Irq(Interrupt::Fifo { index, tag }) => {
                if index != f as u8 {
                    return Err(INVALID);
                }
                self.inline(f, tag);
            }
            Command::Irq(Interrupt::Shared(data)) => {
                self.set(r::USR_DATA, data);
                self.raise(f, 2);
            }
            Command::Wait {
                id,
                mask,
                inline,
                offset,
                data,
            } => {
                if self.events & mask != mask {
                    self.set(r::WAIT_STATUS, u32::from(id) << 8 | u32::from(mask));
                    return Ok(Step::Blocked);
                }
                self.events &= !mask;
                self.set(r::WAIT_STATUS, 0);
                if inline {
                    self.write_target(f, offset, data)?;
                }
            }
            Command::Composite { op, id, masks } => {
                let bits = u64::from(masks[0]) | (u64::from(masks[1]) << 32);
                if op != Composite::Clear && self.composite & bits != bits {
                    self.set(r::WAIT_STATUS, (1 << 31) | (u32::from(id) << 8));
                    return Ok(Step::Blocked);
                }
                self.composite &= !bits;
                self.set(r::WAIT_STATUS, 0);
            }
            Command::Performance(value) => self.set(r::PERF_MON_CTRL, u32::from(value)),
        }
        Ok(Step::Next)
    }
    fn run_list(&mut self, cx: &Ctx, f: Fifo, j: &mut Job) -> Result<bool, u32> {
        self.set(r::CURRENT_BL_BASE, j.base);
        self.set(r::CURRENT_BL_LEN, j.word | ((f as u32) << 22));
        if j.stack.is_empty() {
            let n = ((j.word & 0x000f_ffff) + 1) as usize;
            if !n.is_multiple_of(4) || !j.base.is_multiple_of(4) {
                return Err(INVALID);
            }
            j.stack.push(Block::new(&self.fetch(cx, j.base, n)?));
        }
        while let Some(block) = j.stack.last_mut() {
            if block.at == block.words.len() {
                j.stack.pop();
                continue;
            }
            let src = &block.words[block.at..];
            let Ok((cmd, rest)) = decode(src) else {
                self.set(r::ICL_INV_DATA, src[0]);
                self.set(r::ICL_INV_BL_ADDR, j.base);
                return Err(INVALID);
            };
            let n = src.len() - rest.len();
            for (i, &v) in src[..n].iter().take(3).enumerate() {
                self.set(r::ICL_LAST_DATA.at(i, 4), v);
            }
            let step = self.step(cx, f, cmd)?;
            if matches!(step, Step::Blocked) {
                return Ok(false);
            }
            block.at += n;
            if let Step::Indirect(sub) = step {
                if j.stack.len() > 1 {
                    return Err(INVALID);
                }
                j.stack.push(sub);
            }
        }
        Ok(true)
    }
    pub(crate) fn dispatch(&mut self, cx: &Ctx) {
        let rr = self.word(r::CORE_CFG) & (1 << 16) != 0;
        let start = if rr { self.selected } else { 0 };
        for i in 0..4 {
            let index = (start + i) % 4;
            let f = Fifo::ALL[index];
            let Some(mut job) = self.queues[index].pop_front() else {
                continue;
            };
            match self.run_list(cx, f, &mut job) {
                Ok(true) => {
                    self.selected = if job.word & (1 << 20) != 0 {
                        (index + 1) % 4
                    } else {
                        index
                    };
                    self.raise(f, 4);
                    break;
                }
                Ok(false) => self.queues[index].push_front(job),
                Err(status) => {
                    self.raise(f, status);
                    self.halted = true;
                    break;
                }
            }
        }
    }
}
