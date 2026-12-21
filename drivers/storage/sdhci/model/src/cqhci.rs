//! Command queue model for the integrated SDCC host. Fetches tasks via
//! CQTDLBA, follows links to ADMA2 records, and transfers data to the
//! same medium as ordinary commands. Inline contexts are validated and
//! recorded. The medium contains plaintext.

use crate::{Card, SdhciModel, card::Resp, reg};
use hw::Reg;
use sdhci::cqhci::regs as r;
use sdhci::wire::adma::{AdmaDesc, AdmaLayout};
use sim::{Bus, BusAddr};

/// Failures persist until cleared.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Ignore the enable write.
    Enable,
    /// Ignore a halt request.
    Halt,
    /// Hold the queue in HALT.
    Resume,
    /// Never acknowledge CLEAR_ALL_TASKS.
    Clear,
    /// Leave tasks outstanding until aborted.
    Hold,
    /// Fail a specific task.
    Response(u8),
    /// Assert general crypto error on the next encrypted task.
    Crypto,
    /// Invalid slot configuration.
    Key,
    /// Raise an SDHCI ADMA error.
    Adma,
}

/// Raw task fetched by the queue engine before any data moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Task {
    /// CQHCI task number.
    pub tag: u8,
    /// Descriptor's first word.
    pub control: u32,
    /// LBA or direct argument.
    pub argument: u32,
    /// Upper task bits, zero in the 64-bit task format.
    pub crypto: u64,
}

/// Independent CQHCI interrupt status and queue contents.
pub struct QueueModel {
    regs: Vec<u32>,
    faults: Vec<Fault>,
    crypto: bool,
    pub(super) slots: u16,
    history: Vec<Task>,
    pending: Vec<u8>,
}

impl QueueModel {
    pub(super) fn new(crypto: bool) -> Self {
        Self {
            regs: vec![0; 1024],
            faults: Vec::new(),
            crypto,
            slots: 0,
            history: Vec::new(),
            pending: Vec::new(),
        }
    }

    pub(super) fn reset(&mut self) {
        self.pending.clear();
        self.slots = 0;
        self.regs.fill(0);
        self.regs[r::VER.offset / 4] = 0x100;
        self.regs[r::CAP.offset / 4] = if self.crypto { r::CS } else { 0 };
    }

    /// Inject a persistent failure.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }
    /// Release injected failures.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }
    /// History in fetch order, including failed tasks.
    pub fn tasks(&self) -> &[Task] {
        &self.history
    }
    /// Protected slots held by the external provider.
    pub const fn slots(&self) -> u16 {
        self.slots
    }
    /// Inspect a register in the CQHCI block.
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs.get(r.offset / 4).copied().unwrap_or(u32::MAX)
    }
    pub(super) fn read(&self, off: usize) -> u32 {
        self.regs[off / 4]
    }

    fn raise(&mut self, bits: u32) {
        self.regs[r::IS.offset / 4] |= bits & self.word(r::ISTE);
    }
    pub(super) fn write(&mut self, off: usize, v: u32) {
        let index = off / 4;
        match off {
            o if o == r::VER.offset
                || o == r::CAP.offset
                || o == r::TERRI.offset
                || o == r::CRDCT.offset => {}
            o if o == r::CFG.offset => {
                self.regs[index] = if self.faults.contains(&Fault::Enable) {
                    v & !r::ENABLE
                } else {
                    v
                };
            }
            o if o == r::TCN.offset || o == r::IS.offset => self.regs[index] &= !v,
            o if o == r::TDBR.offset => {
                for tag in 0..32 {
                    if v & !self.regs[index] & (1 << tag) != 0 {
                        self.pending.push(tag);
                    }
                }
                self.regs[index] |= v;
            }
            o if o == r::CTL.offset => {
                self.regs[index] = v;
                if v & r::HALT != 0 {
                    if self.faults.contains(&Fault::Halt) {
                        self.regs[index] &= !r::HALT;
                    } else {
                        self.raise(r::HAC);
                    }
                } else if self.faults.contains(&Fault::Resume) {
                    self.regs[index] |= r::HALT;
                }
                if v & r::CLEAR_ALL_TASKS != 0 && !self.faults.contains(&Fault::Clear) {
                    self.pending.clear();
                    self.regs[index] &= !r::CLEAR_ALL_TASKS;
                    self.regs[r::TDBR.offset / 4] = 0;
                    self.regs[r::TCN.offset / 4] = 0;
                    self.regs[r::TERRI.offset / 4] = 0;
                    self.raise(r::TCL);
                }
            }
            o if o == r::VENDOR_CFG1.offset => self.regs[index] = v & !r::SEND_STATUS_TRIGGER,
            _ => self.regs[index] = v,
        }
    }

    pub(super) fn tick(&mut self, bus: &mut Bus, host: &mut SdhciModel) {
        if self.word(r::CFG) & r::ENABLE == 0
            || self.word(r::CTL) & r::HALT != 0
            || self.faults.contains(&Fault::Hold)
        {
            return;
        }
        while let Some(&tag) = self.pending.first() {
            if self.word(r::IS) & r::ERRORS != 0 {
                break;
            }
            self.pending.remove(0);
            match self.execute(bus, host, tag) {
                Ok(()) => {
                    self.regs[r::TDBR.offset / 4] &= !(1 << tag);
                    self.regs[r::TCN.offset / 4] |= 1 << tag;
                    self.raise(r::TCC);
                }
                Err(status) => {
                    let command = tag == 31;
                    self.regs[r::TERRI.offset / 4] =
                        (0x8000 | u32::from(tag) << 8) << if command { 0 } else { 16 };
                    if self.faults.contains(&Fault::Adma) {
                        host.raise(1 << 25);
                    }
                    self.raise(status);
                    break;
                }
            }
        }
        if self.word(r::IS) & self.word(r::ISGE) != 0 {
            host.raise(1 << 14);
        }
    }

    fn execute(&mut self, bus: &mut Bus, host: &mut SdhciModel, tag: u8) -> Result<(), u32> {
        let cfg = self.word(r::CFG);
        let dma = (host.r[reg::HOST_CONTROL] >> 3) & 3;
        if dma < 2 || !host.bus_on() || host.r[sdhci::regs::TIMEOUT_CONTROL.offset] != 15 {
            return Err(r::RED);
        }
        let dma64 = dma == 3 || host.u16_at(reg::HOST_CONTROL2) & (1 << 13) != 0;
        let card = host.card_mut().ok_or(r::RED)?;
        if card.ext_csd()[15] != 1 || self.word(r::SSC2) != u32::from(card.rca()) {
            return Err(r::RED);
        }
        let header = if cfg & r::TASK_128 != 0 { 16 } else { 8 };
        let size = header + if dma64 { 16 } else { 8 };
        let base = u64::from(self.word(r::TDLBA)) | (u64::from(self.word(r::TDLBAU)) << 32);
        let addr = base
            .checked_add(u64::from(tag) * size as u64)
            .ok_or(r::RED)?;
        let mut b = [0u8; 32];
        bus.read(BusAddr(addr), &mut b[..size]);
        let task = Task {
            tag,
            control: word(&b, 0),
            argument: word(&b, 4),
            crypto: if header == 16 {
                u64::from(word(&b, 8)) | u64::from(word(&b, 12)) << 32
            } else {
                0
            },
        };
        self.history.push(task);
        if task.control & 0x3f != 0x2f || self.faults.contains(&Fault::Response(tag)) {
            return Err(r::RED);
        }
        if tag == 31 {
            if cfg & r::DCMD == 0 || task.control & (1 << 14) == 0 || word(&b, header) != 2 {
                return Err(r::RED);
            }
            let opcode = (task.control >> 16) as u8 & 63;
            let response = card.command(opcode, task.argument).ok_or(r::RED)?.resp;
            let Resp::Short(status) = response else {
                return Err(r::RED);
            };
            self.regs[r::CRDCT.offset / 4] = status;
            return Ok(());
        }
        if self.faults.contains(&Fault::Adma)
            || tag > card.ext_csd()[307]
            || word(&b, header) != 0x31
        {
            return Err(r::RED);
        }
        if task.crypto != 0 {
            if cfg & r::ICE_ENABLE == 0
                || task.crypto >> 47 != 1
                || self.faults.contains(&Fault::Crypto)
            {
                return Err(r::GCE);
            }
            if (task.crypto >> 32) & 0x7fff >= u64::from(self.slots)
                || self.faults.contains(&Fault::Key)
            {
                return Err(r::ICCE);
            }
        }
        let lo = u64::from(word(&b, header + 4));
        let (layout, link) = if dma64 {
            (
                AdmaLayout::Addr64V4,
                lo | u64::from(word(&b, header + 8)) << 32,
            )
        } else {
            (AdmaLayout::Addr32, lo)
        };
        transfer(bus, card, task, link, layout)
    }
}

fn word(b: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(b[offset..offset + 4].try_into().expect("one word"))
}

fn transfer(
    bus: &mut Bus,
    card: &mut Card,
    task: Task,
    mut link: u64,
    layout: AdmaLayout,
) -> Result<(), u32> {
    let read = task.control & (1 << 12) != 0;
    let mut off = u64::from(task.argument) * 512;
    let mut bytes = ((task.control >> 16) as usize) * 512;
    if bytes == 0
        || (!read && card.write_protected())
        || off + bytes as u64 > card.config().sectors.saturating_mul(512)
    {
        return Err(r::RED);
    }
    for _ in 0..128 {
        let mut raw = [0u8; 16];
        bus.read(BusAddr(link), &mut raw[..layout.desc_size()]);
        let d = AdmaDesc::from_le_bytes(raw, layout);
        let n = d.byte_len() as usize;
        if !d.valid() || d.attr & 0x30 != 0x20 || n > bytes || d.end() != (n == bytes) {
            return Err(r::RED);
        }
        if read {
            bus.write(BusAddr(d.addr), &card.read(off, n));
        } else {
            let mut b = vec![0; n];
            bus.read(BusAddr(d.addr), &mut b);
            card.write(off, &b);
        }
        if d.end() {
            return Ok(());
        }
        bytes -= n;
        off += n as u64;
        link = link.checked_add(layout.desc_size() as u64).ok_or(r::RED)?;
    }
    Err(r::RED)
}
