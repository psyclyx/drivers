use super::Model;
use coresight_etm::regs::{
    IDLE, TRCACATR, TRCACVR, TRCCIDCCTLR0, TRCCIDCVR, TRCCNTCTLR, TRCCNTRLDVR, TRCCNTVR,
    TRCCONFIGR, TRCIDR5, TRCPRGCTLR, TRCRSCTLR, TRCSEQSTR, TRCSSCCR, TRCSSCSR, TRCSTATR,
    TRCTRACEIDR, TRCTSCTLR, TRCVICTLR, TRCVIIECTLR, TRCVISSCTLR, TRCVMIDCCTLR0, TRCVMIDCVR,
};
use hw::Reg;

/// Execution level of the synthetic instruction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    /// Non-secure EL0.
    User,
    /// Non-secure EL1.
    Kernel,
    /// Outside the driver's two allowed levels.
    Other,
}
/// An input to the logical view-instruction filter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Instruction {
    /// Instruction address.
    pub pc: u64,
    /// Execution level.
    pub level: Level,
    /// Process context.
    pub context: u64,
    /// Virtual machine identifier.
    pub vmid: u64,
}
/// A logical sample. Packet compression belongs to the trace engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// ATB source, or zero for a local sink.
    pub id: u8,
    /// Address selected by the hardware.
    pub pc: u64,
    /// Context when requested.
    pub context: Option<u64>,
    /// VMID when requested.
    pub vmid: Option<u64>,
    /// Periodic counter fired on this cycle.
    pub timestamp: bool,
}
impl Model {
    fn matches_id(&self, reg: Reg<u64>, mask: Reg<u32>, i: usize, v: u64) -> bool {
        let masked = self.word(mask.at(i / 4, 4)) >> ((i % 4) * 8);
        let bytes = self.wide(reg.at(i, 8)).to_le_bytes();
        v.to_le_bytes()
            .into_iter()
            .enumerate()
            .all(|(idx, b)| masked & (1 << idx) != 0 || bytes[idx] == b)
    }
    fn qualifies(&self, i: usize, input: Instruction) -> bool {
        let attr = self.wide(TRCACATR.at(i, 8));
        let n = ((attr >> 4) & 7) as usize;
        attr & (1 << (12 + input.level as u8)) == 0
            && (attr & 4 == 0 || self.matches_id(TRCCIDCVR, TRCCIDCCTLR0, n, input.context))
            && (attr & 8 == 0 || self.matches_id(TRCVMIDCVR, TRCVMIDCCTLR0, n, input.vmid))
    }
    fn selected(&mut self, input: Instruction) -> bool {
        let point = self.word(TRCVISSCTLR);
        let mut started = self.word(TRCVICTLR) & (1 << 9) != 0;
        if point != 0 {
            for i in 0..16 {
                if self.wide(TRCACVR.at(i, 8)) == input.pc && self.qualifies(i, input) {
                    if point & (1 << i) != 0 {
                        started = true;
                    }
                    if point & (1 << (16 + i)) != 0 {
                        started = false;
                    }
                }
            }
            let view = &mut self.words[TRCVICTLR.offset / 4];
            *view = (*view & !(1 << 9)) | (u32::from(started) << 9);
        }
        let ranges = self.word(TRCVIIECTLR);
        let mut hit = ranges as u8 == 0;
        for i in 0..8 {
            if ranges & (0x1_0001 << i) == 0 {
                continue;
            }
            let lo = self.wide(TRCACVR.at(i * 2, 8));
            let hi = self.wide(TRCACVR.at(i * 2 + 1, 8));
            if (lo..hi).contains(&input.pc) && self.qualifies(i * 2, input) {
                if ranges & (1 << (16 + i)) != 0 {
                    return false;
                }
                hit = true;
            }
        }
        started && hit
    }
    fn tick(&mut self) -> bool {
        let ts = self.word(TRCTSCTLR) & 31;
        let resource = self.word(TRCRSCTLR.at(ts as usize, 4));
        let mut fired = false;
        for i in 0..4 {
            let ctl = self.word(TRCCNTCTLR.at(i, 4));
            if ctl & 255 != 1 {
                continue;
            }
            let reg = TRCCNTVR.at(i, 4);
            let mut value = self.word(reg).wrapping_sub(1) & 0xffff;
            if value == 0 {
                if resource >> 16 & 15 == 2 && resource & (1 << i) != 0 {
                    fired = true;
                }
                if ctl & (1 << 16) != 0 {
                    value = self.word(TRCCNTRLDVR.at(i, 4));
                }
            }
            self.words[reg.offset / 4] = value;
        }
        fired
    }
    /// Hardware event feedback. Sequencer state and latched single shots
    /// are captured by the driver's power-management snapshot.
    pub fn feedback(&mut self, sequence: u8, single: u8) {
        if self.word(TRCPRGCTLR) & 1 == 0 {
            return;
        }
        if u32::from(sequence) < (self.word(TRCIDR5) >> 25) & 7 {
            self.words[TRCSEQSTR.offset / 4] = u32::from(sequence);
        }
        for i in 0..8 {
            if single & (1 << i) != 0 && self.word(TRCSSCCR.at(i, 4)) != 0 {
                self.words[TRCSSCSR.at(i, 4).offset / 4] |= 1 << 31;
            }
        }
    }
    /// Advance one synthetic instruction cycle. No CPU state is inspected.
    pub fn step(&mut self, input: Instruction) -> Option<Sample> {
        if !self.presence.is_present()
            || self.word(TRCPRGCTLR) & 1 == 0
            || self.word(TRCSTATR) & IDLE != 0
            || self.cfg.management.auth & 0xc != 0xc
            || input.level == Level::Other
        {
            return None;
        }
        let bit = 1u32 << (input.level as u8);
        let timestamp = self.tick();
        if self.word(TRCVICTLR) & (bit << 20) != 0
            || self.cfg.dfr >> 40 & 15 == 1 && self.filter & u64::from(bit) == 0
            || !self.selected(input)
        {
            return None;
        }
        let config = self.word(TRCCONFIGR);
        Some(Sample {
            id: self.word(TRCTRACEIDR) as u8 & 127,
            pc: input.pc,
            context: (config & 64 != 0).then_some(input.context),
            vmid: (config & 128 != 0).then_some(input.vmid),
            timestamp: config & (1 << 11) != 0 && timestamp,
        })
    }
}
