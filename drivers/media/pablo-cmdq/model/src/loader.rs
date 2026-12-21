//! DMA C-loader execution, using only the command words and the
//! independently provided register and DMA windows.
use crate::{Engine, Model, Shot};
use hw::{BusAddr, Reg};
use pablo_cmdq::{regs as r, wire::Addressing};
use sim::Ctx;
impl<E: Engine> Model<E> {
    fn address(&self, value: u32, bytes: u64) -> Option<BusAddr> {
        let addr = u64::from(value)
            * match self.cfg.addressing {
                Addressing::Bits32 => 1,
                Addressing::Bits36 => 16,
            };
        let (base, len) = self.loader?;
        if !addr.is_multiple_of(16) || addr.checked_sub(base.0)?.checked_add(bytes)? > len as u64 {
            return None;
        }
        Some(BusAddr(addr))
    }
    fn target(&mut self, addr: u32, value: u32) -> bool {
        let Some(offset) = addr.checked_sub(self.cfg.register_base) else {
            return false;
        };
        if !offset.is_multiple_of(4) || !matches!(offset,0x200..=0x2fc|0x1000..=0xfffc) {
            return false;
        }
        let reg = Reg::new(offset as usize);
        if self.faults.discard != Some(reg) {
            self.regs.set(reg, value);
            self.engine.write(reg, value);
        }
        true
    }
    pub(super) fn load(&mut self, cx: &mut Ctx, addr: u32, shot: Shot) -> bool {
        if core::mem::take(&mut self.faults.loader)
            || shot.headers == 0
            || self.regs.read(r::C_LOADER_ENABLE) & 1 == 0
            || self
                .cfg
                .loader_gate
                .is_some_and(|reg| self.regs.read(reg) & 1 == 0)
        {
            return false;
        }
        let Some(headers) = self.address(addr, u64::from(shot.headers) * 16) else {
            return false;
        };
        for n in 0..shot.headers {
            let at = headers.offset(u64::from(n) * 16);
            let word = cx.read_u32_le(at);
            let mode = word >> 16;
            if word as u16 != shot.frame || !matches!(mode, 8 | 9 | 11) {
                return false;
            }
            let Some(payload) = self.address(cx.read_u32_le(at.offset(4)), 64) else {
                return false;
            };
            let mut reg = cx.read_u32_le(at.offset(8));
            let mut map = cx.read_u32_le(at.offset(12));
            if map == 0 || (mode == 9 && reg != 0) {
                return false;
            }
            let mut pos = 0;
            while map != 0 {
                let pair = mode == 9;
                let bits = if pair { 4 } else { 2 };
                if map & ((1 << bits) - 1) != if pair { 5 } else { 1 } {
                    return false;
                }
                if pair {
                    reg = cx.read_u32_le(payload.offset(pos));
                    pos += 4;
                }
                if !self.target(reg, cx.read_u32_le(payload.offset(pos))) {
                    return false;
                }
                pos += 4;
                if mode == 8 {
                    reg = reg.wrapping_add(4);
                }
                map >>= bits;
            }
        }
        true
    }
}
