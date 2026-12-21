//! SMC endpoint for histogram channels. Reads the same counter memory
//! as the directly mapped path and writes the guest bus for bulk calls.
use super::{Display, QUALITY, Stall, TRANSFER};
use exynos_decon::{
    quality::{
        Dqe, Secure,
        histogram::{BINS, BYTES, CHANNELS, REGISTER, STRIDE},
    },
    regs::{DQE_HIST, DQE_HIST_BIN, DQE_HIST_BLOCK_START},
};
use hw::{BusAddr, Mmio, Window};
use sim::{Ctx, Sim};
use smccc::Registers;
use smccc_model::{COMPLETE, Conduit, Endpoint};

/// Synthetic monitor transition window.
pub const SERVICE: usize = TRANSFER + 0x1000;
/// Physical DQE resource used by this fixture.
pub const BASE: BusAddr = BusAddr(0x1234_0000);
/// DQE attached to the display monitor.
pub type Protected<'a, M> = Dqe<Window<M>, Secure<Conduit<'a, Window<M>, Display>>>;
/// Attach to the second DQE.
pub fn secure<M: Mmio + Clone>(s: &Sim<Display>, view: M) -> Protected<'_, M> {
    let monitor = Conduit::new(s, Window::new(view.clone(), SERVICE));
    Dqe::new(
        Window::new(view, QUALITY),
        Secure::new(monitor, BASE, 1).unwrap(),
    )
}
impl Endpoint for Display {
    fn input(&mut self, frame: Registers) {
        self.calls.push(frame);
        self.set(SERVICE, COMPLETE, 0);
    }
    fn output(&self) -> Registers {
        self.reply
    }
}
impl Display {
    pub(super) fn monitor_call(&mut self, cx: &mut Ctx, op: u32) {
        let Some([fun, arg1, arg2, arg3, 0, 0, 0, 0]) = self.calls.last().copied() else {
            return;
        };
        if fun != u64::from(op) || (arg1 | arg2 | arg3) > u64::from(u32::MAX) {
            return;
        }
        let result = if op == REGISTER.raw() {
            self.register(arg1, arg2, arg3 as u32)
        } else if op == 0x8200_0504
            && arg2 == 1
            && (BASE.0..BASE.0 + DQE_HIST.offset as u64).contains(&arg1)
            && arg1.is_multiple_of(4)
        {
            if self.cfg.stall == Some(Stall::Protected) {
                0xffff_fffd
            } else {
                self.words
                    .insert(QUALITY + (arg1 - BASE.0) as usize, arg3 as u32);
                0
            }
        } else if op == BINS.raw()
            && arg1 >> 8 == 1
            && arg1 & 0xff < u64::from(CHANNELS)
            && arg2.is_multiple_of(4)
            && arg3 == BYTES as u64
            && self.cfg.stall != Some(Stall::Bulk)
        {
            let first = DQE_HIST_BIN.at(arg1 as usize & 255, STRIDE);
            let mut data = [0; BYTES];
            for (i, slot) in data.as_chunks_mut::<4>().0.iter_mut().enumerate() {
                *slot = self.reg(QUALITY, first.at(i, 4)).to_le_bytes();
            }
            cx.write(BusAddr(arg2), &data);
            0
        } else {
            u32::MAX
        };
        self.reply = [0; 8];
        self.reply[0] = u64::from(result);
        self.set(SERVICE, COMPLETE, 1);
    }
    fn register(&mut self, addr: u64, direction: u64, value: u32) -> u32 {
        let Some(off) = addr.checked_sub(BASE.0).map(|v| v as usize) else {
            return u32::MAX;
        };
        let Some(delta) = off.checked_sub(DQE_HIST.offset) else {
            return u32::MAX;
        };
        if delta / STRIDE >= usize::from(CHANNELS) || !off.is_multiple_of(4) {
            return u32::MAX;
        }
        let local = delta % STRIDE + DQE_HIST.offset;
        let writable = local <= DQE_HIST_BLOCK_START.offset;
        let counter = (DQE_HIST_BIN.offset..DQE_HIST_BIN.offset + BYTES).contains(&local);
        match direction {
            0 if (writable || counter) && value == 0 => self.get(QUALITY + off),
            1 if writable && self.cfg.stall == Some(Stall::Protected) => 0xffff_fffd,
            1 if writable => {
                self.words.insert(QUALITY + off, value);
                0
            }
            _ => u32::MAX,
        }
    }
}
