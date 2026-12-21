//! Polled bank two and bank zero command ports.
//! linux: qti_hwkm_master_transaction and qti_hwkm_ice_transaction.
use crate::{
    Error, Fault, Result, Timeouts, Wait,
    regs::{
        CMD_DONE_BIT, CMD_ENABLE_BIT, CMD_FIFO_AVAILABLE_SPACE_MASK, CMD_FIFO_CLEAR_BIT,
        QTI_HWKM_ICE_RG_BANK0_BANKN_CTL, QTI_HWKM_ICE_RG_BANK0_BANKN_ESR,
        QTI_HWKM_ICE_RG_BANK0_BANKN_IRQ_STATUS, QTI_HWKM_ICE_RG_BANK0_BANKN_STATUS,
        QTI_HWKM_ICE_RG_BANK0_CMD_0, QTI_HWKM_ICE_RG_BANK0_RSP_0,
        QTI_HWKM_MASTER_RG_BANK2_BANKN_CTL, QTI_HWKM_MASTER_RG_BANK2_BANKN_ESR,
        QTI_HWKM_MASTER_RG_BANK2_BANKN_IRQ_STATUS, QTI_HWKM_MASTER_RG_BANK2_BANKN_STATUS,
        QTI_HWKM_MASTER_RG_BANK2_CMD_0, QTI_HWKM_MASTER_RG_BANK2_RSP_0,
        RSP_FIFO_AVAILABLE_DATA_MASK, RSP_FIFO_FULL, RSP_FIFO_NOT_EMPTY, UNDERFLOW,
    },
    wire::{Command, Operation, SECRET_BYTES, SLOT_EMPTY_ERROR, SOFTWARE_POLICY},
};
use hw::{Barrier, Bound, Fence, Hal, Mmio, Reg, wait};
#[derive(Clone, Copy)]
struct Registers {
    ctl: Reg<u32>,
    status: Reg<u32>,
    irq: Reg<u32>,
    esr: Reg<u32>,
    cmd: Reg<u32>,
    rsp: Reg<u32>,
}
const MASTER_PORT: Registers = Registers {
    ctl: QTI_HWKM_MASTER_RG_BANK2_BANKN_CTL,
    status: QTI_HWKM_MASTER_RG_BANK2_BANKN_STATUS,
    irq: QTI_HWKM_MASTER_RG_BANK2_BANKN_IRQ_STATUS,
    esr: QTI_HWKM_MASTER_RG_BANK2_BANKN_ESR,
    cmd: QTI_HWKM_MASTER_RG_BANK2_CMD_0,
    rsp: QTI_HWKM_MASTER_RG_BANK2_RSP_0,
};
const SLAVE_PORT: Registers = Registers {
    ctl: QTI_HWKM_ICE_RG_BANK0_BANKN_CTL,
    status: QTI_HWKM_ICE_RG_BANK0_BANKN_STATUS,
    irq: QTI_HWKM_ICE_RG_BANK0_BANKN_IRQ_STATUS,
    esr: QTI_HWKM_ICE_RG_BANK0_BANKN_ESR,
    cmd: QTI_HWKM_ICE_RG_BANK0_CMD_0,
    rsp: QTI_HWKM_ICE_RG_BANK0_RSP_0,
};
/// A bank cannot be reused between final submission and observed
/// completion, even if its future is cancelled.
pub(crate) struct Bank<M> {
    pub(crate) m: M,
    r: Registers,
    outstanding: bool,
}
#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
#[inline]
pub(crate) fn write(m: &impl Mmio, h: &(impl Barrier + ?Sized), r: Reg<u32>, value: u32) {
    m.write(r, value);
    h.fence(Fence::Full);
}
impl<M: Mmio> Bank<M> {
    pub(crate) const fn master(m: M) -> Self {
        Self {
            m,
            r: MASTER_PORT,
            outstanding: false,
        }
    }
    pub(crate) const fn slave(m: M) -> Self {
        Self {
            m,
            r: SLAVE_PORT,
            outstanding: false,
        }
    }
    pub(crate) const fn outstanding(&self) -> bool {
        self.outstanding
    }
    pub(crate) fn after_reset(&mut self) {
        self.outstanding = false;
    }
    async fn wait(
        &self,
        h: &(impl Hal + ?Sized),
        r: Reg<u32>,
        mask: u32,
        label: Wait,
        bound: Bound,
    ) -> Result<u32> {
        wait::until(h, label, bound, || match read(&self.m, r) {
            Ok(v) if v & mask == 0 => None,
            r => Some(r),
        })
        .await?
    }
    fn drain(&self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        let r = self.r;
        let count = (read(&self.m, r.status)? & RSP_FIFO_AVAILABLE_DATA_MASK) >> 9;
        for _ in 0..count {
            self.m.read(r.rsp);
        }
        let status = read(&self.m, r.status)?;
        if status & RSP_FIFO_AVAILABLE_DATA_MASK != 0 {
            return Err(Fault::Fifo(status).into());
        }
        let pending =
            read(&self.m, r.irq)? & (RSP_FIFO_NOT_EMPTY | RSP_FIFO_FULL | CMD_DONE_BIT | UNDERFLOW);
        if pending != 0 {
            write(&self.m, h, r.irq, pending);
        }
        Ok(())
    }
    /// Drain a submitted transaction before resetting its FIFO. A stuck
    /// command must be completed or the physical bank reset by the caller.
    pub(crate) async fn recover(&mut self, h: &(impl Hal + ?Sized), t: Timeouts) -> Result<()> {
        if self.outstanding {
            self.wait(h, self.r.irq, CMD_DONE_BIT, Wait::Complete, t.complete)
                .await?;
            self.drain(h)?;
            self.outstanding = false;
        }
        Ok(())
    }
    fn prepare(&self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        let r = self.r;
        let old = read(&self.m, r.ctl)? & !CMD_FIFO_CLEAR_BIT;
        write(&self.m, h, r.ctl, old | CMD_FIFO_CLEAR_BIT);
        write(&self.m, h, r.ctl, old);
        let errors = read(&self.m, r.esr)?;
        write(&self.m, h, r.esr, errors);
        write(&self.m, h, r.ctl, old | CMD_ENABLE_BIT);
        if read(&self.m, r.ctl)? & (CMD_ENABLE_BIT | CMD_FIFO_CLEAR_BIT) != CMD_ENABLE_BIT {
            return Err(Fault::Readback(r.ctl.offset).into());
        }
        self.drain(h)
    }
    pub(crate) async fn run(
        &mut self,
        h: &(impl Hal + ?Sized),
        t: Timeouts,
        cmd: Command<'_>,
        mut secret: Option<&mut [u8; SECRET_BYTES]>,
    ) -> Result<()> {
        self.recover(h, t).await?;
        self.prepare(h)?;
        let r = self.r;
        let header = cmd.header();
        let length = usize::from(header.length) + usize::from(header.context);
        for i in 0..length {
            self.wait(
                h,
                r.status,
                CMD_FIFO_AVAILABLE_SPACE_MASK,
                Wait::Space,
                t.fifo,
            )
            .await?;
            self.outstanding = i + 1 == length;
            write(&self.m, h, r.cmd, cmd.word(i));
        }
        let mut code = 0;
        let mut policy = [0; 2];
        for i in 0..cmd.response() {
            self.wait(
                h,
                r.status,
                RSP_FIFO_AVAILABLE_DATA_MASK,
                Wait::Data,
                t.fifo,
            )
            .await?;
            // Response words can be all ones. The following status read
            // detects loss of the port without rejecting payload.
            let value = self.m.read(r.rsp);
            match i {
                1 => code = value,
                2 | 3 => policy[i - 2] = value,
                4..=11 if code == 0 && policy == [SOFTWARE_POLICY, 2] => {
                    if let Some(out) = secret.as_deref_mut() {
                        let at = (11 - i) * 4;
                        out[at..at + 4].copy_from_slice(&value.to_be_bytes());
                    }
                }
                _ => {}
            }
        }
        let irq = self
            .wait(h, r.irq, CMD_DONE_BIT, Wait::Complete, t.complete)
            .await?;
        let status = read(&self.m, r.status)?;
        let esr = read(&self.m, r.esr)?;
        write(&self.m, h, r.irq, CMD_DONE_BIT | (irq & RSP_FIFO_NOT_EMPTY));
        self.outstanding = false;
        if irq & UNDERFLOW != 0 || status & RSP_FIFO_AVAILABLE_DATA_MASK != 0 {
            return Err(Fault::Fifo(irq).into());
        }
        if esr != 0 {
            return Err(Fault::Syndrome(esr).into());
        }
        if code != 0 && !(header.op == Operation::Clear && code == SLOT_EMPTY_ERROR) {
            return Err(Fault::Status {
                op: header.op as u8,
                code,
            }
            .into());
        }
        if header.op == Operation::ReadSoftware && policy != [SOFTWARE_POLICY, 2] {
            return Err(Fault::Policy.into());
        }
        Ok(())
    }
}
