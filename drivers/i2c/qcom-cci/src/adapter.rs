//! `i2c::I2c` binding for one controller master. The adapter preserves a
//! register-address write and repeated START in one CCI command list.

use crate::{Controller, Error, Invalid, Master, Operation, Result, Unsupported};
use hw::{Diag, Mmio, Sleep};
use i2c::{
    Adapter, Addr, Buf, Func, I2c, Msg, MsgFlags,
    batch::{Sequencer, Write},
};

/// Short exclusive borrow of a master. Use the controller's synchronous
/// submission API to run both masters concurrently.
pub struct Port<'a, M> {
    ctrl: &'a mut Controller<M>,
    master: Master,
}

impl<M: Mmio> Controller<M> {
    /// Select a master for the generic I²C transfer API.
    pub fn port(&mut self, master: Master) -> Port<'_, M> {
        Port { ctrl: self, master }
    }
}

impl<M: Mmio> Adapter for Port<'_, M> {
    type Error = Error;
    fn functionality(&self) -> Func {
        Func::I2C
    }
}

fn group(msgs: &[Msg<'_>]) -> usize {
    msgs.iter()
        .position(|m| m.flags.contains(MsgFlags::STOP))
        .map_or(msgs.len(), |n| n + 1)
}

fn op<'a>(msgs: &'a [Msg<'_>]) -> Result<Operation<'a>> {
    match msgs {
        [m] => Ok(match &m.buf {
            Buf::Write(data) => Operation::Write(data),
            Buf::Read(out) => Operation::Read {
                prefix: &[],
                len: out.len(),
            },
        }),
        [a, b] if a.addr == b.addr => match (&a.buf, &b.buf) {
            (Buf::Write(bytes), Buf::Read(out)) if !bytes.is_empty() => Ok(Operation::Read {
                prefix: bytes,
                len: out.len(),
            }),
            _ => Err(Unsupported::Combined.into()),
        },
        _ => Err(Unsupported::Combined.into()),
    }
}

impl<M: Mmio> Port<'_, M> {
    async fn submit_error<H: Sleep + Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        if e != Error::Gone && self.ctrl.status(self.master) == crate::Status::Failed {
            let cleanup = self.ctrl.recover(h, self.master).await;
            if cleanup == Err(Error::Gone) {
                return Error::Gone;
            }
            hw::ignore(h, crate::Wait::Recovery(self.master as u8), cleanup);
        }
        e
    }
}

// linux: cam_cci_i2c_write and cam_cci_data_queue. Submit one
// WAIT_SYNC or LOCK command, the complete list and one report.
impl<M: Mmio> Sequencer for Port<'_, M> {
    type Trigger = crate::SyncPoint;

    fn check_batch(
        &self,
        addr: Addr,
        writes: &[Write<'_>],
        trigger: Option<Self::Trigger>,
    ) -> Result<()> {
        self.ctrl
            .validate(
                self.master,
                addr,
                Operation::Batch {
                    writes,
                    sync: trigger,
                },
            )
            .map(|_| ())
    }

    async fn batch<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        addr: Addr,
        writes: &[Write<'_>],
        trigger: Option<Self::Trigger>,
    ) -> Result<()> {
        let op = Operation::Batch {
            writes,
            sync: trigger,
        };
        if let Err(e) = self.ctrl.submit(self.master, addr, op) {
            return Err(self.submit_error(h, e).await);
        }
        self.ctrl.wait(h, self.master, &mut []).await
    }
}

impl<M: Mmio> I2c for Port<'_, M> {
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msgs: &mut [Msg<'_>],
    ) -> Result<()> {
        if msgs.is_empty() {
            return Err(Invalid::Length(0).into());
        }
        // Preflight the entire list, including explicit STOP boundaries.
        for m in msgs.iter() {
            if !m.flags.without(MsgFlags::STOP).is_empty() {
                return Err(Unsupported::Flags(m.flags.0).into());
            }
        }
        let mut rest = &*msgs;
        while !rest.is_empty() {
            let (part, tail) = rest.split_at(group(rest));
            self.ctrl.validate(self.master, part[0].addr, op(part)?)?;
            rest = tail;
        }
        let mut rest = msgs;
        while !rest.is_empty() {
            let n = group(rest);
            let (part, tail) = rest.split_at_mut(n);
            if let Err(e) = self.ctrl.submit(self.master, part[0].addr, op(part)?) {
                return Err(self.submit_error(h, e).await);
            }
            let out = match &mut part[n - 1].buf {
                Buf::Write(_) => &mut [][..],
                Buf::Read(data) => &mut **data,
            };
            self.ctrl.wait(h, self.master, out).await?;
            rest = tail;
        }
        Ok(())
    }
}
