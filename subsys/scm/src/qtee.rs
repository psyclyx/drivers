//! Secure client handling of explicit busy rejections. Linux:
//! smcinvoke.c prepare_send_scm_msg and qseecom.c __qseecom_scm_call2_locked.
use crate::{Error, Fault, Invalid, Mode, Reply, Request, Result, Scm, Wait};
use hw::{Bound, Hal, Kind, error::BusError, time::ms, wait::Paced};
/// The vendor allows 67 retries at a minimum interval of 30 ms.
pub const BUSY: Bound = Bound::new(ms(67 * 30), ms(30));
/// Select which replies explicitly decline an operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Service {
    /// SMCINVOKE retries only a transport-level EBUSY.
    Object,
    /// QSEE also recognizes the documented application-busy result.
    Application,
}
impl Service {
    /// Check the QSEE service status, accepting either a 32-bit or a
    /// sign-extended negative code. Other failures are never retried.
    pub const fn rejected_busy(self, reply: Reply) -> bool {
        const BUSY32: u64 = (-315i32).cast_unsigned() as u64;
        const BUSY64: u64 = (-315i64).cast_unsigned();
        matches!(self, Self::Application) && matches!(reply.0[0], BUSY32 | BUSY64)
    }
    /// Make a standard nonretrying monitor call per attempt. Only
    /// explicit pre-acceptance busy rejections consume the retry budget.
    /// A [`Wait::Busy`] timeout means every attempt was rejected. A
    /// transport timeout remains [`Fault::Transport`] with uncertain delivery.
    pub async fn call(
        self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        request: Request,
        busy: Bound,
    ) -> Result<Reply> {
        if busy.poll.is_zero() && !busy.limit.is_zero() {
            return Err(Error::Invalid(Invalid::Timing));
        }
        let request = request.with_mode(Mode::Once);
        let mut wait = Paced::start(h, Wait::Busy, busy);
        loop {
            match s.call(h, &request).await {
                Ok(reply) if !self.rejected_busy(reply) => return wait.ready(Ok(reply)),
                Err(e) if !s.rejected_busy(&e) => {
                    return Err(match e.bus_kind() {
                        Kind::Gone => Error::Gone,
                        k => Error::Device(Fault::Transport(k)),
                    });
                }
                _ => {}
            }
            let next = h.now().saturating_add(busy.poll);
            loop {
                wait.not_yet_unread_in(next.since(h.now())).await?;
                if h.now() >= next {
                    break;
                }
            }
        }
    }
}
