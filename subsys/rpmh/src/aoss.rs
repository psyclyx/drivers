//! Messages to the always-on processor. linux: include/linux/soc/qcom/qcom_aoss.h.
use core::future::Future;
use hw::{Diag, Sleep, error::BusError};

/// Longest message. linux: QMP_MSG_LEN less the terminator. Mainline has
/// room for 63 bytes only.
pub const LENGTH: usize = 99;

/// The text channel to the always-on processor. Messages are short
/// attribute lists such as `{class: cx_mol, res: cx, val: 1}`.
pub trait Aoss {
    /// Mailbox error.
    type Error: BusError;
    /// Send one message of at most [`LENGTH`] bytes, without a terminator,
    /// and wait until the processor has taken it. linux: qmp_send.
    fn send<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        message: &[u8],
    ) -> impl Future<Output = Result<(), Self::Error>>;
}
impl<A: Aoss + ?Sized> Aoss for &mut A {
    type Error = A::Error;
    fn send<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        message: &[u8],
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).send(h, message)
    }
}
