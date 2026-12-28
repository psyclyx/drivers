//! Object interface of the trusted application `hdcp2p2`.
use crate::{Error, Fault, Result};
use core::future::Future;
use hw::{Diag, Kind, Sleep, error::BusError};

/// Methods of the application object, without key provisioning.
/// linux: hdcp2p2.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Method {
    /// Check the device keys. No arguments.
    VerifyKey = 1,
    /// Create a transmitter. In: session. Out: context.
    TransmitterInit = 2,
    /// Destroy a transmitter. In: context.
    TransmitterDeinit = 3,
    /// Process a message of the sink. In: message, context. Out: timeout,
    /// flag and state, then the next message.
    Received = 4,
    /// Turn the cipher on. In: context.
    SetHardwareKey = 6,
    /// Ask for the stream list. In: context. Out: message, timeout.
    QueryStreamType = 7,
    /// Open the application. In: client version. Out: application version.
    Init = 8,
    /// Close the application. No arguments.
    Deinit = 9,
    /// Out: application version.
    Version = 10,
    /// Open a session. In: device type. Out: session.
    SessionInit = 11,
    /// Close a session. In: session.
    SessionDeinit = 12,
    /// Begin the authentication. In: context. Out: timeout, flag and new
    /// context, then the first message.
    StartAuth = 13,
}
/// Completed call.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Reply {
    /// Zero for success, otherwise a code of the application.
    pub status: i32,
    /// Bytes in each output buffer.
    pub written: [usize; 2],
}
/// The loaded application.
///
/// Arguments go in the given order, inputs first. Numbers are little endian.
/// A call that was dropped may still run. The implementation must wait for
/// its end before the next one.
pub trait Application {
    /// Transport failure.
    type Error: BusError;
    /// Invoke a method on the object.
    fn invoke<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        method: Method,
        input: &[&[u8]],
        output: &mut [&mut [u8]],
    ) -> impl Future<Output = core::result::Result<Reply, Self::Error>>;
}
impl<A: Application + ?Sized> Application for &mut A {
    type Error = A::Error;
    fn invoke<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        method: Method,
        input: &[&[u8]],
        output: &mut [&mut [u8]],
    ) -> impl Future<Output = core::result::Result<Reply, Self::Error>> {
        (**self).invoke(h, method, input, output)
    }
}
/// Invoke and require success. Returns the bytes in each output.
pub(crate) async fn call(
    app: &mut impl Application,
    h: &(impl Sleep + Diag + ?Sized),
    method: Method,
    input: &[&[u8]],
    output: &mut [&mut [u8]],
) -> Result<[usize; 2]> {
    let reply = app
        .invoke(h, method, input, output)
        .await
        .map_err(|e| match e.bus_kind() {
            Kind::Gone => Error::Gone,
            kind => Fault::Transport(kind).into(),
        })?;
    if reply.status != 0 {
        let status = reply.status;
        return Err(Fault::Status { method, status }.into());
    }
    for (len, room) in reply.written.into_iter().zip(output) {
        if len > room.len() {
            return Err(Fault::Size { method, len }.into());
        }
    }
    Ok(reply.written)
}
/// Call with one number at most in each direction.
pub(crate) async fn number(
    app: &mut impl Application,
    h: &(impl Sleep + Diag + ?Sized),
    method: Method,
    input: Option<u32>,
) -> Result<u32> {
    let bytes = input.unwrap_or(0).to_le_bytes();
    let input: &[&[u8]] = if input.is_some() { &[&bytes] } else { &[] };
    let mut out = [0; 4];
    let len = call(app, h, method, input, &mut [&mut out]).await?[0];
    if len != out.len() {
        return Err(Fault::Size { method, len }.into());
    }
    Ok(u32::from_le_bytes(out))
}
/// Call without results.
pub(crate) async fn order(
    app: &mut impl Application,
    h: &(impl Sleep + Diag + ?Sized),
    method: Method,
    input: Option<u32>,
) -> Result<()> {
    let bytes = input.unwrap_or(0).to_le_bytes();
    let input: &[&[u8]] = if input.is_some() { &[&bytes] } else { &[] };
    call(app, h, method, input, &mut []).await?;
    Ok(())
}
