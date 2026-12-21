//! GSA Trusty hardware manager protocol. linux: hwmgr-ipc.h,
//! gsa_core.c (gsa_tz_send_hwmgr_state_cmd) and gsa_aoc.h.
use crate::{Error, Fault, Invalid, Result, Wait};
use gsa::{Image, Reply, Request, Session};
use hw::{Bound, Diag, Sleep};
use ipc::Packet;
/// Bind the transport to this port before sending a command.
pub const PORT: &str = Image::Aoc.port();
const BAD: Error = Error::Device(Fault::Manager);

/// Hardware manager state, independent of service availability.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[repr(u32)]
pub enum Status {
    /// Image absent. AoC held in reset.
    Inactive = 0,
    /// Image authenticated and held in reset.
    Loaded = 1,
    /// Released from reset.
    Running = 2,
}
/// Commands defined by gsa_aoc.h.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[repr(u32)]
pub enum Command {
    /// Read state without a transition.
    Get = 0,
    /// Start the authenticated image.
    Start = 1,
    /// Return a running AoC to reset.
    Shutdown = 4,
    /// Release the A32.
    ReleaseReset = 5,
    /// Force reset.
    Reset = 6,
}
fn service(e: gsa::Error) -> Error {
    match e {
        gsa::Error::Gone => Error::Gone,
        gsa::Error::Timeout {
            waiting_for,
            timeout,
        } => Error::Timeout {
            waiting_for: match waiting_for {
                gsa::Wait::Send => Wait::Send,
                gsa::Wait::Reply => Wait::Reply,
            },
            timeout,
        },
        gsa::Error::Device(gsa::Fault::Status(code)) => Error::Device(Fault::Status(code)),
        gsa::Error::Device(gsa::Fault::Transport(kind)) => Error::Device(Fault::Bus(kind)),
        gsa::Error::Invalid(gsa::Invalid::Timing) => Error::Invalid(Invalid::Timing),
        _ => BAD,
    }
}
async fn exchange<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
    p: &mut P,
    h: &H,
    request: Request,
    bound: Bound,
) -> Result<Reply> {
    let mut session = Session::new(Image::Aoc, bound).map_err(service)?;
    session.begin(h, request).map_err(service)?;
    session
        .send(h, |bytes| p.try_send(bytes))
        .await
        .map_err(service)?;
    session
        .recv(h, |bytes| p.try_recv(bytes))
        .await
        .map_err(service)
}
/// Issue a state command. The protocol has no request ID. Rebind on
/// cancellation, timeout or malformed response before any further use.
pub async fn command<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
    p: &mut P,
    h: &H,
    cmd: Command,
    bound: Bound,
) -> Result<Status> {
    let command = match cmd {
        Command::Get => gsa::Command::Get,
        Command::Start => gsa::Command::Start,
        Command::Shutdown => gsa::Command::Shutdown,
        Command::ReleaseReset => gsa::Command::ReleaseReset,
        Command::Reset => gsa::Command::Reset,
    };
    match exchange(p, h, Request::State(command), bound).await? {
        Reply::State(gsa::Status::Inactive) => Ok(Status::Inactive),
        Reply::State(gsa::Status::Loaded) => Ok(Status::Loaded),
        Reply::State(gsa::Status::Running) => Ok(Status::Running),
        _ => Err(BAD),
    }
}
/// Release GSA ownership after stopping the processor.
pub async fn unload<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
    p: &mut P,
    h: &H,
    bound: Bound,
) -> Result<()> {
    exchange(p, h, Request::Unload, bound).await.map(|_| ())
}
