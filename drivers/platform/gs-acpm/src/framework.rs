//! Framework service commands in acpm.c and acpm_ipc_ctrl.h.
use hw::{Diag, Sleep};
use ipc::Rpc;
/// Test the service and measure round trip time on the caller's clock.
pub async fn ping<H: Sleep + Diag + ?Sized, B: Rpc<4> + ?Sized>(
    bus: &mut B,
    h: &H,
) -> Result<(), B::Error> {
    bus.call(h, [1 << 23, 0, 0, 0]).await.map(|_| ())
}
/// Logging destination.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Output {
    /// Serial console.
    Uart,
    /// Shared memory log.
    Log,
}
/// Set the priority mask or query it with `None`. Returns the firmware words.
pub async fn priority<H: Sleep + Diag + ?Sized, B: Rpc<4> + ?Sized>(
    bus: &mut B,
    h: &H,
    output: Output,
    mask: Option<u64>,
) -> Result<u64, B::Error> {
    let which = u32::from(output == Output::Log) | (u32::from(mask.is_none()) << 1);
    let value = mask.unwrap_or(0);
    let reply = bus
        .call(
            h,
            [1 << 13 | which << 14, value as u32, (value >> 32) as u32, 0],
        )
        .await?;
    Ok(u64::from(reply[1]) | (u64::from(reply[2]) << 32))
}
/// Notify the framework of impending platform shutdown.
pub async fn shutdown<H: Sleep + Diag + ?Sized, B: Rpc<4> + ?Sized>(
    bus: &mut B,
    h: &H,
) -> Result<(), B::Error> {
    bus.call(h, [(1 << 14) | 5, 0, 0, 0]).await.map(|_| ())
}
/// Request firmware WFI after shutting down dependent services.
pub async fn sleep<H: Sleep + Diag + ?Sized, B: Rpc<4> + ?Sized>(
    bus: &mut B,
    h: &H,
) -> Result<(), B::Error> {
    bus.call(h, [1 << 22, 0, 0, 0]).await.map(|_| ())
}
