//! DPCD access and receiver status.
use crate::{Error, Fault, Result, Wait};
use dp::hdcp::{Capabilities, Status, Version, modern};
use dp_aux::{Aux, Window};
use hw::{Bound, Diag, Kind, Sleep, error::BusError, wait::Paced};

fn aux<E: BusError>(address: u32, e: dp_aux::Error<E>) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        kind => Fault::Aux {
            address,
            confirmed: e.confirmed(),
            kind,
        }
        .into(),
    }
}
pub(crate) async fn read(
    a: &mut (impl Aux + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
    address: u32,
    data: &mut [u8],
) -> Result<()> {
    let r = Window::linear(address).read(a, h, data).await;
    r.map_err(|e| aux(address, e))
}
pub(crate) async fn write(
    a: &mut (impl Aux + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
    address: u32,
    data: &[u8],
) -> Result<()> {
    let r = Window::linear(address).write(a, h, data).await;
    r.map_err(|e| aux(address, e))
}
/// Whether the sink offers HDCP 2.2.
/// linux: dp_hdcp2p2.c dp_hdcp2p2_supported.
pub async fn capable(
    a: &mut (impl Aux + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
) -> Result<bool> {
    let mut caps = [0; 3];
    read(a, h, modern::RX_CAPS, &mut caps).await?;
    Ok(Capabilities::modern(caps).capable)
}
/// Linux reads this only if CP_IRQ is set in the service vector. The
/// owner of the link may have cleared that bit, so it is not consulted.
pub(crate) async fn status(
    a: &mut (impl Aux + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
) -> Result<Status> {
    let mut raw = [0];
    read(a, h, modern::RX_STATUS, &mut raw).await?;
    Ok(Status {
        version: Version::V22,
        raw: raw[0],
    })
}
/// The sink gave up on this authentication.
/// linux: sde_hdcp_2x.c abort_mask.
pub(crate) const fn aborted(s: Status) -> bool {
    s.reauthenticate() || s.failed()
}
/// Wait until the sink has the message for this label.
/// linux: sde_hdcp_2x_wait_for_response, dp_hdcp2p2_link_check. Linux
/// waits for CP_IRQ. The status byte tells the same without the interrupt.
pub(crate) async fn ready(
    a: &mut (impl Aux + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
    label: Wait,
    bound: Bound,
) -> Result<()> {
    let mut w = Paced::start(h, label, bound);
    loop {
        let s = status(a, h).await?;
        if aborted(s) {
            return Err(Fault::Sink(s.raw).into());
        }
        let there = match label {
            Wait::Hash => s.h_prime(),
            Wait::Pairing => s.pairing(),
            _ => s.ready(),
        };
        if there {
            return w.ready(Ok(()));
        }
        w.not_yet(s.raw).await?;
    }
}
