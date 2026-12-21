//! DPCD transfers and receiver status waits.
use crate::{Error, Fault, Result, Wait};
use dp::hdcp::{Status, Version, legacy, modern};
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
    addr: u32,
    data: &mut [u8],
) -> Result<()> {
    Window::linear(addr)
        .read(a, h, data)
        .await
        .map_err(|e| aux(addr, e))
}
pub(crate) async fn write(
    a: &mut (impl Aux + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
    addr: u32,
    data: &[u8],
) -> Result<()> {
    Window::linear(addr)
        .write(a, h, data)
        .await
        .map_err(|e| aux(addr, e))
}
pub(crate) async fn fifo(
    a: &mut (impl Aux + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
    data: &mut [u8],
) -> Result<()> {
    Window::fifo(legacy::KSV_FIFO, legacy::FIFO_BYTES)
        .read(a, h, data)
        .await
        .map_err(|e| aux(legacy::KSV_FIFO, e))
}
pub(crate) async fn status(
    a: &mut (impl Aux + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
    version: Version,
) -> Result<Status> {
    let address = match version {
        Version::V13 => legacy::BSTATUS,
        Version::V22 => modern::RX_STATUS,
    };
    let mut value = [0];
    read(a, h, address, &mut value).await?;
    Ok(Status {
        version,
        raw: value[0],
    })
}
// linux: auth22-ake.c check_h_prime_ready, check_pairing_ready,
// auth22-repeater.c auth22_wait_for_receiver_id_list, auth13.c
// hdcp13_dplink_repeater_auth. Always check failure before readiness.
pub(crate) async fn ready(
    a: &mut (impl Aux + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
    label: Wait,
    bound: Bound,
) -> Result<()> {
    let version = if label == Wait::Selectors {
        Version::V13
    } else {
        Version::V22
    };
    let mut w = Paced::start(h, label, bound);
    loop {
        let st = status(a, h, version).await?;
        if st.failed() || st.reauthenticate() {
            return Err(Fault::Sink(st).into());
        }
        let available = match label {
            Wait::Hash => st.h_prime(),
            Wait::Pair => st.pairing(),
            _ => st.ready(),
        };
        if available {
            return w.ready(Ok(()));
        }
        if version == Version::V22 && st.raw != 0 {
            return Err(Fault::Sink(st).into());
        }
        w.not_yet(st.raw).await?;
    }
}
pub(crate) fn transient(e: Error) -> bool {
    matches!(
        e,
        Error::Device(Fault::Aux {
            kind: Kind::Device | Kind::Timeout,
            ..
        }) | Error::Timeout {
            waiting_for: Wait::Hash | Wait::Pair | Wait::Receivers,
            ..
        }
    )
}
