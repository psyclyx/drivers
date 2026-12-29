//! # halos-qcom-ssr
//!
//! Qualcomm remote processor restart sequencing, SSCTL v2 system monitor,
//! legacy RPMsg monitor and GLINK edge cleanup. Linux references are
//! drivers/soc/qcom/{msm_subsystem_restart,msm_glink_ssr,sysmon-qmi}.c
//! and drivers/remoteproc/qcom_sysmon.c.
//!
//! ## Layers
//!
//! [`Controller`] orders local and remote restart actions. Optional
//! [`User`] slots share boot and shutdown. [`Sysmon`] and
//! [`CleanupClient`] implement the exchanges over [`ipc::Packet`]. [`wire`]
//! defines GLINK SSR and legacy RPMsg frames. The SSCTL schema lives in
//! [`qmi::ssctl`]. [`snapshot`] reads a quiescent SMEM failure record.
//!
//! ## Who owns what
//!
//! The caller supplies the restart order, groups and GLINK subscriptions.
//! It owns crash detection, service discovery, quiescence, resource lifetime,
//! recovery policy and actual processor power transitions. The controller
//! owns sequencing, operation tickets and acknowledged online state.
//!
//! ## Concurrency contract
//!
//! Use one controller per ordered restart domain. Serialize each processor's
//! system monitor and each cleanup channel separately. After a timeout or
//! cancellation, resume the outstanding exchange on the same endpoint. Only
//! reset its state once the old peer has been drained or disconnected.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Register | [`Controller::new`] | subsys_register |
//! | Request | [`Controller::begin`] | subsys_start, subsys_stop, subsystem_restart_dev |
//! | Share | [`Controller::vote`] | subsystem_get, subsystem_put |
//! | Dispatch | [`Controller::next`] | notify_each_subsys_device |
//! | Monitor | [`Sysmon::execute`] | sysmon_send_event, sysmon_send_shutdown |
//! | Cleanup | [`CleanupClient::execute`] | glink_ssr_ssr_cb |
//! | Acknowledge | [`Controller::complete`] | subsys_set_state |
//! | Recover | [`Controller::recover`] | subsystem_restart_wq_func |
//!
//! ## Wiring it into a kernel
//!
//! Bind one [`Sysmon`] per connected SSCTL service instance or legacy endpoint.
//! Bind each [`CleanupClient`] to its GLINK SSR channel. Forward [`Action::Stop`]
//! and [`Action::Boot`] to a remote processor controller such as Qualcomm PAS.
//! Complete actions only after the operation succeeds or a notification is
//! explicitly waived by the host. Call [`Controller::powerup_failed`] for a
//! failed boot after hardware quiescence. Never restart DMA until the host
//! and surviving peers have retired their old mappings.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-ssr";
#[cfg(kani)]
mod proofs;

mod client;
mod control;
pub mod error;
pub mod wire;
pub use client::{CleanupClient, Exchange, Outcome, Progress, Reason, Sysmon};
pub use control::{Action, Controller, Demand, Node, Phase, Route, State, Task, Ticket, User};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use hw::{Barrier, Bound, DmaBuffer, Fence, time::ms};
pub use qmi::ssctl::{Driven, Event, Request, Stage};
/// System monitor transport.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protocol {
    /// Legacy RPMsg monitor.
    Legacy,
    /// SSCTL v2 with command response.
    Ssctl,
    /// SSCTL v2 requiring shutdown acknowledgment via indication or IRQ.
    Confirmed,
    /// SSCTL v2 as Linux 6.12 uses it on SM8850: only the shutdown
    /// acknowledgment, by IRQ or indication, tells whether a shutdown worked.
    /// It is waited for even when the request was rejected.
    /// linux: ssctl_request_shutdown
    Acknowledged,
}

/// Wait budgets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// SSCTL request.
    pub monitor: Bound,
    /// Shutdown acknowledgment.
    pub shutdown: Bound,
    /// Legacy RPMsg request.
    pub legacy: Bound,
    /// GLINK cleanup.
    pub cleanup: Bound,
}

impl Timeouts {
    /// Kernel SERVER_TIMEOUT, SHUTDOWN_TIMEOUT, legacy monitor and GLINK waits.
    pub const LINUX: Self = Self {
        monitor: Bound::new(ms(500), ms(1)),
        shutdown: Bound::new(ms(10_000), ms(1)),
        legacy: Bound::new(ms(5000), ms(1)),
        cleanup: Bound::new(ms(1000), ms(1)),
    };
    /// Linux 6.12 on SM8850 gives SSCTL requests five seconds as well.
    /// linux: qcom_sysmon.c and qcom_glink_ssr.c
    pub const SM8850: Self = Self {
        monitor: Bound::new(ms(5000), ms(1)),
        ..Self::LINUX
    };
}
/// Maximum storage for the SMEM subsystem failure reason including a terminator.
pub const FAILURE_BYTES: usize = 256;
/// Read the SMEM failure reason after the producer has stopped writing.
/// An empty item or first-byte NUL denotes no supplied reason.
///
/// linux: drivers/soc/qcom/subsys-pil-tz.c, log_failure_reason.
pub fn snapshot<'a>(
    h: &(impl Barrier + ?Sized),
    item: &(impl DmaBuffer + ?Sized),
    out: &'a mut [u8; FAILURE_BYTES],
) -> Option<&'a [u8]> {
    let count = item.len().min(FAILURE_BYTES);
    if count == 0 {
        return None;
    }
    item.sync_for_cpu(0, count);
    h.fence(Fence::DmaRead);
    item.read_bytes(0, &mut out[..count]);
    let available = &out[..count - 1];
    let n = available
        .iter()
        .position(|b| *b == 0)
        .unwrap_or(available.len());
    (n != 0).then_some(&available[..n])
}
