# halos-qcom-ssr

Qualcomm subsystem restart ordering, remote monitor exchanges and GLINK
cleanup. The protocol and transition order follow the Linux
[restart controller](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/msm_subsystem_restart.c),
[SSCTL monitor](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/sysmon-qmi.c),
[RPMsg monitor](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/remoteproc/qcom_sysmon.c),
[GLINK SSR notifier](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/msm_glink_ssr.c)
and [peripheral loader](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/subsys-pil-tz.c).

On SM8850 (Linux 6.12) remoteproc has taken the place of the restart
controller, and `drivers/remoteproc/qcom_sysmon.c` with
`drivers/rpmsg/qcom_glink_ssr.c` that of the monitors. The GLINK message
and its wait are the same. Use there:

- `Timeouts::SM8850`: SSCTL requests have five seconds, not 0.5.
- `Protocol::Acknowledged`: the shutdown-ack IRQ or the indication decides,
  even after a rejection.
- `Request::Counted` for lifecycle events, with the number of times the
  receiving processor was stopped. On a rejection with result 1, send
  `Request::Event`.

Its loader has no restart groups and no votes. A processor that starts is
told only about those that run. Before a shutdown it waits up to half a
second for the SSCTL service. The modem can offer version 1 of it with
instance 0, which takes only shutdowns. The host has to do these.

## Integration

1. Register a caller-owned ordered list of unique `Node` names with the
   current power state, monitor protocol and optional restart group.
   Register `Route` subscriptions from stopped processors to each
   surviving GLINK cleanup peer. A route label can differ from the name
   carried by SSCTL. No group, route or processor identity is implicit.
2. Open the peer's `glink_ssr` channel for `CleanupClient`. Connect
   `Sysmon` to the chosen QRTR SSCTL v2 instance or to `sys_mon` for
   the legacy monitor. Drain old notifications and IRQ latches before
   binding. Each client owns its sequence and a single pending request.
3. Start the selected `Demand` and drain `Controller::next`. Dispatch
   local callbacks and monitor events in order. Use `Request::Shutdown`
   for ordinary shutdown. A forced restart uses the stop handshake on
   healthy members only. The PAS adapter maps `force_stop` to
   `Stop::Graceful` and other stops to `Stop::Immediate`.
4. Confirm each task with its ticket after successful execution. The
   same task remains pending until confirmation. For an optional
   notification, the caller can explicitly waive delivery. A stopped
   group stays offline through GLINK cleanup, optional dump collection
   and release. Only then does boot start. Newly online monitors learn
   other members' last reported stages.
5. If a boot fails and hardware is quiescent, call `powerup_failed`.
   Finish local and GLINK notifications until `next` reports the boot
   error. Use `abort` for an uncertain operation. In either case, retire
   active work and verify actual processor state before `recover`.

The monitor supports event, shutdown and counted failure-reason requests.
The legacy monitor supports before-shutdown events and shutdown.
`Protocol::Confirmed` also requires a readiness indication or physical
shutdown-ack edge. For a physical IRQ, alternate `step` calls and
`acknowledge` with bounded waits. After a published request reaches
the response deadline, `response_expired` starts the independent
acknowledgment phase. `finish` does both waits automatically for a
packet-based peer. A negative response wins over an early indication.
A dropped future can resume without republishing. A boot change rejects
both late acknowledgements and queued commands on legacy, SSCTL and
GLINK cleanup channels. Disconnect a failed
peer and discard queued data before `reset`. Rebind before sequence
rollover if stale replies could remain in flight.

`snapshot` reads a quiescent SMEM failure item, bounded to the kernel's
256-byte record. The host owns crash detection, memory pinning, firmware
selection, dump policy, callback priorities and retry limits. No host
panic or automatic crash-loop policy is imposed.

## Shared remote processors

The [ADSP loader](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp/adsp-loader.c)
and [CDSP loader](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/qdsp6v2/cdsp-loader.c)
take references through the restart framework. Register each independent
reference as a stable `User` slot in `Controller::with_users`. Represent
an already running managed processor with at least one initial hold.
The host assigns slots and orders acquisitions across dependent devices.

- `vote` starts a transition on the first acquisition or final release.
  A returned `Some` identifies the demand already in progress. Dispatch
  `next` to completion. Other acquisitions and releases commit immediately.
  Each slot carries a single replaceable request. Use independent slots
  for consumers that can release separately.
- `holders` counts committed references. `ready` checks that the holder is
  online and the restart domain is idle. Rebind processor services after
  restart before resuming traffic. A coupled restart keeps all references.
- Recover cancelled or failed hardware operations first. On `recover`,
  the controller commits the pending change only when the verified power
  state matches the request. A failed restart can leave a held processor
  offline. Requesting it again retries boot. Releasing the reference
  while offline never initiates a boot. If reconciliation revealed a
  running processor without any holder, explicitly claim it or vote it off.

Normal shutdown publishes `Action::Release` after surviving peers have
completed GLINK cleanup. Use `Node::direct_shutdown` for firmware that
skips the ordinary monitor shutdown request. This preserves notifications
sent to that monitor when other processors transition.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| GLINK header, sequence and restart membership | T3 | Eight Kani harnesses and arbitrary names, packets, groups and reference sequences |
| Restart, error and recovery paths | T2 | Synthetic SSCTL and legacy peers plus boot, watchdog, restart and shutdown with the PAS driver |
| IPC transports | T2 | Real QRTR, GLINK, SMEM and IPCC, ordering audits and removal at all 70 SSCTL and 54 cleanup accesses |

The SMEM reason audit leases a real private item, checks the bounded
read and its DMA ordering, then removes the TCSR mutex at each of 10
accesses. Cancelling authenticated startup before readiness and losing
the VM reclaim response keep the restart domain blocked until PAS
confirms exclusive host ownership and synchronizes the image.

All 36 tests passed natively and under Miri with four randomized
cases per property. They cover shared references, confirmed power recovery,
both readiness orders, late replies, cancellation,
malformed packets, phase ordering, failure cleanup and recovery. The
WASI example runs a complete simulated crash and restart. With NopHal
and the packet model, debug x86-64 Send futures occupy 296 bytes for
monitor execution, 240 for resumption, 288 for GLINK cleanup and 240
for its resumption. Both benchmark paths compile. No physical processor
or production firmware was used.
