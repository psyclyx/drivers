# halos-qcom-icnss (`qcom_icnss`)

Integrated Qualcomm WLAN subsystem control, from an authenticated
v01 QRTR service record to WLAN mode selection. The implementation
supports the WCN3990 shared-memory path in both ICNSS2 and mainline
ath10k. Runtime dependencies are `hw`, `ipc`, `qrtr`, `qmi`,
`regulator` and `scm`.

## Scope and sources

| Linux source | Implementation |
|---|---|
| `drivers/soc/qcom/icnss2/main.c` | Service arrival, rising fatal and early-crash inputs, retained firmware, initial votes, readiness, MAC provisioning, mode teardown and restart handling |
| `drivers/soc/qcom/icnss2/power.c` | Sequencer, per-rail voltage, load, settle and enable, chain 1 suppression, optional reference, unvote, voltage trips and PSF steps |
| `drivers/soc/qcom/icnss2/qmi.c` | Indication masks, capability, MSA, mode, config, feature mask, DMS and WLAN MAC, XO, battery, power save and wake votes |
| `drivers/net/wireless/cnss_utils/{device_management,wlan_firmware}_service_v01.{c,h}` | Wire schemas in `spec/qmi` |
| `drivers/net/wireless/ath/ath10k/qmi.c` | Host capability variants, SCM grants, MSA interval, board data segmentation, calibration report and final-segment quirk |
| `drivers/net/wireless/ath/ath10k/snoc.c` | Host power ordering relative to mode, configuration and shutdown |

`protocol` owns a transaction counter, the pending command and separate
borrowed transmit and receive workspaces. `event` retains firmware
identity, status, pin and hang diagnostics and a bounded FIFO for
calibration work. `ctrl` owns startup and readiness. `runtime` handles
operational commands, sleep, stop and recovery. `provision` implements
DMS and two-way calibration file transfer. `power` retains the resource
ledger. `policy` checks shared ranges and voltage thresholds.

## Integration and ownership

1. Keep the modem shared area reserved. Supply its physical extent and
   either `Permissions::Fixed` or an explicit assignment granule. Supply
   the available rails and votes with `Plan`. The optional secure
   assignment adapter `power::Grants` tracks successful transfers. Bind
   it to a host-owned carveout. Use a 64-byte aligned scratch allocation
   of at least `ASSIGNMENT_BYTES` bytes, disjoint from the entire MSA.
   Supply a monitor that completes each transfer synchronously once
   accepted. `power::assign_region` is available for untracked calls.
2. Choose `Config::icnss` or `Config::ath10k` and adjust the profile for
   firmware capabilities. Reserve a dedicated local QRTR socket and
   resolve `WLFW` and optionally `DMS`. Keep its receive queue and the
   intervening transports large enough for concurrent service traffic.
3. Give `Controller::<N>::new` independent buffers. `wlfw::MAX_MESSAGE`
   covers the largest file datagram in both directions. Without file
   transfers, allow `wlfw::MAX_CONFIG` bytes for transmission and at least
   346 bytes for receipt. N limits queued calibration work.
4. Supply a bounded async resource callback accepting `(Resource, bool)`.
   True asks for acquisition, false asks for release. Callback success
   commits the change. An explicit refusal preserves the previous vote.
   A cancelled action may have reached hardware. Recover the provider
   and retry idempotently, including an interrupted release. The
   controller conservatively tracks every outstanding grant.
   `Resource::Assignment` grants read/write access to MSS_MSA and WLAN
   and adds WLAN_CE only for non-secure regions. Keep firmware and copy
   engines isolated before revocation. For each regulator, keep one
   `power::Supply` and one dedicated `regulator::demand::Consumer`.
   Route `resource.rail()` calls to `Supply::change`. This supports
   pre-enable constraints, delayed settling, persistent rails and
   post-probe release of voltage floors and load. Other clients such
   as Bluetooth hold independent slots on the same regulator.
5. Call `start`. For host-supplied board data, call `wait_msa`, inspect
   `identity` to select the board file, call `board` and `calibration`.
   Call `wait_ready` in either profile. Service queued downloads and
   updates with `supply_calibration` and `fetch_calibration`. Only save
   the bytes of a fully successful update.
6. Call `provision` with a DMS server if required. Apply platform policy
   for an unprovisioned address. Pass the transport's target CE layout
   and service table to `enable` and then initialize the host copy engines.
7. Call `pump` on socket events between commands. A command also services
   indications while waiting. The same socket must preserve send order.
   Call `check_transport` on each newly borrowed socket before relying
   on cached identity, readiness or wake references. Commands check
   automatically. A changed `ipc::Datagram::generation`, including loss
   of generation support, marks the controller removed before further
   messages or power operations. A service or node can disappear during
   one boot. Forward those notifications separately.
   Use the optional wake and power-save messages only on supporting
   firmware. Quiesce the host data plane before sleep or mode off.
8. `stop` selects mode off and returns nonpersistent votes. It can
   supersede an unconfirmed command after host quiescence. An error
   sending the datagram can occur after producer publication. Keep a
   pending command pinned until stop or reset, as for a lost reply.
   Shared memory
   remains granted across mode changes. On a restart indication, quiesce
   and call `restart_ack`. Signal peer loss through `removed`. For
   out-of-band fault notifications configure an SMP2P rising-edge
   watch for `IrqHandle::mask`. Consume the IPCC route and call
   `take_irq` on a restricted input loan in deferred context.
   Obtain the handle from `Controller::irq_handle` after every reset
   and drain old input notifications before opening the new session.
   Serialize `on_irq` with the control owner. A fatal request is
   recorded for host action at service departure. Early crash marks
   the peer removed immediately, superseding in-flight QMI and
   retaining grants. Mask and synchronize data-plane IRQs, quiesce
   remote DMA and isolate the target before reclaiming buffers.
9. After isolation or reset, use `after_reset` to release every surviving
   resource. Failed releases remain tracked for retry. Use this path
   after interrupted startup or a partial file transfer. Start a new
   epoch with a fresh or drained socket. A retained peer with unknown
   dynamic grants is rejected.

## Verification

| Component | Tier | Coverage |
|---|---|---|
| Whole crate | T0 | no_std, forbidden unsafe code, clippy, bare metal, wasm32 and docs |
| Shared ranges, hang records, ADC and calibration copies | T3 / T1 | Seven Kani harnesses including regulator and crash pin invariants, five policy tests including four properties |
| Startup and power | T2 | Twelve tests covering resource order, partial commits, failed release, retained sessions, chain selection and late readiness |
| Power and cancellation | T2 | Seven tests cover all 224 interruption points across two topologies, persistent reactivation, wait timing, shared WLAN and Bluetooth LDO votes over RPM, rollback and retry. The three-rail test drives six client slots through GLINK and IPCC with both shutdown orders and audits all 1,017 and 881 accesses |
| SMP2P | T2 / T1 | Four tests including masked IPCC delivery during an interrupted command, queued captures across a restart and one property |
| Provisioning | T2 | Eight tests for DMS, segment continuity, maximum chunks, XO, calibration updates, queue limits and the narrow final BDF exception |
| Runtime | T2 | Eleven tests for cancellation, wake references, ADC, feature masks, backpressure, malformed replies, stale leases, doorbell failure after publication, transport loss and restart |
| SCM grants | T2 | Six tests for VM lists, rejected second assignment with rollback, full scratch overlap, idempotence across cancellation and mismatched grants |
| Firmware restart | T2 | Replace WLFW or its entire QRTR peer over live GLINK after mission mode, sleep and wake. Verify MSA retention until reset, stale registration rejection at a reused address, fresh chain capabilities and resumed operation. Fence and DMA audit plus 165 and 167 MMIO removal points. A second GLINK boot without a departure notification adds 160 removal points. |
| End to end | T2 | QRTR discovery and flow control, GLINK over SMEM and IPCC, fence and sync audits, removal at all 77 MMIO accesses and at every datagram operation |
| Future placement | T1 | One Send test |

`qcom_icnss_wasm_demo` runs synthetic boot, MAC provisioning, mode
selection and grant release in Wasmtime. Debug futures on x86-64 with
`NopHal` measured 1080 bytes for start, 416 for wait_ready, 768 for
provision, 848 for board, 856 for enable, 528 for suspend, 552 for stop
and 384 for after_reset. The criterion wire and range benchmark builds.
No timings recorded.

`qcom_icnss_model::Model::responder` forwards every WLFW reply and
indication for a connected QRTR fixture. The ath10k tests combine
this peer with real GLINK boot replacement during mapped traffic.

60 tests passed natively. Miri covered the original 53 tests with
four cases per property, then the three QRTR restart sweeps and the
two boot generation tests.

## Known gaps

QRTR name service authentication, subsystem boot and isolation, clocks,
regulator routing, battery measurement and board file selection
belong to the caller. The host handles protected diagnostic retrieval.
No remote diagnostic-memory commands, QDSS tracing, crash dump upload,
CPR controller programming, PCIe MHI memory negotiation or integrated
WCN6750 BAR control. The host data plane and CE interrupts are a
separate transport. The model checks protocol and resource ordering
with synthetic data. No execution against physical WLAN or secure
firmware has been performed.
