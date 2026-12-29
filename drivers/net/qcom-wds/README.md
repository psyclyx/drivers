# halos-qcom-wds

Packet data control for Qualcomm modems. One controller owns a WDS, QoS or DSD service client. Use a separate connected QRTR port and packet storage for each client. The same WDS client owns its packet handle for the life of the call.

## References and scope

The service contracts follow the public [WDS](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-wds.json), [QoS](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-qos.json) and [DSD](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-dsd.json) message definitions. [qmicli-wds.c](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/src/qmicli/qmicli-wds.c) supplies the ordinary, start and stop deadlines. The one-millisecond polling interval is a caller-adjustable host choice. See [qmi_interface.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/qmi_interface.c) for the Linux transaction lifetime and [qmi_rmnet.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/datarmnet/core/qmi_rmnet.c) for the associated virtual data path.

The driver handles service binding, activation, deactivation, abort, IP settings, profiles, LTE attach lists, packet statistics, bearer transitions, dormancy and event reporting. QoS monitors network support and caller-selected flows. DSD tracks available systems and access point type assignments. The driver excludes proprietary USB modem management commands.

## Integration

1. Discover services with `Controller::address` and supply the advertised version and instance. Bring up the physical queues and negotiate WDA framing separately.
2. Construct `Data` with a `Config` describing the port, optional subscription and one IP family. Use separate controllers for dual stack. `configure` selects the subscription, binds the MAP endpoint or legacy port, and sets the family.
3. Use `execute` for typed methods such as `wds::Register`, `wds::Configure` and `wds::GetProfile`. Replies borrow packet storage. `Reply::Rejected` retains service-specific error fields. Clear private replies with `clear`. The embedding owns credentials and all copies outside these packet buffers.
4. Call `activate`, then `refresh`. The active `Network` carries an optional MTU and the address, gateway, prefix and resolvers supplied by the modem. IPv4 addresses are numeric. IPv6 retains network byte order. Full `wds::GetSettings` replies also expose the APN, search list, P-CSCF and operator options. The host applies network configuration, runs DHCP or router discovery as needed and controls routing, policy and retries.
5. Bind the matching RMNET mux and drain `step` even while idle. Reconfiguration gates the network until the next refresh. Suspension hides the cached lease until the call resumes. A disconnect discards the handle. An indication received during a query takes precedence over an older snapshot.
6. Quiesce the packet path, `deactivate` and then `stop`. A lost endpoint clears the session. A changed transport boot also revokes the session before the next packet. Use `lost` on remote restart and `rebind` only with a fresh peer. A malformed success for a mutating session operation can leave ownership uncertain. Reconcile with the modem or quiesce the old peer before reconnecting.

On a new lease, use `Controller::checked` before reading a cached network,
calling `begin` or consuming a response with `complete`. The `step` and
`finish` paths verify saved replies. The `configure` helper checks even
when every setup stage has already completed. The check uses
`Packet::generation` and consumes no packets. Call `lost` explicitly on
service withdrawal within a boot or when replacing a transport that
does not report boot changes.

On QRTR withdrawal or node departure, inspect `interruption()` before
`rebind` to distinguish a command never published from a failed send,
an accepted request or an unconsumed reply. A failed publication may
have reached the service. The original subscription, port mapping and
family remain available in `config()`. A fresh service needs `configure`
and a separately authorized activation, even if its port or handle
matches the old one. An uncertain mutation blocks further service
traffic until disconnect and rebind.

A timed-out or dropped operation remains pending. Resume `finish` with the original method, or cancel an unpublished operation using `cancel_unsent`. A side abort has its own response. Drain both responses even when the abort was acknowledged. The driver does not replay activation or profile changes.

The `Quality` table borrows caller-selected flow IDs. Events for untracked flows still reach the callback. `Availability` keeps the highest priority systems that fit and exposes the full count, truncation and original event.

## Verification

| [T1 properties](tests/network.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| IPv4 and IPv6 prefix lengths | Data call setup and service withdrawal | MTU bounds and port bindings |

`scripts/check.sh -p qcom-wds` passes 39 tests and seven Kani harnesses. Kani covers address and MTU constraints, binding checks, handle ownership, activation family and authentication selection, command deadlines and flow ID uniqueness.

Miri covered the original 35 tests with four property cases and four
additional lease changes in a focused run.
The tests include property checks on subnet masks and address prefixes, command vectors, negative replies, profile updates, side abort ordering, cancellation, reconfiguration races and an actual RMNET uplink using the returned IP lease. The model emulates deferred starts, packet handles, patchable profiles, query results and status indications.

Direct packet removal covers all 14 service accesses. WDS, QoS and DSD run through the production QRTR, GLINK, SMEM and IPCC paths with full removal sweeps at 83, 66 and 62 accesses respectively. A second WDS sweep withdraws the service with a pending stop and reuses the same handle after rediscovery at all 109 MMIO boundaries. A GLINK reboot with reused QRTR addresses exercises 129 boundaries. The adapter fixture audits DMA synchronization and fences. These are simulated transports. Live radio firmware and carrier operation have not been tested.

The Send futures measure 424 bytes for configure, 672 for activate, 352 for refresh, 344 for deactivate and 256 for finish in a native debug build. The `qcom_wds_wasm_demo` example activates IPv6, reads the MTU and releases the handle. The Criterion target covers request encoding and runtime settings decoding.
