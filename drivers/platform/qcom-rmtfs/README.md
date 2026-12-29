# halos-qcom-rmtfs

Qualcomm guarded shared memory and the QMI RMTFS v01 sector service.
The implementation follows
[msm_sharedmem.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/uio/msm_sharedmem/msm_sharedmem.c),
[rmtfs_mem.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/rmtfs_mem.c),
[the RMTFS schema](https://github.com/linux-msm/rmtfs/blob/b30a3eb38f9af283f18dbd3c7755653efc52c094/qmi_rmtfs.qmi),
[shared memory translation](https://github.com/linux-msm/rmtfs/blob/b30a3eb38f9af283f18dbd3c7755653efc52c094/sharedmem.c) and
[the QRTR service](https://github.com/linux-msm/rmtfs/blob/b30a3eb38f9af283f18dbd3c7755653efc52c094/rmtfs.c).
Names are opaque byte identifiers for fixed, authorized volumes.
The caller supplies all permissions, storage operations and content.
The driver has no filesystem, UIO or raw block-device interface.

## Host contract

Supply one controller per authorized QRTR endpoint. Authenticate the
peer, protect the router against source spoofing and drain stale messages
before rebinding. Register `SERVICE` on a socket implementing
`ipc::Datagram<Address = qrtr::Address>`. A full request needs 3,086
payload bytes in addition to transport overhead. Supply independent
`qmi::rmtfs::MAX_REQUEST` buffers for receive and replay. The caller owns
one 512-byte sector buffer outside the remote window.

The allocation must be exclusive, physically contiguous, page aligned
and visible at its physical bus address. A guarded allocation reserves
4 KiB on each side. Only the payload is cleared and shared. It must fit
in the 32-bit physical addresses used in I/O vectors. The profile chooses
HLOS and modem RW or HLOS, modem and navigation RW. Provide a disjoint
64-byte-aligned SCM descriptor area of at least 192 or 256 bytes,
respectively. Use a QTEE bridge view if required by firmware. Keep both
allocations pinned through confirmed handback.

`Controller::start` clears the window and submits its VM assignment.
A monitor error or cancellation during either ownership transition
retains the unconfirmed state. Call `resolve` only after independent
confirmation of the whole assignment. Keep partially assigned or
unresolved regions quarantined. Quiesce remote use before `disconnect`
or `stop`. A disconnect clears caller IDs, transactions and payload
while retaining the grant for restart. After the volumes close, `stop`
restores exclusive HLOS access and clears the payload. `into_buffer`
returns the buffers only under confirmed host ownership.

The OnePlus 15 (SM8850) has the same grant. Its `msm_sharedmem.c` assigns
the window to HLOS and the modem as SM4350 does and adds only a restore from
hibernation. The device tree node `qcom,rmtfs_sharedmem@0` has 4 MiB, client
ID 1, no guard memory and no navigation VM, so use the unguarded modem
profile. Its userspace server was not available to compare.

## Serving storage

Construct `Slot`s in the order the backing `Storage` adapter expects.
Each has a unique exact name, a sector count and read-only or read/write
permission. Restrict the backing adapter to those same logical regions.
Open returns the matching slot index. Allocation reports the common
physical window for all approved volumes of this peer. Set
`Config::require_allocation` to require a successful allocation for each
caller and additionally restrict I/O to the last requested byte count.
That restriction operates on sector jobs. All authorized VMs can still
see the whole grant. Use different allocations and service instances
for different trust domains.

`service` accepts a request or resumes the active one, executes at most
one backing job, then publishes the reply when ready. Follow
`Progress::More` with another service step. An event-driven host can
instead call `accept` or `wait_request`, followed by `begin`, `complete`
and `flush`. Serialize requests. The peer must keep each extent stable
until the response. The driver validates the complete vector of up to
255 extents before issuing any job. It checks both sector and physical
bounds, snapshots each remote write sector, and publishes only completed
reads. The backing adapter must fill a full sector on success, including
any permitted zero padding.

A failed operation ends the vector. Prior writes remain effective.
A sync follows every write vector, including partial failures, and
forced read vectors. The first failure status is available through
GET_DEV_ERROR. A host can request synchronization of up to ten open
callers using `force_sync`. That indication asks the peer to submit its
work. It does not acknowledge completion.

Keep the backend's own completion records. If a storage future is
cancelled, `pending` identifies the outstanding job. Deliver the
confirmed result and original sector through `complete`. Never resubmit
an uncertain write. Transport backpressure and cancellation during reply
publication preserve the pending reply. A byte-exact repeat of the last
accepted request receives its cached reply. This cache covers one
ordered transaction per active session. Avoid duplicate requests
spanning intervening transactions or restarts.

## Remote restart

Call `lost` on withdrawal. A changed socket generation or transport
removal also retires the old connection. Retire it explicitly for a
legacy endpoint or a service replacement in the same boot. `retired()`
blocks requests, reply replay and remote sector access. Keep a pending
backing job until its outcome is confirmed. Supply the original result
to `complete`. Any unissued sectors are discarded. If `state()` still
reports `Work` with no pending job, use `begin` for the required
`Operation::Sync`, perform it on the same backend and call `complete`.
A late read cannot publish its bytes to a new boot. Once the remote is
quiescent use `disconnect` to clear caller IDs and payloads before
rebinding or resuming with a new socket. This also applies when the
peer disappears before opening the first volume, since the grant is
already active.

## Verification

| [T1 properties](tests/controller.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Translated sector extents | Storage grants and link loss | Window bounds and write permissions |

26 tests exercise VM ownership, both guarding modes, exact identifiers,
permissions, all v01 operations, the largest vector, error injection,
cancellation, duplicate delivery and shutdown. Removal sweeps cover
eight socket accesses, 12 monitor accesses with a real QTEE bridge and
78 register accesses through QRTR, GLINK, SMEM and IPCC. Reboot during
a pending write exercises another 89 boundaries with the same addresses
and transaction IDs. Both production
adapter stacks audit DMA synchronization and fences. Sector traces check
both directions at the grant edges, reply retries without repeat DMA
and ordered scrubbing before reuse. Five Kani harnesses
check layout, translation, sector bounds, read-only jobs and VM grants.

Debug x86-64 Send futures with host DMA, simulated disk and scripted
transports occupy 368 bytes for start and stop, 304 for wait_request,
456 for service, 368 for force_sync and 360 for flush. The
[WASI example](model/examples/qcom_rmtfs_wasm_demo.rs) grants a guarded
window, transfers a synthetic read-only sector and releases it.
The Criterion target is compile-checked. Physical protection, storage
durability and remote firmware interoperability need hardware checks.
