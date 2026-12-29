# halos-qcom-loc

Qualcomm location service v2 on a connected QMI packet port. The client
supports 60 methods. It handles positioning, NMEA output, GNSS visibility
and raw observables, assistance and network requests, sensor data, batch
storage, movement-triggered fixes and circular regions.

The public [QMI v02 interface](https://android.googlesource.com/device/google/marlin/+/2c6bcddf4e837b61a0111b5aaf175787c90fec16/location/loc_api/loc_api_v02/location_service_v02.h)
and [wire tables](https://android.googlesource.com/device/google/marlin/+/2c6bcddf4e837b61a0111b5aaf175787c90fec16/location/loc_api/loc_api_v02/location_service_v02.c)
define the message formats. [LocApiV02.cpp](https://android.googlesource.com/device/google/marlin/+/2c6bcddf4e837b61a0111b5aaf175787c90fec16/location/loc_api/loc_api_v02/LocApiV02.cpp)
covers engine control, orbit sequencing and event handling.
[loc_api_sync_req.h](https://android.googlesource.com/device/google/marlin/+/2c6bcddf4e837b61a0111b5aaf175787c90fec16/location/loc_api/loc_api_v02/loc_api_sync_req.h)
supplies the one-second command timeout. The
[libqmi service schema](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-loc.json)
adds newer position and registration fields. The host selects settings
supported by its firmware.

## Integration

1. Resolve `qcom_loc::address(instance)` over QRTR. Bind a connected
   `ipc::Packet` and provide transmit, receive and completion buffers.
   A full v02 sensor upload needs 2,786 bytes. A full visible satellite
   report needs 2,255 bytes. Size the transport and local receive buffer
   for enabled events, including extensions. The completion buffer holds
   at least the receive capacity minus the seven-byte QMI header.
2. Use `Controller::execute` with `loc::Register`, `loc::SetMode` and
   `loc::Start`. Supply a fresh session number. Set `share` explicitly.
   The original v02 interface allows sharing fixes by default. Choose
   the subset of events permitted for this endpoint. Only matching
   session positions are dispatched. A final report ends a single
   acquisition. A periodic session needs a stop or end indication.
3. Drain `step` or `wait` between commands. The callback borrows each
   event for one invocation. Copy needed data into authorized host
   storage during that invocation. For network verification, save the
   request with `loc::Verification.write` and later decode it to create
   a response with `Verify::answer`. The host chooses the response and
   owns any network, assistance or sensor actions.
4. Stop outstanding sessions, remove any regions the host created,
   stop and release batch storage, detach with `stop` and close the
   QRTR port. `clear` erases idle packet buffers and `into_buffers`
   returns cleared storage. Copies made by the embedding remain its
   responsibility.

## Ordering and recovery

The client serializes commands because some firmware completions carry
only an opcode. It accepts service completions before or after the
ordinary QMI acknowledgement. Completion tokens and part numbers are
checked where provided by the protocol. Explicit rejections preserve
the previously confirmed service state. Malformed matched replies can
leave command effects uncertain.

`begin` prepares a request. `step` publishes or receives and can also
dispatch indications under transmit backpressure. `complete` consumes a
terminal reply. A timeout or dropped future retains publication and any
early completion. Use `finish` on the same endpoint. `cancel_unsent` can
only revoke an unpublished request. The embedding must quiesce the old
peer before `rebind`, including after `lost` or an uncertain command.
Use a fresh port when duplicate untokened completions can survive a
command boundary.

On a new port lease, use `checked` for current session and power state,
and `complete_checked` to take a saved result. The plain `device` accessor
is a snapshot and `complete` assumes the lease that produced `Step::Reply`.
`step`, `finish`, `execute` and `upload` verify the transport before using
saved results. A change of boot or generation support clears the session,
engine status, registration, progress and packet storage. Call `lost` on
a service withdrawal without a boot change.

Inspect `interruption()` before `rebind`. It distinguishes queued, uncertain
publication, waiting and replied operations, including a command awaiting
its deferred completion. After service or processor loss, rediscover the
endpoint and explicitly register for events again. Old sessions, batch
capacity, assistance progress and outstanding fix requests are invalid.
Reconcile any persistent firmware effects before authorizing new work.

`Upload` borrows an entire file, limits fragments to 1,024 bytes and
verifies the total fits the reported capacity and part number width.
Resume with the identical file, format and limits. The client retains
progress and verifies sizes. The owner maintains byte identity.

## Results and limits

`Coordinates` checks binary64 values before rounding to nanodegrees.
`Fix` converts common quantities to integers through the IEEE 754 wire
codecs. Raw fields and validity masks are also available. Check each
measurement's masks, including `excluded()`, before processing it.
`Sentence` checks ordinary individual NMEA sentences. The event also
provides unmodified bytes for extensions.

One client tracks one ordinary session, one distance request and one
batch collection concurrently. The host records independent region
handles and assembles multi-message measurement epochs. Radio policy,
map data, assistance downloads, premium positioning, secure provisioning,
vehicle sensor streams and Wi-Fi location databases are outside the
driver. No board setup, location recording or personal data is included.

## Verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Coordinate and orbit data conversion | Location service lifecycle and restart | Command completion and sentence boundaries |

All 44 native tests passed. Miri covered the prior 40 tests with four
property cases and four additional lease changes in focused runs. Tests
cover command and event paths, cancellation, ordering, time limits,
recovery and data conversion. Packet removal spans all
12 accesses in the direct scenario. The integrated QRTR, GLINK, SMEM
and IPCC fixture audits DMA synchronization and barriers, then removes
the device at all 76 MMIO boundaries and all 91 boundaries of a node
restart during a deferred command. Rebooting GLINK during the command
sweeps 109 boundaries while awaiting a completion and 110 with an
unconsumed completion. The old session detects a boot identity change
before consuming fresh traffic even when QRTR reuses both addresses.
Six Kani harnesses check coordinates, sentence framing, part progress,
batch tokens and two-phase completion.

Debug x86-64 Send futures occupy 288 bytes for `wait`, 416 for a start,
256 for `finish` and 592 for `upload`. The `qcom_loc_wasm_demo`
example uses synthetic positions. The model accepts test data and
simulates protocol state, with independent reply and indication
scheduling. No satellite receiver or modem hardware was exercised.
