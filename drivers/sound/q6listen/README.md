# halos-q6listen

## Scope

Qualcomm Listen Stream Manager commands, keyword notifications and
look-ahead capture over the ADSP APR service. The request and callback
layouts come from [q6lsm.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/include/dsp/q6lsm.h),
[q6lsm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp/q6lsm.c) and
[msm-lsm-client.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-lsm-client.c).
The [wire codec](../../../spec/q6/src/lsm.rs) includes legacy wakeup,
single-topology and multi-stage sessions, three SET layouts, two GET
layouts and all four detection event formats.

## Integration

Supply one `ipc::Packet` endpoint for the LSM service. With the
[APR router](../../platform/qcom-apr) use
`Route::service(apr::service::LSM)`. Map and unmap replies use port zero,
regular session ports repeat the ID in both bytes, and custom topology
commands address the service itself. Use separate endpoints for
[q6audio](../q6audio) and [q6voice](../q6voice).

1. Discover the LSM API through AVCS and set `Config::api` and the AVS
   parameter layout. For API 3 or later, `Open::Stages` accepts one or
   two topology IDs with independent island selections. The original
   application uses `Open::Wakeup`. Supply capacities, deadlines and
   platform cache alignment in the configuration and controller storage.
2. Create one controller per LSM service and call `start`. Select session
   IDs from one through eight. For custom topologies, map a tables
   window, send `Command::Topologies` and release the window after the
   reply. Open a session and call `connect` with a configured AFE or ADM
   input. The caller supplies the microphone, routing, clocks and format.
3. Set wakeup thresholds through `wakeup` or individual module values
   through `Command::Set`. For calibration pass packed parameters in
   the selected layout through `Packed` or a mapped tables window through
   `External`. Reserve packed and custom data for module parameters
   without resource side effects. Use the typed commands for mapping,
   registration and LAB ownership. Copy query data from the
   `Event::Parameter` callback before it returns.
4. Use a dedicated sound window for each retained model. `load` checks
   the transport generation before staging caller-supplied bytes, mapping
   them and issuing the registration. A graph
   registration adds the correct parameter header. Supply registration
   and deregistration IDs for the actual graph. Model ID zero selects the
   ordinary model on a stage. Up to eight additional nonzero IDs are
   supported across the session. On explicit rejection inspect the
   remaining mappings and retry or release them.
5. Optionally configure `lookahead` and map a capture window. Start
   detection with `Command::Start`. Drive `Client::step` from a serialized
   receive worker. A detected event enables `try_read`. Queue disjoint
   `Block` ranges on the same or different windows and retain each
   returned `Ticket`. A basic success does not finish a transfer.
   `wait_read` handles other events while waiting for the selected ticket.
   After `Read::Data`, use `client.checked(h)?.copy(ticket, dst)`
   to verify the transport boot. Then call `client.release(ticket)`.
   Direct controller access requires the caller to supervise the
   service and exclude concurrent replacement. A short
   destination leaves the ticket available. A failed transfer remains
   isolated to its ticket. An acknowledged `EndBuffer` retires incomplete
   tickets and leaves detection running.
6. `shutdown` ends any capture, stops detection, discards unread tickets,
   disables LAB, deregisters models, unmaps storage and closes one session.
   Repeat per session, then call `Controller::stop`.

A control future can be dropped or time out after publication. Inspect
`pending` and call `finish` before starting another command. Explicit
rejections leave the acknowledged state available for retry. Keep every
assigned window pinned, including on link loss or malformed responses.
On out-of-band withdrawal call `lost` on the APR router and all clients.
A boot change also fails the client before it uses a new APR port, even
when the replacement DSP reuses addresses and session identifiers.
`read` still reports each loan's last status. Copy and release are
blocked even for earlier completions. Keep all mappings and slots pinned.
After remote reset, DMA quiescence and draining the old receive queue,
`after_reset` releases the controller resources. If the controller was
dropped, use `reset_storage` under the same conditions. Tickets belong
only to the controller that issued them.

## Verification

| Coverage | Tier | Evidence |
| --- | --- | --- |
| Parameters and capture blocks | T1 | Generated round trips and interval exclusions |
| Controller and DMA | T2 | 39 native tests including eight concurrent sessions, models larger than 64 KiB, out-of-order completions, abort, retry and explicit synchronization traces |
| System integration | T2 | AFE microphone and AVCS discovery with interleaved detection, 37 packet removal boundaries, 146 GLINK, SMEM and IPCC MMIO boundaries across a peer reset with completed and pending reads with DMA and fence audits |
| Translated DMA | T2 | A read-only sound model and a writable look-ahead ring cross v500 page boundaries using tagged DSP mappings. Cancelling the capture wait preserves its ticket through completion. A stale endpoint cannot overwrite staged data or discard a stopped session's capture tickets. |
| Invariants | T3 | Seven Kani harnesses for mapped ranges, stage ownership, parameter negotiation, look-ahead controls, token wrap, transfer retirement and map reply identity |

The x86-64 debug Send fixture measures 240 bytes for `finish`, 488 for
`execute`, 696 for `connect`, 592 for `load`, 1040 for `lookahead` and
600 for `shutdown`. The [WASI example](model/examples/q6listen_wasm_demo.rs)
runs a synthetic two-stage detection and copies buffered microphone
samples. Criterion covers parameter and event handling.

The model simulates firmware state, shared bytes and host notifications.
Acoustic recognition, keyword content, proprietary model scoring,
policy, firmware loading and physical timing are outside this driver.
Hardware validation remains outstanding.
