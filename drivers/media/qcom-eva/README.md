# halos-qcom-eva

Qualcomm EVA, the computer vision engine of canoe (`qcom,canoe-cvp`,
OnePlus 15). The engine computes motion, depth, features and warps for camera
clients. The crate is model-only: it never ran on silicon.

## Scope

- Power sequence of the controller and engine domains with clocks, quality of
  service, interconnect handshakes and resets in vendor order. Every grant is
  undone after a failure or a cancelled call.
- Firmware boot, command, message and log queues, system settings, cache
  slices, compressed picture layout, failure text and version.
- Clock and bandwidth votes, power collapse with open sessions, watchdog and
  bus errors.
- Several sessions, each with scratch memory for the firmware and one data
  area for the client.
- Configuration, frame and persistent-memory packets of all 22 functions in the
  vendor command table. The driver writes headers and buffer addresses, tracks
  which ranges the engine uses, and keeps the client out of them.
- Start, stop, flush, close and abort of a session.

What a function computes is between the client and the firmware. The driver
passes the payload on, as Linux does.

A crate of its own, not a mode of [`halos-qcom-iris`](../qcom-iris/). The two
cores share the shape of their register blocks and the message queues. They
differ in domains, clocks, power-off order, packets and session model. The
queues are one piece of code in [`vidc-hfi`](../../../spec/vidc-hfi/), address
ranges come from [`halos-video`](../../../subsys/video/).

## Linux files covered

| File | Used for |
| --- | --- |
| `msm/eva/target/cvp_kaanapali_hal.c`, `cvp_kaanapali_io.h` | Registers, power order, low-power handshakes, interrupts |
| `msm/eva/cvp_hfi.c` | Queues, boot, suspend, resume, session commands |
| `msm/eva/cvp_hfi_v2.h`, `hfi_packetization.c` | Packets and numbers |
| `msm/eva/hfi_response_handler.c` | Replies and events |
| `msm/eva/msm_cvp.c`, `msm_cvp_buf.c`, `msm_cvp_common.c` | Session order, buffers, scratch memory, abort |
| `msm/eva/msm_cvp_platform.c` | Quality of service, picture layout, allowed commands |

Repository `android_kernel_oneplus_sm8850-modules`, directory `eva-kernel`.

## Layout and ownership

`power` holds the resource steps and the registers around them, `boot` the core
lifecycle, `transport` the shared memory, `packet` the wire format, `session`
the requests and `reply` the messages. The caller provides clocks, domains,
cache slices and the authenticated firmware through `Resources`. The controller
owns the registers and queue memory, an `Instance` owns its two mappings.

A range belongs to the engine from `submit` until its reply. Engine and client
may read the same range at the same time. A range the engine writes is closed to
everyone else. Persistent memory stays with the engine until the session closes.
After a timeout nothing returns until `stop` succeeds.

## Verification

| Part | Tier | Evidence |
| --- | --- | --- |
| Packet bounds, header, parser, scratch size, command numbers | T3 | Five Kani harnesses |
| Queues | T3 | In `vidc-hfi`: one Kani harness, seven tests |
| Core | T2 | Nine scenarios: exact vendor order and packets, failure of every step, cancellation, boot faults, dead interconnect, power collapse, votes, refusals |
| Sessions | T2 | Ten scenarios: literal packets, all functions, shared and exclusive ranges, persistent memory, flush, stop, abort, wrong requests |
| Faults | T2 | Twelve scenarios: malformed, late and unexpected messages, lost replies and interrupts, full queues, watchdog, bus errors |
| Client behaviour | T2 | One property: random actions against an independent ledger of ranges and data |
| Audit | T2 | Three tests: fences and cache maintenance, removal at each of 248 register accesses, 280 with driver-controlled engine power, `Send` futures |

In total 35 tests and 5 Kani harnesses. On x86-64 in debug builds the futures of
`start`, `scale`, `execute`, `wait_next`, `suspend`, `resume` and `stop` take
696, 248, 312, 240, 664, 384 and 648 bytes. Two benchmarks compile. The WASI
demo is `qcom_eva_wasm_demo` in the model.

The model reads packets with code of its own. It cannot confirm payload layouts
or the numbers of configuration replies, since both belong to the firmware.

## Integrating

Map register offset zero of the device tree node, 0x100000 bytes. Route both its
interrupts to `IrqHandle::take_irq`. All memory goes through the non-secure
context bank and needs addresses below 4 GiB. `Config::canoe_v2` takes the peak
bandwidth and the chip identity word from the caller. Map the inter-processor
fence registers and set `Config::fences` to their device address if clients use
them. The steps are in the crate documentation.

`Processor(Shutdown)` must return success only after all DMA has stopped. This
is the condition for reuse of every buffer.

## Known gaps

- Hardware and software fences (`SYNX`). Fence fields are sent as zero, so
  frames that depend on another device wait in the caller.
- The path through the signal processor: its queues, FastRPC sessions and
  `mem_cdsp` region. The engine is told that none exists.
- Protected sessions and the secure and camera context banks.
- Client flags, debug flags and checksums in buffer descriptions, and packet
  checksums. They are sent as zero.
- Snapshots, trace output, coverage and crash-test commands are debug features.
- Release of persistent memory before the close. The vendor driver refuses it
  too.
- The driver does not estimate clocks or bandwidth from the frame rate, and has
  no idle timer. The caller decides when to suspend.
- A bus error stops the core. Linux logs it and goes on.
- The hardware mutex, always-on timer and `ipclite` mappings belong to the
  caller, as does the address space they live in.
- Interrupt timing and handshake durations need hardware.
