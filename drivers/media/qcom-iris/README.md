# halos-qcom-iris

Qualcomm Iris video codec of the fourth VPU generation, for canoe v2
(`qcom,canoe-vidc-v2`, OnePlus 15). It decodes H.264, HEVC, VP9 and AV1 and
encodes H.264 and HEVC. The crate is model-only: it never ran on silicon.

## Scope

- Power sequence of the controller, codec, two pixel pipes and the
  professional video engine, with the interconnect handshakes, resets and
  clock branches in vendor order. Every grant is undone after a failure or a
  cancelled call.
- Firmware boot, command, message and log queues, system settings, register
  windows, cache slices, compressed picture layout, failure text and version.
- Clock and bandwidth votes, power collapse with open sessions, watchdog.
- Several sessions, each with its own work memory, input and output queue.
- Decode with settings changes, drains, seeks, linear or compressed output,
  8 and 10 bits, references kept past delivery, corrupt pictures.
- Encode with profile, level, rate control, quantizer limits, group
  structure, layers, intra refresh, colour description, key picture requests
  and bitrate changes while streaming.

A crate of its own, not a mode of [`halos-qcom-vidc`](../qcom-vidc/). That
driver covers AR50 Lite with the first HFI generation. Iris differs in the
packet form, register map, power sequence, session model and in who computes
the buffer sizes. Common parts live below the drivers: message layouts of both
generations in [`vidc-hfi`](../../../spec/vidc-hfi/), frame ownership in
[`halos-video`](../../../subsys/video/).

## Linux files covered

| File | Used for |
| --- | --- |
| `vidc/variant/iris4/src/msm_vidc_iris4.c` | Power, boot, interrupts, power collapse |
| `vidc/variant/iris4/inc/msm_vidc_buffer_iris4.h`, `hfi_buffer_iris4.h` | Work memory sizes |
| `vidc/platform/canoe/src/msm_vidc_canoe.c` | Levels, presets, limits, subscribed properties |
| `vidc/src/venus_hfi.c`, `venus_hfi_queue.c` | Queues, system commands, suspend |
| `vidc/src/venus_hfi_response.c` | Replies, events, buffer returns |
| `vidc/src/msm_vdec.c`, `msm_venc.c`, `msm_vidc_state.c`, `msm_vidc_driver.c` | Session order and settings |
| Mainline `drivers/media/platform/qcom/iris` | Cross-check of the packets, queues and states |

Repository `android_kernel_oneplus_sm8850-modules`, directory `video-driver`.

## Layout and ownership

`power` holds the resource steps, `boot` the core lifecycle, `transport` the
queues, `session` and `stream` the requests, `reply` the messages, `params` the
settings and `sizes` the memory arithmetic. The caller provides clocks, resets,
domains, cache slices and the authenticated firmware through `Resources`. The
controller owns the registers and queue memory, an `Instance` owns its three
mappings. After a timeout the buffers belong to the firmware until `stop`
succeeds.

## Verification

| Part | Tier | Evidence |
| --- | --- | --- |
| Work memory sizes | T3 | Six Kani harnesses: no overflow within the vendor limits, alignment. 157 rows computed by the compiled vendor macros, one growth property |
| Memory plan, packed fields, reply matching | T3 | Four Kani harnesses. The queues are proved in `vidc-hfi` |
| Core | T2 | 11 scenarios: vendor order, failure and cancellation at every step, boot faults, power collapse, votes, refusals |
| Decode | T2 | Nine scenarios over all codecs, settings changes, drain, seek, references, linear output |
| Encode | T2 | Four scenarios: both codecs, settings, damage, contradictions |
| Faults | T2 | Ten scenarios with malformed messages, lost interrupts and replies, full and wrapping queues |
| Client behaviour | T2 | One property: random actions against an independent ledger of buffer ownership and picture order |
| Audit | T2 | Three tests: fences and cache maintenance, removal at each of 277 register accesses, `Send` futures |

In total 42 tests and 10 Kani harnesses. On x86-64 in debug builds the futures
of `start`, `scale`, `execute`, `wait_next`, `suspend`, `resume` and `stop` take
784, 288, 312, 240, 744, 400 and 736 bytes. Three benchmarks compile. The WASI
demo is `qcom_iris_wasm_demo` in the model.

## Integrating

Map register offset zero of the device tree node, up to 0xf0000 bytes. Route
its interrupt to `IrqHandle::take_irq`. Work memory, streams and queues go
through the non-secure context bank, pictures through the pixel bank. All
addresses must fit 32 bits. `Config::canoe_v2` takes the peak bandwidth from the
caller, because the source table counts bus units. Slices of the system cache and
register windows are optional. The steps are in the crate documentation.

`Processor(Shutdown)` must return success only after all DMA has stopped. This
is the condition for reuse of every buffer.

## Known gaps

- APV, HEIC and other still pictures, MPEG-2 and multiview HEVC return
  `Unsupported` or have no API.
- Protected sessions, metadata buffers, hardware fences, slice delivery,
  Dolby metadata, session priority, lookahead, scaling, blur and rotation.
- Encoder settings that are not sent and keep the firmware default: bitrate
  boost, content-adaptive coding, buffer model size, peak bitrate, deblocking,
  access unit delimiters, slices, long-term reference marks.
- The driver does not estimate clocks or bandwidth. It reports compression
  ratio and complexity, and the caller selects the level.
- The firmware picks reference buffers only from the output queue. A client
  that never recycles or retires pictures can starve the decoder.
- The notice of a dropped reference names a buffer like a completion does. If
  it crosses a recycle and carries the same index, it looks like an empty
  picture. The vendor driver has the same limit.
- The vendor releases the system cache before it unloads the firmware. Here
  the firmware halts first.
- Single-pipe parts are covered by sizes and tests only. The decoder needs the
  first stream header before the output starts.
- Interrupt timing, handshake durations and picture quality need hardware.
