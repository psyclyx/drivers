# halos-uvc

A pure, verified, `no_std` reimplementation of the Linux USB Video Class
driver (`drivers/media/usb/uvc`) for UVC 1.0, 1.1 and 1.5 cameras, over
[`halos-usb`](../../../subsys/usb)'s `HostController`. No allocation, no
`unsafe`, no locks, no atomics; dependencies are `halos-hw` and `halos-usb`
only.

It parses a video function's VideoControl topology and finds the chain
from the camera to the streaming terminal, parses every format, frame
size and interval of each streaming interface with Linux's fix-ups,
negotiates a stream with the device the way Linux does (probe/commit in
the 26/34/48-byte form of the device's release, with the workarounds for
broken devices), picks the isochronous altsetting that carries the
bandwidth or sizes the bulk transfers, and reassembles payloads into the
caller's frame buffers. Camera-terminal, processing-unit and extension-unit
controls are a data table queried with the class requests; the status
endpoint reports control changes and the camera button.

## Scope

| Area | Implemented |
|------|-------------|
| Wire (`wire/`) | VC header, input (camera, media transport) and output terminals, selector/processing/extension units and Logitech's vendor extension unit, with `uvc_parse_standard_control`'s length and type rules (`vc`); VS input/output header, uncompressed/MJPEG/frame-based/DV format and frame descriptors with `uvc_parse_streaming`/`_format`/`_frame`'s span-based length rules, still image frame, color matching (`vs`); `SET_CUR`/`GET_CUR/MIN/MAX/RES/LEN/INFO/DEF` setups, every VC/SU/CT/PU/VS control selector, `GET_INFO` capabilities, the request error codes and a class-request decoder (`request`); the probe/commit block at 26/34/48 bytes (`probe`); the payload header with Linux's sanity check and PTS/SCR extraction (`payload`); status packets (`status`); `uvc_fmts[]` GUID → V4L2 fourcc (all 41 rows), the entity and extension GUIDs. |
| Function (`function.rs`) | `uvc_parse_control` (entities with `uvc_alloc_new_entity`'s zero/duplicate id rules and the streaming-output-terminal id namespace), the status endpoint (`int_ep` rules, `BUILTIN_ISIGHT`, `STATUS_INTERVAL`'s interval), `uvc_scan_device` with `uvc_scan_chain`'s entity checks and forward/backward walks (multi-input selectors, extension units fed by an output terminal re-linked) and `uvc_scan_fallback`. |
| Streaming (`streaming.rs`) | `uvc_parse_streaming` (the Pico iMage's descriptors after the endpoints, the format count pass, unknown GUIDs skipped, MPEG-2 TS and stream-based formats refused), `uvc_parse_format` (`FORCE_Y8`, frame-based `bVariableSize`, DV's dummy frame), `uvc_parse_frame` (zero intervals → 1, uncompressed buffer size from bpp, the default interval clamped, `RESTRICT_FRAME_RATE`), per-altsetting `usb_endpoint_max_periodic_payload` and `maxpsize`; the interface's `ctrl`, current format/frame and lifecycle (`hw::staged!`). |
| Negotiation (`negotiate.rs`) | `uvc_try_frame_interval` (Linux's wrapping arithmetic), `uvc_v4l2_try_format`'s nearest size and probe, `uvc_ioctl_s_parm`'s interval search, `uvc_fixup_video_ctrl` (Elgato `bmHint`, frame size from descriptors, sign-extended bandwidth, `FIX_BANDWIDTH` estimate, `maxpsize` cap), the altsetting choice of `uvc_video_start_transfer`, `uvc_alloc_urb_buffers`' packet count, `uvc_v4l2_get_bytesperline`. |
| Control path (`ctrl.rs`) | `Config::for_function` (the `uvc_ids[]` match), `Controller::attach`; `uvc_query_ctrl` (short replies zero-filled except `GET_INFO`, a stall followed by `GET_CUR(VC_REQUEST_ERROR_CODE)` and the error code reported), the probe-time `GET_INFO` round with `uvc_ctrl_fixup_flags` (`init_controls`), `get`/`set`/`range` (`uvc_ctrl_populate_cache`, XU `GET_RES` failure → 0), extension unit controls (`uvc_ctrl_fill_xu_info` on first use); `uvc_video_init` (SET_INTERFACE 0, GET_DEF + SET, GET_CUR, default format/frame, the Elgato crash detection), `uvc_get_video_ctrl` (the Bison GET_MIN/MAX two-byte answer, GET_DEF unsupported, `PROBE_DEF`), `uvc_set_video_ctrl`, `uvc_probe_video` (GET_MIN/MAX, two rounds lowering compression, `PROBE_MINMAX` → bandwidth error), `try_format`/`set_format` (`PROBE_EXTRAFIELDS`), `set_frame_interval`, `start` (commit, altsetting with `WAKE_AUTOSUSPEND`'s toggle or the bulk endpoint check, error path back to altsetting 0), `stop` (cancel, then altsetting 0 or CLEAR_FEATURE(HALT) on a bulk endpoint). |
| Data path (`video.rs`) | `Reassembler`: `uvc_video_decode_start/data/end`, `uvc_video_next_buffers`/`uvc_video_validate_buffer`, `uvc_queue_next_buffer` (nodrop or requeue), FID synchronisation from `last_fid = -1`, sequence numbers, PTS, `STREAM_NO_FID`, `MJPEG_NO_EOF` (SOI at a payload start), isochronous packets (`uvc_video_decode_isoc`) and bulk payloads spanning transfers (`uvc_video_decode_bulk`, ZLPs); `Capture`: slots in a transfer buffer, `submit_isoch`/`submit`, per-completion sync + fence + header read, `uvc_video_complete`'s cancel on removal or a bulk error, held slots until the copies ran. |
| Status (`status.rs`) | `uvc_status_start`/`_complete`/`_stop`: one 16-byte interrupt transfer, decode, resubmit, stop on error; `Controller::control_event` (`uvc_event_find_ctrl`). |
| Quirks (`quirks.rs`) | All 18 `UVC_QUIRK_*` bits with Linux's numbers; `uvc_ids[]` — all 86 rows in Linux order (84 device rows with `bcdDevice_hi`, quirks, the D4XX metadata flag and forced versions, then the two generic rows), generated from `uvc_driver.c`; `uvc_ctrl_fixup_flags`' 9 rows; `uvc_ctrl_prune_entity`'s 4 blacklist rows; the Elgato id. |
| Controls (`controls.rs`) | `uvc_ctrls[]` — all 43 rows (processing unit, camera terminal, GPIO privacy, ROI, ChromeOS and Logitech XUs) with `UVC_CTRL_FLAG_*`; `uvc_ctrl_get_flags`' merge; the chain's control set (`uvc_ctrl_init_chain` with pruning). |

## Linux files covered

`drivers/media/usb/uvc/uvc_driver.c` (descriptor parsing, entity
allocation, chain scanning, `uvc_probe` up to registration, `uvc_ids[]`),
`uvc_video.c` (`uvc_query_ctrl`, probe/commit, fix-ups, payload decoding,
isochronous and bulk transfer set-up, start/stop; not the clock recovery,
stats, metadata or output encoding), `uvc_v4l2.c` (`uvc_v4l2_try_format`,
`uvc_try_frame_interval`, `uvc_v4l2_get_bytesperline`, `s_fmt`, `s_parm`),
`uvc_ctrl.c` (`uvc_ctrls[]`, `uvc_ctrl_get_flags`, `uvc_ctrl_fixup_flags`,
`uvc_ctrl_prune_entity`, `uvc_ctrl_init_chain`, `uvc_ctrl_populate_cache`,
`uvc_ctrl_fill_xu_info`; not the V4L2 mappings), `uvc_status.c`,
`uvc_queue.c` (the buffer list), `uvcvideo.h`,
`include/uapi/linux/usb/video.h`, `include/linux/usb/uvc.h`,
`include/uapi/linux/uvcvideo.h` (control flags),
`drivers/media/common/uvc.c` (`uvc_fmts[]`).

## Layout and ownership

```
src/
  wire/{mod,vc,vs,request,probe,payload,status}.rs   pure codecs
  function.rs   VideoFunction: VC entities, chains, status endpoint
  streaming.rs  Streaming<F>: one VS interface's formats/frames/alts + negotiation state
  negotiate.rs  pure negotiation and sizing decisions
  controls.rs   uvc_ctrls[], ControlFlags, Controls, ControlValue
  quirks.rs     UvcQuirks, uvc_ids[], control fix-ups and blacklist
  ctrl.rs       Config, Timeouts, Params, Detected, Bus, Controller (async control path)
  video.rs      Reassembler (pure), Capture<D, Q> (transfers)
  status.rs     StatusPipe<D>
  error.rs      hw::errors! vocabulary: Wait, Invalid, Unsupported, Fault
  proofs.rs     Kani harnesses
tests/{attach,stream,controls,properties,audit,gone,send}.rs,
  tests/common/mod.rs (world / world_with / camera_world / bring_up / fast / App),
  tests/common/null_host.rs (a do-nothing host, shared with the bench)
benches/datapath.rs
model/          halos-uvc-model: the camera, examples/uvc_wasm_demo.rs
```

The caller owns everything. The `Controller` (VideoControl side,
controls, configuration; `Copy`, 1808 bytes) and one `Streaming<F>` per
streaming interface (`F` frames, default 32: 3576 bytes) are plain data.
Each control-path call borrows a `Bus` (host, HAL, the core's `Config`,
the `Device`, its `Configuration` with raw bytes, the device's current
altsettings `[u8; 32]`, a ≥ 64-byte scratch DMA buffer). A running stream
is a `Capture<D, Q>` owning its transfer buffer `D` (Linux's URB buffers;
`into_buffer` gives it back) with `Q` frame buffers queued by id; the
frame memory is the caller's, filled by the `Copy` events. The status
endpoint is a `StatusPipe<D>` owning its 16-byte buffer.

Lifecycle: attach `Config::for_function` + `Controller::attach` +
`Controller::streaming` → configure `init_controls`, `video_init`
(`State::Configured`), `set_format`, `set_frame_interval` → start
`start` (`State::Streaming`) + `Capture::fill` + `StatusPipe::submit` →
stop `stop` (`State::Stopped`), `StatusPipe::stop` → recover: lost packets
and error bits damage frames and streaming goes on; removal or a bulk
error stops the `Capture` (`Completed::stopped`, `take_queued`); `start`
again from `Stopped`.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::vc`, `wire::vs` | T0 T1 T3 | 5 unit tests (Linux's length/type rules for each descriptor, Logitech LXU, still frame); 2 proptests (every parser total on arbitrary bytes, accepted descriptors keep Linux's minimum lengths); Kani `vc_parsers_total`, `vc_logitech_total`, `vs_frame_total`, `vs_header_total` |
| `wire::request`, `probe`, `payload`, `status`, `wire` | T0 T1 T3 | 6 unit tests (setups, sizes, payload sanity, status rules, GUID table, bitmaps); 6 proptests (request ↔ decoder, probe round trip at each size with the 1.0 defaults, payload encode ↔ decode and totality, status totality, views); Kani `payload_decode_total`, `payload_roundtrip`, `status_decode_total`, `probe_control_roundtrip`, `probe_control_sizes`, `request_roundtrip`, `bitmap_ops_bounded` |
| `negotiate` | T0 T1 T2 T3 | 2 unit tests (intervals discrete/continuous, nearest size, bandwidth estimate against a hand computation, packet counts, bytes per line); 4 proptests (discrete result in the list and optimal on sorted lists, continuous in range and on the step grid, smallest sufficient altsetting, the size distance against Linux's expression); Kani `try_interval_discrete_in_list`, `try_interval_continuous_in_range`, `closest_frame_minimal` (three frames at any distances), `size_distance_total` (any two sizes), `altsetting_smallest_sufficient`, `packets_per_urb_bounds`, `bandwidth_and_size_total`; scenarios below |
| `video` (reassembly) | T0 T1 T2 T3 | 6 unit tests (FID toggle and EOF, error bit, overflow, lost packet, requeue without nodrop, bulk payload over three transfers and a ZLP, `STREAM_NO_FID` resync on EOF, `MJPEG_NO_EOF` SOI split); proptest `reassembly_invariants` (any packet sequence: copies contiguous from 0 and inside each buffer, a frame's bytes equal its copies, every buffer accounted for); Kani `reassembler_packet_bounded`; scenarios below |
| `function`, `streaming`, `ctrl`, `controls`, `quirks`, `status`, `error` | T0 T1 T2 | 6 unit tests (quirk table count, rows, bit numbers; control table; flag merge; values; error mappings; status interval); 22 scenario tests against `halos-uvc-model` (below); property tests `frames_byte_exact`, `losses_damage_only_their_frames`, `parse_total_on_corruption`; the compile-time `Send` check |
| Fences, syncs, surprise removal | T2 | `tests/audit.rs` (2): `probe::audit::{fences, sync}` (with `usb_model::published`'s per-transfer ranges) over bring-up (the `GET_INFO` round, video init, probe), an isochronous capture with the status endpoint running and control requests, stop; and a bulk capture: clean, no finding. `tests/gone.rs` (2): `ModelHost::vanish_after(k)` at every host operation of enumeration, attach, controls, video init, negotiation, start, two captured frames and stop, isochronous (379 operations) and bulk (83): every run ends `Gone`, none panics or hangs (each step under `Sim::run_within`) |

Scenario tests, against the model through `halos-usb`'s real enumeration:

* `tests/attach.rs` (4): the VC topology, ids and the output terminal's
  namespace, the chain, the status endpoint and its interval, 15 controls
  (13 standard with table info, 2 XU); four formats (YUYV, NV12, MJPEG,
  H.264) with frames, intervals, a continuous range, the still image frame,
  color matching, five altsettings 128–3072 B; a bulk UVC 1.5 camera; a
  full-speed camera with a `uvc_ids[]` quirk row.
* `tests/stream.rs` (14): Linux's `uvc_video_init` and `uvc_probe_video`
  request sequences; YUYV 320×240 negotiated, alt 3 chosen, **four frames
  byte-exact** with sequence numbers; MJPEG and H.264 frames byte-exact;
  intervals (discrete, continuous, default-format fallback); **bulk**
  capture byte-exact and stop clearing the halt; payloads ending on a
  transfer boundary (ZLP); lost packets and the error bit damaging exactly
  their frames; a device without FID (`STREAM_NO_FID` row) and one without
  EOF; `PROBE_MINMAX`, `PROBE_DEF`, GET_DEF stall, two-byte GET_MIN/MAX,
  sign-extended bandwidth; `FIX_BANDWIDTH`; stalled probe and commit;
  restart after stop; unplug mid-stream; a camera that stops answering
  (every packet lost, frames damaged, requests stalling).
* `tests/controls.rs` (4): GET_INFO flags, GET_CUR/SET_CUR, ranges, a
  control without GET_MIN/MAX; out-of-range SET reported with the device's
  error code, wrong size, short replies zero-filled, unknown control; XU
  controls (GET_LEN/GET_INFO on first use, read-only); the status endpoint
  (control change mapped to the control, button).

Counts: 37 library tests (25 unit, 12 proptests), 30 integration tests
(4 attach, 14 stream, 4 controls, 3 properties, 2 audit, 2 removal sweeps,
1 send): 67, all passing (`scripts/check.sh --fast -p uvc`).

A proptest found a real totality bug during development: `DescView::read_into`
indexed its source for an empty read at an offset past the source (a view
of length 0 placed beyond the blob); empty reads now return at once
(`wire::tests::view_total` is its regression).

Kani: 19 harnesses in `src/proofs.rs`, run with
`scripts/kani.sh -p halos-uvc`: **19/19 verified**. Bounds chosen for
time: the continuous interval harness takes four concrete steps (a
symbolic 32-bit divisor makes CBMC slow) and widths below 2^20; the
nearest-size harness takes the distances as given, any size's being
proved by itself (`size_distance_total`); the descriptor
parsers are split per descriptor family over 17–34 symbolic bytes; the
reassembler harness runs two packets into a one-buffer queue.

Miri: `PROPTEST_CASES=4 MIRIFLAGS=-Zmiri-disable-isolation miri test -p
halos-uvc --lib` is clean (37 tests).

T0: `#![forbid(unsafe_code)]`, clippy pedantic clean, builds for
`wasm32-unknown-unknown` and the bare-metal targets. The driver, the core,
the model and the simulator build for `wasm32-wasip1` and run under
wasmtime (`model/examples/uvc_wasm_demo.rs`: enumerate, attach, controls,
negotiate 320×240 YUYV, three frames checked against the camera).

Control-future sizes (`tests/send.rs`, `size_of_val` over `NopHal`,
`HostDma`, a do-nothing host, x86_64, debug): `init_controls` 632 bytes,
`video_init` 768, `set_format` 760, `start` 960, `get` 688, `set` 704.
All are `Send` when the caller's host, HAL and buffer are
(`hw::testing::assert_send`).

Interrupts: none of its own (no registers), so no `IrqHandle`; the host's
completions are the only events. QEMU has no UVC device, so there is no
QEMU scenario (tier M).

## Performance

`benches/datapath.rs` (criterion, against `NopHal` + `HostDma` and a host
whose submits only accept) measures a payload header decode, one
isochronous packet through the reassembler, one packet's whole capture
path (post, completion with sync, fence, header read and reassembly,
release), one 16 KiB bulk transfer's, and the control-path function parse.
Not run as part of this change (benchmarks compile in every gate; numbers
to be recorded when measured).

## Integrating

```text
let config: Configuration<16, 32, 2048> = usb::enumerate::configure(..).await?;   // keeps the raw descriptors
let cfg = uvc::Config::for_function(&dev, &config, 0)?;                           // None: Linux would not bind
let mut cam = uvc::Controller::attach(&config, &dev, cfg, 0)?;
let mut s: uvc::Streaming = cam.streaming(&config, 0)?;
let mut bus = uvc::Bus { host: &mut host, hal, usb: &usb_cfg, dev: &dev, config: &config, alts: &mut alts, scratch: &mut ctl };
cam.init_controls(&mut bus).await?;
cam.video_init(&mut bus, &mut s).await?;
let n = cam.set_format(&mut bus, &mut s, FormatRequest { fourcc: FourCc::YUYV, width: 640, height: 480 }).await?;
let started = cam.start(&mut bus, &mut s).await?;
let mut cap = Capture::<_, 4>::new(&started, dev.handle, xfer_dma, ReassemblyParams::for_stream(&started, cfg.quirks(), cfg.nodrop))?;
for id in 0..4 { cap.queue(FrameBuffer { id, len: started.max_frame_size })?; }
loop {
    cap.fill(host, hal)?;
    host.poll(hal);
    while let Some(c) = host.take_completion(dev.handle, cap.endpoint()) {
        let done = cap.complete(hal, &c)?;
        for ev in done.events.as_slice() { /* Copy: cap.buffer()[src..src+len] → frame `buffer` at `offset`; Frame: deliver, queue again */ }
        cap.release(done.slot);
        if done.stopped.is_some() { /* take_queued(), stop */ }
    }
}
cam.stop(&mut bus, &mut s, &started).await?;
```

A configuration with many frame sizes needs a raw capacity `R` that holds
it (`attach` refuses an incomplete copy with `Invalid::RawIncomplete`);
2 KiB covers most cameras, 4–8 KiB the largest.

## Known gaps

* Video output streams (bulk encode), the iSight's proprietary payload,
  UVC metadata buffers (`uvc_metadata.c`, the D4XX and MSXU formats are
  only flagged), hardware timestamp recovery (`uvc_video_clock_*`: PTS and
  SCR are decoded, the PTS is reported per frame), still image capture
  (the descriptor is parsed; methods 2 and 3 are not driven), the privacy
  GPIO entity, suspend/resume and autosuspend.
* No V4L2 control mappings, menus or value cache: controls are raw bytes
  by entity and selector; `RESTORE_CTRLS_ON_INIT` therefore has nothing to
  restore. `FORCE_BPP` (it needs `v4l2_format_info`) and V4L2 input
  selection (`IGNORE_SELECTOR_UNIT`) are carried, not acted on.
* `STATUS_INTERVAL`'s interval is computed and reported; the host runs the
  status endpoint at the configured `bInterval`.
* The Elgato Cam Link 4K's `usb_reset_device` after a crashed probe is the
  caller's (`Detected::elgato_crashed`).
* Capacities (Linux allocates exactly): 16 entities, 4 chains, 4 streaming
  interfaces per header, 8 formats and `F` frames per interface (frames
  past `F` counted), 12 intervals per frame (more are counted; the
  discrete count is clamped), 8-byte `bmControls`, 8 source pins, 48
  controls, 32-byte control values (larger XU controls are refused), 160
  transfer slots.
* Deviations: a descriptor of bLength 0 inside the class bytes ends the
  walk (Linux relies on the USB core having refused it); the nearest-size
  distance is computed in 64 bits (Linux's 32-bit `unsigned int` would
  wrap for sizes past 65535²); a probe answer whose frame index is unknown
  after a format change falls back to the new format's first frame.
* `usb_endpoint_max_periodic_payload` was lifted into `halos-usb`
  (`usb::wire::ch9::max_periodic_payload`); `halos-usb-audio` keeps its own
  copy until a cohesion pass switches it.
