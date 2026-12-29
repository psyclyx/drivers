# halos-qcom-icp

Host interface of the Qualcomm camera ICP v2.1 (`qcom,cam-icp_v2_1`), the
processor whose firmware runs the offline image pipelines. SM8850 has two of
them: ICP0 drives the IPE, ICP1 the OFE. Model-only: no silicon and no
firmware has run this code.

## Scope

- Register handshake with the memory map of the firmware, initialization,
  system properties, ping, log and failure reason.
- Three rings in shared memory with checked firmware indexes.
- Sessions of IPE and OFE: open, IO configuration, frames, abort, close, and
  mapping of command memory on the IPE.
- Ownership of every buffer until the firmware returns it, the session ends
  or the processor is shut down.
- Power collapse of the ICP with resume, watchdog, system errors.

IPE and OFE have no driver of their own. The kernel never touches their
registers: it switches clocks and power, and the firmware does the rest.

A new crate. The transport resembles [vidc](../qcom-vidc), but the queue
headers, packets, sessions and registers all differ.

## Linux files covered

From `camera-kernel/drivers/cam_icp` in the OnePlus SM8850 modules tree:

| Linux | Here |
| --- | --- |
| `fw_inc/hfi_reg.h`, `icp_v2_hw/cam_icp_v2_reg.h` | `regs`, `queue` |
| `fw_inc/hfi_sys_defs.h`, `fw_inc/hfi_session_defs.h` | `wire` |
| `hfi.c` | `queue`, `Controller::start`, `Controller::resume` |
| `icp_v2_hw/cam_icp_v2_core.c` | `IrqHandle`, `Controller::on_irq` |
| `icp_hw_mgr/cam_icp_hw_mgr.c`: messages, sessions, regions, collapse | `Controller` |

## Layout and ownership

`Controller<M, D, P, S, F>` owns the `icp_csr` and `icp_wd0` mappings, the
shared memory `D` of `queue::SIZE` bytes and up to `F` buffers `P` for `S`
sessions. `Flight` names a buffer by session and frame number. A session
identity is never reused, so a late answer cannot hit a new session.
Everything arrives as an `Event`. Linux drops the frames of an ended session.
Here `reclaim` returns them.

The controller checks that a buffer lies in the first 4 GiB. It cannot check
the addresses inside it: put the ICP and its pipeline behind an IOMMU, and let
`P` own the images as well.

## Integrating

1. Start CPAS with [`v1080`](../qcom-cpas), vote bandwidth, power the camera
   domain and set the ICP clock.
2. Boot the firmware through the secure world, [`halos-qcom-pas`](../../platform/qcom-pas)
   with `CAMERA_ICP` and ID 0x21, or `CAMERA_ICP_1` and ID 0x32. Synchronize the
   interrupt line, call `start`, then send `Property::Memory`.
   `Windows::oneplus_15` has the address ranges of that phone. The shared
   memory goes to the start of its `uncached` range, mapped uncached.
3. Before the first session power IPE or OFE and send `Property::Collapse`
   and `Property::Compression`. The phone's words are 0x3f083 for fetch and
   0x1620f for write. For the firmware to collapse the pipeline between
   frames, use `collapse` of the CPAS driver and hand the power domain to its
   hardware control.
4. `open`, `settle`, `set_io`, `settle`. Then `submit` frames. The buffers
   are those that the camera user space prepares.
5. Pass interrupts to `on_irq`, then call `poll` until `None` and `log` until
   `None`.
6. To end a session: `abort`, `settle`, `close`, `settle`, then `reclaim`
   until `None`.
7. To sleep: `suspend`, then suspend the processor through the secure world.
   Resume it there first, then call `resume`.
8. After an error that ends in `State::Failed` shut the processor down in the
   secure world, call `halted`, `reclaim` the buffers, and begin at step 2.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Rings, packets, messages | T3 | Three Kani harnesses and two properties: exact ring counts, framed packets, a decoder that takes any input, region lists, tokens |
| Control | T2 | Nine scenarios: memory map and properties, frames of two sessions on both pipelines, failed boots, abort and lost frames, collapse, four fatal reports, a full command ring with wraps, log and failure text, refusals and strays |
| Integration | T2 | Three tests: fence and sync audits with removal across 114 accesses, `Send`, memory checks |

On x86-64 debug the `start`, `settle`, `suspend` and `resume` futures take
376, 304, 336 and 320 B with 4 sessions and 32 buffers. `qcom_icp_wasm_demo` runs a
frame on each ICP. The Criterion target encodes and decodes frame messages.
No timings.

## Known gaps

- The content of IO configurations and frame commands is unknown to the
  open sources. The model's frames are invented.
- Boot without the secure world, with the `icp_sys` window. The phone does
  not map it.
- Whether the response register survives a warm restart. Linux does not
  clear it before the handshake, and so does this driver not.
- Synx and IPCLite, the fences between the subsystems, are other drivers.
  Only their regions are passed on.
- Frame timers, clock and bandwidth scaling by frame rate, the choice of
  requests to flush and memory dumps are policy of the caller.
- BPS sessions: the phone has none.
