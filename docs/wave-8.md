# Wave 8

Branch `wave-8` (from `main` at 19f038a). Eight authors work concurrently,
each on a disjoint set of crates. The standing instructions are
`docs/agent-brief.md`; this file adds what is specific to the wave.

| Lane | Crates | Test |
|---|---|---|
| A | `drivers/usb/dwc3` (+ model) | M |
| B | `drivers/usb/thunderbolt` (USB4/TB connection manager, + model) | M |
| C | `drivers/media/uvc` (+ model) | M (QEMU has no UVC device) |
| D | `drivers/net/i40e` (+ model) | M |
| E | `drivers/net/ice` (+ model) | M |
| F | `drivers/net/mlx5` (+ model) | M |
| G | `drivers/iommu/amd-iommu` (+ model) | Q x86 `-device amd-iommu` |
| H | `spec/nvme` (lifted from `drivers/storage/nvme`), `drivers/storage/nvme-tcp` (+ model) | M |

## Shared rules for this wave

- Lanes D and E share a concept (the Intel AdminQ). Each keeps its own
  AdminQ in its crate this wave; both READMEs record what would lift into
  `intel-eth` (or a new Intel family crate) so a cohesion pass does it
  once. Both may *read* `drivers/net/intel-eth` and reuse what is there;
  neither changes it except additively, and only lane D adds to it (lane
  E asks in its report).
- Lane G implements `subsys/iommu`'s traits (read `subsys/iommu` and both
  existing IOMMU drivers first). QEMU allows one IOMMU per machine and the
  x86 run already has `intel-iommu`: add a second, small QEMU invocation
  to `scripts/qemu-run-x86.sh` for the AMD IOMMU scenario (its own feature
  list; keep the main run unchanged), or a separate script if cleaner.
- Lane H moves the NVMe command/queue-entry codecs that a fabrics host
  needs out of `drivers/storage/nvme/src/wire` into `spec/nvme`, and makes
  `nvme` use them (the PCIe driver must stay green, its Kani count must not
  drop; harnesses move with the code). Lane H owns `drivers/storage/nvme`
  this wave. NVMe/TCP runs over a byte stream the caller provides (a
  trait: no sockets, no network stack in the crate): PDU codecs, the
  ICReq/ICResp handshake, digests, the queue state machine, Connect and
  Property Get/Set, and I/O with in-capsule / R2T data, as sync
  submit/poll with thin async wrappers.
- USB lanes (A, C) plug into `subsys/usb` as its README describes (C as a
  class driver like `drivers/sound/usb-audio`, A as a host or gadget
  controller); changes to `subsys/usb` are additive and listed. Lane A
  owns any new gadget-side abstraction; put it in `subsys/usb` only if it
  is clearly the subsys's charter, otherwise keep it in dwc3 and say so.
- Firmware-protocol drivers (D, E, F): the firmware is the device's; the
  host side (admin/command queues, mailbox, event queues, completion
  queues, data rings) is ours. Models emulate a minimal firmware.
- Shared files (root `Cargo.toml`, root `README.md`, `docs/roadmap.md`,
  `ARCHITECTURE.md`, `harness/scenarios/{Cargo.toml,src/lib.rs}`, the boot
  crates' `Cargo.toml`, `scripts/qemu-run*.sh`): re-read immediately before
  each edit, one-line additions, never reorder or reformat. Do not
  commit. Mark your roadmap row ▶ when you start and ✓ (with what is
  covered) when green. Do not run benchmarks.
