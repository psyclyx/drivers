# halos-virtio

A pure, verified, `no_std` virtio stack: the PCI transport (modern and
legacy) and the virtio-mmio transport (versions 1–3), split and packed
virtqueues, and nine device classes including Trusty IPC, virtio-net, virtio-blk, virtio-scsi,
virtio-console, virtio-rng, virtio-input, virtio-gpu (2D) and
virtio-balloon. It is the hardware knowledge of Linux `drivers/virtio/`,
`drivers/net/virtio_net.c`, `drivers/block/virtio_blk.c`,
`drivers/scsi/virtio_scsi.c`, `drivers/char/virtio_console.c`,
`drivers/char/hw_random/virtio-rng.c` and `drivers/gpu/drm/virtio/`
(register layouts, the status handshake, feature policy, ring index
arithmetic and event suppression, header formats, every decision) expressed
as state machines over plain data, with every effect on the world behind a
trait the caller implements. No allocation, no locks, no atomics, no
`unsafe`. It depends on `halos-hw` and, for virtio-gpu, `halos-fb` (pixel
formats, EDID, damage). virtio-scsi carries CDBs as bytes; the
transport-independent `halos-scsi` crate builds them (the tests and the
QEMU scenario do).

## Features

Each device class is a cargo feature; all nine are on by default, so
`halos-virtio = { .. }` is the whole stack:

| Feature | Adds | Pulls in |
|---------|------|----------|
| `net` | `net::{NetDevice, validate, rx, tx, ctrl}` | |
| `blk` | `blk::{BlkDevice, Request, submit, exec}` | |
| `scsi` | `scsi::{ScsiDevice, submit, exec, control, event}` | |
| `console` | `console::{ConsoleDevice, control, port}` | |
| `rng` | `rng` | |
| `input` | `input::InputDevice` and its queues | |
| `gpu` | `gpu::{GpuDevice, Fences, CmdBuf, exec, cursor, FORMATS, damage}` | `halos-fb` |
| `balloon` | `balloon::{BalloonDevice, tell_host, stats}` | |
| `trusty` | `tipc::{Controller, Device, Session}` | `halos-trusty`, `halos-ipc`, `halos-trusty-ipc` |

Without its feature a class module is absent, `wire` codecs included, and
so are the error rows naming it (`Fault::Blk`, `Fault::Gpu`, `Fault::Scsi`,
`Fault::CtrlRejected`, `Wait::GpuResponse`, `Invalid::{Scanout, Port, Lun}`;
`hw::errors!` carries a row's `#[cfg]` onto its match arms). The
transports, virtqueues, `ring::exec_on`, the control path and the
features/quirks are always built. `--no-default-features` and every
single feature build for `x86_64-unknown-none` warning-free.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the virtio model under `wasmtime`
(`drivers/virtio/virtio/model/examples/virtio_wasm_demo.rs`) and QEMU's devices
on bare-metal aarch64 (`harness/boot-qemu`): `virtio-blk-pci` (split and
packed rings) and `virtio-net-pci` (`virtio_blk_roundtrip`,
`virtio_blk_packed_roundtrip`, `virtio_net_arp_roundtrip`), and
`virtio-rng-device` and `virtio-blk-device` over virtio-mmio
(`virtio_mmio_rng`, `virtio_mmio_blk_roundtrip`), `virtio-rng-pci`
(`virtio_rng_read`), `virtio-serial-pci` + `virtconsole`
(`virtio_console_write`), `virtio-scsi-pci` + `scsi-hd`
(`virtio_scsi_roundtrip`), `virtio-keyboard-pci` + `virtio-tablet-pci`
(`virtio_input_probe`), `virtio-balloon-pci` (`virtio_balloon_inflate`) and
`virtio-gpu-pci` (`virtio_gpu_scanout`).

## Device classes

| Class | Module | Linux | What is implemented |
|-------|--------|-------|---------------------|
| net | `net/` | `virtio_net.c` | see Scope below |
| blk | `blk/` | `virtio_blk.c` | see Scope below |
| scsi | `scsi/` | `virtio_scsi.c` | `virtscsi_probe()`'s config reads and defaults, `virtscsi_init()`'s `sense_size`/`cdb_size` writes, the single-level LUN of `virtio_scsi_init_hdr()`, `__virtscsi_add_cmd()`'s `[req][data-out][resp][data-in]` chain (`submit`) and a synchronous `exec`, `virtscsi_complete_cmd()`'s response decode and sense clamp, multiple request queues from `VIRTIO_SCSI_VQ_BASE`, TMF (`virtscsi_tmf()`, LUN reset, abort) and AN on the control queue, the event queue (`virtscsi_kick_event()`, transport reset / param change decode) |
| console | `console/` | `virtio_console.c` | probe (`MULTIPORT`, `SIZE`, `EMERG_WRITE`, `max_nr_ports`), `init_vqs()`'s queue numbering, the control protocol (`DEVICE_READY`, `PORT_ADD`/`REMOVE`, `PORT_READY`, `CONSOLE_PORT`, `PORT_NAME`, `PORT_OPEN`, `RESIZE`) with a synchronous `__send_control_msg()`, port receive buffers and writes (`__send_to_port()`), emergency write |
| rng | `rng/` | `virtio-rng.c` | `request_entropy()` (one pending buffer), `copy_data()`'s clamp of the used length, a bounded synchronous `read` |
| input | `input/` | `virtio_input.c` | `virtinput_probe()`'s configuration-space queries (name, serial, device ids, property bits, the event-code bitmap of each `EV_*` type, `absinfo`, MT slots), event buffers posted and re-posted (`virtinput_recv_events()`), status events (LEDs) on the status queue |
| gpu | `gpu/` | `drm/virtio/virtgpu_{kms,vq,fence}.c` | probe (`num_scanouts`, `num_capsets`, `EDID`), the 2D command set (`GET_DISPLAY_INFO`, `GET_EDID`, `RESOURCE_CREATE_2D`, `RESOURCE_UNREF`, `ATTACH_BACKING`/`DETACH_BACKING`, `SET_SCANOUT`, `TRANSFER_TO_HOST_2D`, `RESOURCE_FLUSH`) as a command channel (`submit`/`exec` with `check_response`), fences (`virtio_gpu_fence_emit()`/`_event_process()`), the cursor queue, display-change events |
| balloon | `balloon/` | `virtio_balloon.c` | probe, `towards_target()` (rounded to a whole guest page), `fill_balloon()`/`leak_balloon()` via `tell_host()` with PFN arrays of `VIRTIO_BALLOON_ARRAY_PFNS_MAX`, `pages_per_page`, `update_balloon_size()`, the statistics queue (primed before `DRIVER_OK`, refilled on request) |
| Trusty IPC | `tipc/` | `trusty-virtio.c`, `trusty-ipc.c` | Secure resource table, shared pages, coalesced notifications and IPC routing |

Eight classes run over PCI modern, PCI legacy where the class has a
transitional id, and virtio-mmio. Trusty IPC uses the secure monitor
transport and shares the same split-ring implementation.

## Scope

| Implemented | Where |
|-------------|-------|
| Modern PCI transport: vendor capability discovery over a caller `PciConfig` (`VIRTIO_PCI_CAP_COMMON/NOTIFY/ISR/DEVICE/PCI_CFG`, `vp_modern_map_capability()`'s length and alignment checks), `struct virtio_pci_common_cfg` as `Reg` consts, `DeviceStatus`/`Isr` as `bitfield!` types, 64-bit features through the select registers, queue select/size/enable/addresses/notify offset × multiplier, MSI-X queue and config vectors with read-back, config generation, `queue_reset` | `pci/cap.rs`, `pci/modern.rs`, `pci/mod.rs` |
| Legacy PCI transport: the I/O register block, 32-bit features, 4 KiB-aligned PFN queue addresses with the `vring_init` layout check, 16-bit device-fixed queue size, MSI-X registers, device config at 20/24, bytewise config access | `pci/legacy.rs` |
| One `Transport` trait over both; `Controller` lifecycle: `new` (reads only), `reset` (status 0, wait for 0, `ACKNOWLEDGE`), `negotiate` (`DRIVER`, `virtio_dev_probe()`'s feature arithmetic, `VERSION_1` required on modern, 32-bit truncation on legacy), `refine_features` (the `validate()` hook), `features_ok` (`FEATURES_OK` read-back, `ACCESS_PLATFORM` platform policy), `setup_queue`, `set_queue_vector`/`set_config_vector` (`VectorRejected` on `NO_VECTOR`), `enable_queue`, `driver_ok`, `fail`, generation-stable `read_config`, `reset_queue` (`VIRTIO_F_RING_RESET`); every transition through `hw::lifecycle::enter` (`State` is `hw::staged!`); the interrupt path as an `IrqHandle` (`take_irq`: read and acknowledge the ISR or virtio-mmio `InterruptStatus`, no `hal`) and `on_irq` (`DEVICE_NEEDS_RESET` on a configuration interrupt → `Fault::NeedsReset`) | `ctrl.rs`, `pci/mod.rs` |
| The command channel every synchronous helper shares: `ring::exec_on(hal, vq, token, what, bound)` kicks and waits (`hw::wait::until`) for the token's used entry, a broken queue ending the wait as `Fault::QueueBroken`; `From<AddError> for Error` | `ring/mod.rs` |
| Register maps as `hw::regs!` (`VIRTIO_PCI_COMMON`, `VIRTIO_PCI_ISR_CFG`, `VIRTIO_PCI_NOTIFY_CFG`, `VIRTIO_PCI_DEVICE_CFG`, `VIRTIO_PCI_LEGACY`, `VIRTIO_MMIO`) with Linux's `#define` names; ISR, interrupt acknowledge and configuration space `unordered`, notify areas `region`; the model matches on the same offsets | `pci/modern.rs`, `pci/legacy.rs`, `mmio/mod.rs` |
| Split virtqueue: descriptor table, available/used rings, free list in driver memory (`desc_extra`), chains from `Segment`s, indirect tables from a caller pool (one table per head), `virtqueue_add_split`/`kick_prepare_split`/`get_buf_ctx_split`/`disable_cb_split`/`enable_cb_prepare_split`/`enable_cb_delayed_split`/`vring_interrupt` with `vring_need_event` and the `used_event = 0` disable hack, `VRING_USED_F_NO_NOTIFY`/`VRING_AVAIL_F_NO_INTERRUPT` without `EVENT_IDX`, `NOTIFICATION_DATA`, `ORDER_PLATFORM` barriers | `ring/split.rs` |
| Packed virtqueue: `AVAIL`/`USED` wrap-counter flags, buffer ids from a free list with `desc_state[].num/last`, the head-flags-last publish, `last_used_idx` with the wrap bit, driver/device event suppression structures (`ENABLE`/`DISABLE`/`DESC` with the wrap adjustment of `kick_prepare_packed`), indirect tables, `enable_cb_delayed_packed` | `ring/packed.rs` |
| Ring codecs (`vring_desc`, `vring_used_elem`, `vring_packed_desc`, event words), layouts (`vring_size()`, packed), `need_event`, `notification_data` | `ring/wire.rs`, `ring/layout.rs`, `ring/mod.rs` |
| virtio-net: `virtio_net_hdr_v1`, Linux's `VIRTNET_FEATURES`/`features_legacy` tables and this crate's supported subset, `virtnet_validate()` (control-queue dependencies, MTU < 68), `virtnet_probe()`'s derivation (header length, mergeable/big/small receive modes, `max_queue_pairs`, MAC, MTU, link, speed/duplex), `mergeable_min_buf_len()`/`get_mergeable_buf_len()`, the mergeable reassembly state machine over used entries (`receive_mergeable()`), `xmit_skb()`'s header+payload chain and `virtio_net_hdr_from_skb()` offload encoding, control queue commands (`RX_PROMISC`/`ALLMULTI`, `MAC_TABLE_SET`, `MAC_ADDR_SET`, `VLAN_ADD/DEL`, `ANNOUNCE_ACK`, `MQ_VQ_PAIRS_SET`, `GUEST_OFFLOADS_SET`) with the synchronous `exec`, `virtnet_config_changed_work()` (link, announce, `virtnet_update_settings()`) | `net/` |
| virtio-blk: `virtio_blk_outhdr`, status decode (`virtblk_result()`), discard/write-zeroes ranges, Linux's feature tables, `virtblk_read_limits()` (seg_max clamps, size_max, block size, topology, discard, write zeroes, secure erase, cache mode), `virtblk_add_req()` chains for IN/OUT/FLUSH/GET_ID/DISCARD/WRITE_ZEROES/SECURE_ERASE, `submit` and synchronous `exec`, capacity re-read, multi-queue as independently owned queues | `blk/` |
| The PCI id arithmetic (transitional `0x1000..=0x103f` via the subsystem id, modern `0x1040..`), `Quirks` as platform policy (`ACCESS_PLATFORM_REQUIRED`, `FORCE_LEGACY`), `Timeouts::LINUX` | `quirks.rs`, `ctrl.rs` |

### Linux files covered

* `drivers/virtio/virtio.c`: `virtio_dev_probe`, `virtio_features_ok`,
  `virtio_reset_device`, `virtio_add_status`, `virtio_device_ready`,
  `virtio_config_changed`, `register_virtio_device` (the `ACKNOWLEDGE`).
* `drivers/virtio/virtio_ring.c`: `virtqueue_add_split`,
  `virtqueue_kick_prepare_split`, `virtqueue_get_buf_ctx_split`,
  `detach_buf_split`, `virtqueue_disable_cb_split`,
  `virtqueue_enable_cb_prepare_split`, `virtqueue_enable_cb_delayed_split`,
  `virtqueue_vring_init_split`, `virtqueue_reset_split`,
  `virtqueue_add_packed`, `virtqueue_add_indirect_packed`,
  `virtqueue_kick_prepare_packed`, `virtqueue_get_buf_ctx_packed`,
  `update_last_used_idx_packed`, `is_used_desc_packed`, `detach_buf_packed`,
  `virtqueue_disable_cb_packed`, `virtqueue_enable_cb_prepare_packed`,
  `virtqueue_enable_cb_delayed_packed`, `virtqueue_vring_init_packed`,
  `virtqueue_reset_packed`, `vring_interrupt`, `virtqueue_kick`,
  `virtqueue_notify`, `virtqueue_poll`, `vring_notification_data`,
  `vring_transport_features`.
* `drivers/virtio/virtio_pci_modern.c`, `virtio_pci_modern_dev.c`:
  `vp_modern_probe`, `virtio_pci_find_capability`, `vp_modern_map_capability`,
  `vp_modern_get/set_extended_features`, `vp_modern_get/set_status`,
  `vp_reset`, `vp_finalize_features`, `vp_transport_features`,
  `vp_check_common_size`, `vp_active_vq`, `setup_vq`, `vp_modern_find_vqs`,
  `vp_modern_queue_vector`, `vp_modern_config_vector`,
  `vp_modern_queue_address`, `vp_modern_set_queue_enable`,
  `vp_modern_map_vq_notify`, `vp_modern_set_queue_reset`,
  `vp_modern_disable_vq_and_reset`, `vp_modern_enable_vq_after_reset`,
  `vp_get`/`vp_set`, `vp_generation`.
* `drivers/virtio/virtio_pci_legacy.c`, `virtio_pci_legacy_dev.c`:
  `vp_legacy_probe`, `vp_legacy_get/set_features`, `vp_legacy_get/set_status`,
  `vp_legacy_queue_vector`, `vp_legacy_config_vector`,
  `vp_legacy_set_queue_address`, `vp_legacy_get_queue_enable`,
  `vp_legacy_get_queue_size`, `setup_vq`, `del_vq`, `vp_get`/`vp_set`.
* `drivers/virtio/virtio_pci_common.c`: `vp_notify`, `vp_interrupt`,
  `vp_config_changed`, `vp_request_msix_vectors` (the vector policy),
  `virtio_pci_id_table`.
* `drivers/net/virtio_net.c`: `features[]`/`features_legacy[]`,
  `virtnet_validate`, `virtnet_validate_features`, `virtnet_probe`,
  `virtnet_set_big_packets`, `virtnet_check_guest_gso`,
  `mergeable_min_buf_len`, `get_mergeable_buf_len`, `add_recvbuf_small/big/
  mergeable` (the posted lengths), `receive_buf`, `receive_mergeable`,
  `xmit_skb`, `virtnet_send_command_reply`, `virtnet_rx_mode_work`,
  `virtnet_set_mac_address`, `virtnet_vlan_rx_add_vid/kill_vid`,
  `virtnet_ack_link_announce`, `virtnet_set_queues`,
  `virtnet_set_guest_offloads`, `virtnet_config_changed_work`,
  `virtnet_update_settings`.
* `drivers/block/virtio_blk.c`: `features[]`/`features_legacy[]`,
  `virtblk_result`, `virtblk_add_req`, `virtblk_setup_cmd`,
  `virtblk_setup_discard_write_zeroes_erase`, `virtblk_get_id`,
  `virtblk_read_limits`, `virtblk_get_cache_mode`, `virtblk_probe` (queue
  depth), `init_vq` (minimum ring), `virtblk_update_capacity`.
* `include/uapi/linux/virtio_config.h`, `virtio_ring.h`, `virtio_pci.h`,
  `virtio_net.h`, `virtio_blk.h`, `virtio_ids.h`.

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, the concurrency contract, waiting, lifecycle, kernel wiring
src/pci/          mod.rs: Transport trait, DeviceStatus, Isr, IrqHandle, Irq; cap.rs: capability discovery; modern.rs; legacy.rs
src/ring/         mod.rs: Virtqueue trait, exec_on, NotifyReg, QueueOptions, need_event; split.rs; packed.rs; wire.rs; layout.rs
src/net/          mod.rs: NetDevice, NetFeatures, validate; wire.rs; rx.rs (Reassembler, sizing); tx.rs; ctrl.rs
src/blk/          mod.rs: BlkDevice, Limits, Request, Transfer, submit, exec; wire.rs
src/scsi/         mod.rs: ScsiDevice, Request, ReqBuf, Transfer, submit, exec, control (TMF, AN), event; wire.rs
src/console/      mod.rs: ConsoleDevice, queue numbering, control (handshake, send), port (rx buffers, write); wire.rs
src/rng/          mod.rs: request, received, read
src/input/        mod.rs: InputDevice (config-space queries, bitmaps, abs_info), post_event_buf, event_at, send_status; wire.rs
src/gpu/          mod.rs: GpuDevice, Fences, CmdBuf (+ edid_block), Transfer, submit, exec, check_response, cursor, FORMATS, damage; wire.rs
src/balloon/      mod.rs: BalloonDevice, tell_host, stats; wire.rs
src/mmio/         mod.rs: MmioTransport (Transport for virtio-mmio v1-3), MmioInfo, regs
src/ctrl.rs       Controller, Config, Timeouts (hw::Bound), State (hw::staged!): the async control path over any Transport
src/features.rs   Features (hw::flags!), negotiate()
src/quirks.rs     identify() (the id table), Quirks, DeviceType
src/error.rs      hw::errors! vocabulary: Wait, Invalid, Unsupported, Fault (Error = hw::Error<Vocab>)
src/proofs.rs     Kani harnesses (cfg(kani))
tests/            scenario tests against halos-virtio-model through halos-sim
benches/          criterion data-path benchmark against hw::NopHal + ArrayMmio + HostDma
```

Ownership follows virtio's units of exclusive access:

* `Controller<X: Transport>` owns the transport's register windows and the
  lifecycle state. One task drives it (`&mut self`, `async fn` for the waits).
* Each virtqueue is a value: `SplitQueue<D, M, T, N>` or
  `PackedQueue<D, M, T, N>` owns its ring memory (`D: DmaBuffer`, laid out
  by `ring::layout`), the per-descriptor token table (`N >= size`, a const
  generic array, so nothing is allocated) and its notify register
  (`NotifyReg<M>`). Independently ownable: one per CPU or blk-mq hardware
  context, under the caller's exclusion. A queue refuses to be built for a
  ring type the negotiation did not pick (`Unsupported::RingType`). Its
  indices, free list and tokens are one `Copy` value (`state()`), so a
  queue moves between contexts as `into_buffers()` plus that value and is
  rebuilt with `from_parts(buf, notify, state)`.
* The interrupt path is an `IrqHandle<M>` (`Controller::irq_handle`): a
  register handle that reads and acknowledges the ISR in `take_irq()` and
  returns a `Copy` `Irq`; it has no `hal`, so it cannot log or sleep. The
  owner hands `irq.queue()` to the queues and `irq.config()` to
  `Controller::on_irq` and the device class.
* Indirect tables come from a caller pool with one table per head/id, so a
  chain's table is found by its id and needs no allocation.
* Buffers and payload are the caller's: posted as `hw::Segment`s with a
  token, returned as `Used { token, len, slot }`. The virtio-net and
  virtio-blk headers live in caller memory too; the crate encodes them and
  the caller writes them (`blk::ReqBuf::stage`, `net::ctrl::Command::stage`
  do the writing for the two cases with a status/ack byte).
* The driver issues every fence of `virtio_ring.c` (`virtio_wmb` before the
  index/flags publish, `virtio_rmb` after a used entry is seen, `virtio_mb`
  before reading the device's suppression state, `virtio_store_mb` around
  `used_event`), as `Fence::DmaWrite`/`DmaRead`/`Full`, all `Full` under
  `VIRTIO_F_ORDER_PLATFORM`. The caller only implements `Hal::fence`.

`Controller::new` reads the device's features and `num_queues` and writes
nothing but the feature-select registers. PCI configuration space is read
once, at discovery, through the caller's `hw::PciConfig`.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `ring::need_event` | T3 | Kani: equals "event index in `[old, new)`" for all 2^48 triples (`need_event_is_window_membership`) |
| `ring::wire` codecs, packed flag arithmetic | T3 | Kani: split/packed descriptor and used-element round trips for every field value; `packed_avail_flags`/`packed_used_flags`/`packed_is_used`/`packed_is_avail` agree for both wrap values; `off_wrap` packing (`ring_codecs_roundtrip`, `packed_flags_and_off_wrap`); proptests |
| `ring::layout` | T3 | Kani: `SplitLayout::total == vring_size()` from the header for every power-of-two size and alignment, parts aligned and inside (`split_layout_matches_vring_size`); `valid_queue_size` exact (`valid_queue_size_is_pow2_le_32768`) |
| `features::negotiate`, transport mask | T3 | Kani: masked intersection for all 64-bit triples; mask is bits 28..42 (`negotiate_is_masked_intersection`) |
| `pci::legacy::queue_pfn` | T3 | Kani: defined exactly for 4 KiB-aligned addresses whose PFN fits 32 bits (`legacy_pfn`) |
| `quirks::identify` | T3 | Kani: `vp_modern_probe()`'s id arithmetic for every vendor/device/subsystem (`pci_id_arithmetic`) |
| `net::wire` header, `net::rx` sizing | T3 | Kani: header and control header round trips (`net_header_roundtrip`); `mergeable_min_buf_len` ≥ `GOOD_PACKET_LEN` and a full ring holds the largest packet, `mergeable_buf_len` within a page and cache-line rounded (`mergeable_sizing_bounds`) |
| `blk::wire`, `blk::Request::chain` | T3 | Kani: `OutHdr`/`DiscardSegment`/`Status` round trips; chain shape (header first, status last, data on `virtblk_add_req()`'s side) for every request type and 0..3 segments (`blk_request_chain_shape`) |
| `hw::PciConfig` narrow defaults | T3 | Kani (`halos-hw`): 8/16-bit RMW defaults touch exactly their bytes (`pci_config_narrow_defaults`) |
| `SplitQueue`, `PackedQueue` | T2 | Scenario tests against the model's device side: wrap many times in order, indirect tables, 3-descriptor chains across the packed wrap boundary, kick suppression under the device's `Notify`/`Poll`/`Batch(n)` policies (kick count equals what the event index demands), interrupt suppression (`disable_callbacks`, `enable_callbacks`, `enable_callbacks_delayed`, `on_interrupt`), `NOTIFICATION_DATA` stores, `ORDER_PLATFORM` fences, reset; unit tests over `HostDma` for every `virtio_ring.c` path |
| Rings under random interleavings | T1 | proptests: random add/kick/tick/poll/disable/enable sequences on 4..16-slot split and packed rings, with `EVENT_IDX` and `Batch(1..4)` devices and without `EVENT_IDX` (flags only, indirect or not): no chain lost or duplicated, order kept, free count restored |
| `Controller` bring-up, both transports | T2 | Scenario tests: attach writes nothing, the status write sequence `0,1,3,0xb,0xf`, transport feature policy (refusing `RING_PACKED`, `VERSION_1` required, `ACCESS_PLATFORM_REQUIRED`), `FEATURES_OK` refused, `refine_features`, `virtnet_validate` (MTU < 68, control-queue dependencies), queue setup rules (index, size, enabled, lifecycle), MSI-X vectors and `NO_VECTOR` rejection, ISR vs vectors, config change with generation, `ConfigUnstable` under a storm, queue reset, legacy bring-up with the `vring_init` layout check and a request through `QUEUE_NOTIFY`, gone device, stuck reset within `Timeouts::reset`, `NEEDS_RESET` |
| virtio-net | T2 | Scenario tests: probe policy (mergeable/big/small, legacy 10-byte header, no `CTRL_VQ` → one pair), transmit with header, mergeable receive in one buffer and across 36 buffers, too-many-buffers drop and discard, small and big modes, every control command with the model's state checked, control command timeout, two queue pairs with per-queue vectors, link down/up and announce with `ANNOUNCE_ACK`, loopback |
| virtio-blk | T2 | Scenario tests: `virtblk_read_limits` values, write/flush/read round trips with multi-segment chains, `GET_ID`, `DISCARD`, `WRITE_ZEROES` (unmap), out-of-range and read-only `IOERR`, `UNSUPP`, forced I/O error, request timeout, broken queue, two queues on vectors 1 and 2, a packed-ring round trip |
| Random I/O vs shadow | T1 | proptests: random writes/reads/flushes against a shadow disk on split and packed rings; random frame sizes through a loopback device with random mergeable buffer sizes, `num_buffers` checked |
| Fault handling | T2 | Used entry with an id out of range or not a head (queue broken, refused adds, recovery by reset), `len` lie passed through, dropped kick (lost for good under `EVENT_IDX`, recovery by reset), config change storm, `NEEDS_RESET`, device vanishing, `FEATURES_OK` refused then cleared, stuck reset within bound |
| `scsi::wire` LUN, response | T3 | Kani: the single-level LUN is accepted exactly for `lun <= 0x3fff` and decodes back; `CmdResp` and the response code round-trip; sense clamped to `SENSE_SIZE` (`scsi_lun_and_response_roundtrip`); proptests over every codec |
| `gpu::wire` header, `Rect::fits` | T3 | Kani: control header and response type round trips, ok/err disjoint, `fits` overflow-free and sound (`gpu_header_and_rect`); proptests over every command body |
| `console` queue numbering | T3 | Kani: `rx_queue_index`/`tx_queue_index`/`queue_port` a bijection onto the non-control queues for every port that fits (`console_queue_numbering`) |
| `balloon::wire` target, PFNs | T3 | Kani: `towards_target` lands on the target rounded up to a guest page for page shifts 12..16; `set_page_pfns` consecutive from `page_to_balloon_pfn` (`balloon_target_and_pfns`) |
| `rng::received`, `input::wire` | T3 | Kani: the clamp is `min(used, buf)`; event round trip; bitmap set/test exact (`rng_clamp_and_input_codecs`) |
| `gpu::{virtio_format, fb_format}` | T3 | Kani: `virtio_gpu_translate_format()`'s table round-trips both ways for every `u32` and every `fb::Format` (`gpu_format_table_roundtrips`); unit tests of `damage` (merged, clipped, transfer offset, flush) and `CmdBuf::edid_block` (checksum through `fb::Edid`) |
| `ring::exec_on`, `IrqHandle`, lifecycle events | T2 | every synchronous helper runs through `exec_on` in the scenario tests (timeouts as `Event::Waited`, broken queue, foreign tokens); `take_irq` read-to-clear on PCI and status/ack on virtio-mmio; `on_irq` fails the controller on `NEEDS_RESET`; a stuck reset is asserted through `sim.events()` |
| `SplitQueue::state`/`from_parts`, `PackedQueue::state`/`from_parts` | T1 | unit tests: a queue taken apart with chains in flight (`into_buffers` + `state`) and rebuilt completes them; a short buffer is refused |
| Control futures `Send` | T0 | `tests/futures.rs`: `hw::testing::assert_send` on ten control futures over `NopHal`, `HostDma` and `hw::testing::ZeroMmio` |
| virtio-mmio transport | T2 | Scenario tests (8): probe reads only, `Config::for_mmio`, bad magic/version/device id/all-ones rejected; version 1 (`GuestPageSize`, `QueueNum`/`QueueAlign`/`QueuePFN`, wrong layout refused, PFN 0 on deactivate) and version 2 (64-bit addresses, `QueueReady`) register order by trace; blk round trips on both, 32-bit accesses only (`mmio_bad_width` 0); vanish; config generation storm; proptest of random I/O over either version |
| virtio-scsi | T2 | Scenario tests (10, the disk is `halos-scsi-model`'s target): probe defaults and zero fallbacks, `configure` order, INQUIRY, READ CAPACITY (10)/(16), WRITE/READ (10)/(16) round trips, SYNCHRONIZE CACHE, `CHECK CONDITION` with sense for LBA out of range, bad opcode, `DATA PROTECT`, REQUEST SENSE, wrong LUN, bad target, transport failure, oversized CDB, TMF and AN, events held until a buffer is posted, two request queues; proptest of random READ/WRITE against a shadow disk |
| virtio-console | T2 | Scenario tests (13): multiport and single-port probe, the full control handshake, host open/close and `RESIZE`, control messages queued without buffers, port input, `write`/`write_sync`, emergency write (and its refusal), dropped-kick timeouts, broken queue, vanish, lying lengths clamped; proptest of in-order port input |
| virtio-rng | T2 | Scenario tests (10): `read` with exactly one notify, short and lying lengths clamped, dropped kick times out, bad used id breaks the queue, vanish, legacy transport; proptest of the clamp end to end |
| virtio-input | T2 | Scenario tests (14): keyboard and tablet probe (name, serial, ids incl. fallback, props, bitmaps, `abs_info`, MT slots, negative minima), 200 events in order with re-posting, events waiting for buffers, LED status, bad buffer lengths, lying length, bad id, vanish, `VERSION_1` refused on mmio v1; proptest of event streams |
| virtio-gpu | T2 | Scenario tests (9): probe with/without EDID, `GET_DISPLAY_INFO`, `GET_EDID` (checksum), create/attach/scanout/transfer/flush with the model's framebuffer compared byte for byte, fences, cursor update/move, error responses through `check_response`, display event and `events_clear`; proptest that a random transfer rectangle copies exactly that rectangle |
| virtio-balloon | T2 | Scenario tests (12): probe and page-shift validation, config interrupt on target change, Linux-style fill/leak to 600 then 100 pages in arrays of at most 256, 64 KiB guest pages, `tell_host` validation, the statistics conversation, no-`STATS_VQ` variant, dropped kick, broken queue, vanish, config storm, legacy transport; proptest that any target sequence converges with driver, `actual` and host PFN set agreeing |
| Memory ordering | T2 | `probe::audit::fences` and `probe::audit::sync` find nothing over: every class's bring-up and main scenario on the modern transport (blk split and packed I/O, net traffic with mergeable receive and the control queue, console handshake and ports, input events and LED status, gpu 2D pipeline and cursor, scsi commands/TMF/AN/events, rng reads, balloon inflate/deflate/statistics), both ring formats with and without indirect descriptors and `EVENT_IDX` under the interrupt-suppression calls (`ring_data_paths_pass_the_fence_and_sync_audits`), and bring-up plus blk I/O on legacy PCI and virtio-mmio 1 and 2 (`tests/transports.rs`). The map for the modern transport is its four `regs!` maps placed at the model's capability offsets. Found: queue memory (zeroed by `SplitQueue::new`/`PackedQueue::new`/`reset`) was handed to the device by `setup_queue` with no `Fence::DmaWrite`; it now takes a `Barrier` and fences first |
| Surprise removal | T2 | `tests/transports.rs`: `probe::Faulty` with `GoneAfter { accesses: k }` for every `k` over attach, reset, negotiation, `FEATURES_OK`, the class's probe, queue setup, `DRIVER_OK` and a configuration read, for every class on modern PCI and virtio-mmio 1/2 and the transitional classes on legacy PCI, and over blk I/O on all four transports: always `Gone`. Found and fixed: `add_status`, `negotiate`, `features_ok`, `queue_max_size`, `setup_queue`, `notifier` and `read_config` turned all-ones reads into garbage features, `Invalid` errors or `Ok` with all-ones configuration; `MmioInfo::is_gone` only looked at the magic. A request in flight times out (the queue has no register to read); `Controller::gone_or` says why |
| Whole stack | T2+ | `virtio_wasm_demo` under `wasmtime` (blk write/read, net loopback); `boot-qemu` on aarch64 against QEMU 11: `virtio-blk-pci` (split, and `packed=on` through a packed queue) and `virtio-net-pci` (write/flush/read/compare, ARP for the user-net gateway); over virtio-mmio version 1 (QEMU default; version 2 also passes with `-global virtio-mmio.force-legacy=false`) `virtio-rng-device` (entropy) and `virtio-blk-device` (round trip, `GET_ID`); `virtio-rng-pci`; `virtio-serial-pci` + `virtconsole` (handshake, emergency and port writes reach the chardev); `virtio-scsi-pci` + `scsi-hd` (UNIT ATTENTION cleared, INQUIRY, READ CAPACITY, write/read/compare, out-of-range sense); `virtio-keyboard-pci`/`virtio-tablet-pci` (probe, bitmaps, `ABS_X` range, LED status); `virtio-balloon-pci` (inflate/deflate 4 pages, `actual`, stats); `virtio-gpu-pci` (display info, EDID, resource/backing/scanout/transfer/flush under a fence) |

`scripts/kani.sh -p halos-virtio` runs the 17 harnesses (16 before cohesion pass 4, plus the gpu format table). `miri test -p halos-virtio --lib` runs the
unit tests and proptests (8 cases each under Miri) clean. The `no_std`,
no-`unsafe`, no-allocation claim is checked by the `wasm32-unknown-unknown`
and `x86_64-unknown-none` builds in `scripts/check.sh`.

## Performance

`cargo bench -p halos-virtio` (criterion, `NopHal`,
x86_64, 256-entry rings with `EVENT_IDX`, one operation per iteration,
release profile; measured before cohesion pass 4 and not re-run since):

| Benchmark | What it measures | Time |
|-----------|------------------|------|
| `split_add_kick` | two-segment chain: two 16-byte descriptors, avail ring entry, fence, avail index, fence, `avail_event` read, 16-bit notify store | 16.4 ns |
| `split_poll_used` | add + fake used entry + `poll_used`: used index load, fence, 8-byte used element, free-list return, `used_event` store | 16.3 ns |
| `split_poll_empty` | `poll_used` with nothing used: one 16-bit load and a compare | 1.86 ns |
| `packed_add_kick` | two-segment chain: two descriptors (head flags last), fence, device event read, notify store | 12.9 ns |
| `packed_poll_used` | add + fake used descriptor + `poll_used`: flags load, fence, id/len read, free-list return, `off_wrap` store | 11.9 ns |
| `packed_poll_empty` | `poll_used` with nothing used: one 16-bit flags load and a compare | 2.24 ns |
| `net_tx_hdr_segments` | `tx_header(Csum)` encode, 12-byte header write, header+payload chain, split add | 23.7 ns |
| `blk_request_build` | `ReqBuf::stage` (16-byte header + status), `Request::chain` for a two-segment write | 3.67 ns |
| `blk_submit_kick` | `blk::submit` of a one-segment read (stage, chain, add) + kick | 18.4 ns |
| `scsi_read10_submit_kick` | `scsi::Command::read10` + `scsi::submit` (51-byte request staged, `[req][resp][data]` chain, add) + kick | 22.0 ns* |
| `gpu_flush_submit_kick` | `RESOURCE_FLUSH` encode + `gpu::submit` (header + body staged, `[cmd][resp]` chain, add) + kick | 23.4 ns* |

\* Measured on 2026-12-10 with the machine under heavy load (load average 18-29 from parallel builds), when the rows above re-measured 10-40% slower than listed (`split_add_kick` 20-27 ns, `blk_submit_kick` 20.2 ns); read them as upper bounds. The `NotifyMode` match added for virtio-mmio (16-bit, 32-bit index, or 32-bit data store) is one more arm on a `Copy` enum in `NotifyReg::notify`.

Control futures (`size_of_val`, x86_64, `tests/futures.rs -- --nocapture`;
the staging arrays are scoped before the first await so they are not part
of the future):

| Future | Bytes |
|--------|-------|
| `Controller::reset` | 264 |
| `Controller::reset_queue` | 288 |
| `ring::exec_on` | 296 |
| `blk::exec` | 368 |
| `net::ctrl::exec` | 360 |
| `scsi::exec` | 368 |
| `gpu::exec` | 376 |
| `rng::read` | 360 |
| `console::control::send` | 352 |
| `balloon::tell_host` | 360 |

Counts: 199 tests (197 in `halos-virtio`, 2 in the model; 193 before cohesion pass 4) and 17 Kani
harnesses; no doctests.

`scripts/asm-check.sh` asserts the `halos-hw` primitives underneath compile to
single memory instructions; `benches/datapath.rs::probe_split_add_kick` is the
`#[inline(never)]` entry a reader can inspect with `cargo asm`.

## Trusty IPC

The [Trusty reference drivers](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/trusty/drivers/trusty)
use a firmware resource table. Supply a `trusty::Trusty` instance and one
physical page to `tipc::Controller`. After `load`, iterate `devices()`,
allocate the two rings and one page-aligned message buffer per active slot.
Bind selected devices before calling `start`. Each instance owns its RX
and TX queues and routes inbound frames to a fixed pool of channels. Use
`session`, `wait_online`, `allocate` and `connect` to obtain an `ipc::Packet`
port. For attachments use `try_send` and `try_recv` on the session and
retain grants until `take_release` returns them. Call `pump` on secure
notifications and `flush` before sleeping. Complete any deferred kick,
stop the controller, release each device, then release the resource table.

The host supplies coherent memory and owns the firmware conduit. A stalled
consumer holds its message pages until receive or close, so service each
channel to keep RX space available. The implementation covers TIPC devices
with two split queues, with one shared object per descriptor. Other resource
types are skipped.

`tests/tipc.rs` runs the secure monitor and split-ring models together
including the GSA hardware manager, address compatibility, multiple
devices, attachment release, backpressure, cancellation and all 88
removal boundaries. The table extent and allocation calculations have
property tests and Kani harnesses. Control futures measure 528 bytes for
load and 520 each for start and stop on x86-64 with `NopHal`.
`virtio_tipc_wasm_demo` runs a channel exchange under WASI.
The secure endpoint is simulated. Hardware validation is outstanding.

## Integrating

```text
cfg    = Config::for_pci(PciKey::read_from(&pci_config))?       // None: not a function virtio_pci binds
layout = pci::cap::discover(&pci_config)?                        // Ok(None): legacy device, use Legacy::new(bar0, msix)
xport  = Modern::map(&layout, |cap| map BAR cap.bar at cap.offset for cap.length)?
ctrl   = Controller::new(xport, cfg)?;  ctrl.reset(hal).await?
ctrl.negotiate(hal, net::wanted(ctrl.kind()))?;  net::validate(&mut ctrl)?;  ctrl.features_ok(hal)?
dev    = NetDevice::identify(&ctrl)?                              // or BlkDevice::identify(&ctrl, ring_size)?
vq     = SplitQueue::<D, M, Token, N>::new(size, ring_mem, MODERN_ALIGN, ctrl.notifier(i)?, QueueOptions::from_features(ctrl.features()))?
ctrl.setup_queue(hal, i, size, &vq.addrs())?;  ctrl.set_queue_vector(i, Some(v))?;  ctrl.enable_queue(i);  ctrl.driver_ok(hal)?
irq    = ctrl.irq_handle()                                        // INTx: let i = irq.take_irq(); ctrl.on_irq(hal, i)?
data path:  vq.add(hal, &out, &inp, token)?;  vq.kick(hal);  while let Some(u) = vq.poll_used(hal) { .. }
interrupt:  if vq.on_interrupt() { drain; while !vq.enable_callbacks(hal) { drain } }
net rx:     Reassembler::used(token, len, || NetHdr::decode(&DmaBytes(&buf), hdr_len))  ->  Packet / Partial / Dropped
net tx:     write tx_header(offload).encode() into a header buffer; net::tx::transmit(&mut vq, hal, hdr_seg, payload, token)
net ctrl:   net::ctrl::exec(hal, &mut cvq, &mut buf, &Command::new(class, cmd, payload), token, ctrl.timeouts()).await
blk:        blk::submit(&mut vq, hal, &Transfer::new(Request::Out { sector }, &data), &area, &mut hdr_buf, token, &mut scratch)?
config irq: dev.config_changed(&ctrl)?  (LinkEvent: changed / up / announce)
sync cmd:   vq.add(hal, ..)?;  ring::exec_on(hal, &mut vq, token, Wait::Request, ctrl.timeouts().request).await?
```

* `Config::for_pci(PciKey)` applies `vp_modern_probe()`'s id arithmetic (so a
  transitional device's type comes from the subsystem id) and
  `Timeouts::LINUX`; `transport_features` is where a caller refuses
  `RING_PACKED` when its queues are split (the queue constructors refuse the
  other way round).
* Ring memory: `SplitLayout::size(size, align)` bytes, `align`-aligned
  (`MODERN_ALIGN` = 64 for modern, `LEGACY_ALIGN` = 4096 for legacy, whose
  transport also checks the `vring_init` layout); `PackedLayout::size(size)`
  bytes, 16-byte aligned. Indirect pools: `IndirectPool::size(size, max_sg)`
  bytes, 16-byte aligned.
* Polled queues: `QueueOptions::from_features(f).polled()` starts with
  interrupts suppressed, as Linux does for a queue without a callback.
* The device may lie in `Used::len`; a consumer clamps it to what it posted
  (the virtio-net reassembler's caller does, `blk::exec` returns it).
* With `EVENT_IDX` a notification that the device drops is not retried by a
  later bare `kick` (Linux has no such kick either; MMIO stores do not get
  lost). The recovery for a stuck queue is `Controller::reset`.
* Timeouts: Linux bounds none of virtio's waits (`vp_reset()` and
  `vp_modern_set_queue_reset()` loop with `msleep(1)`, the control queue
  spins); `Timeouts::LINUX` keeps Linux's poll intervals and adds bounds
  (reset 1 s, queue reset 1 s, control command 1 s, request 30 s =
  `BLK_DEFAULT_SG_TIMEOUT`), documented on each field.

## Known gaps

* `VIRTIO_F_IN_ORDER` (Linux's `*_in_order` ring variants) is not
  implemented and is refused in negotiation; `VIRTIO_F_SR_IOV`,
  `VIRTIO_F_NOTIF_CONFIG_DATA` and `VIRTIO_F_ADMIN_VQ` (admin virtqueue,
  device parts, legacy I/O emulation commands) likewise.
* Features above bit 63 (`VIRTIO_NET_F_*_UDP_TUNNEL_GSO*`, Linux's 128-bit
  feature arrays) are not represented; the feature select loop reads two
  dwords.
* virtio-net: RSS, hash report, notification coalescing, device statistics,
  standby/failover, XDP, the EWMA for mergeable buffer sizing (the caller
  passes an average or the minimum), `VIRTIO_NET_F_GUEST_HDRLEN`. The header
  is always its own segment (`can_push` = false).
* virtio-blk: zoned commands (`VIRTIO_BLK_F_ZONED`), SCSI passthrough; secure
  erase is encoded but, as in `virtblk_add_req()`, its ranges go as an
  in-buffer (`type & VIRTIO_BLK_T_OUT` is false for 14).
* Shared memory regions on PCI (`VIRTIO_PCI_CAP_SHARED_MEMORY_CFG`; the
  virtio-mmio `SHMSel` registers are read by `MmioTransport::shm_region`,
  nothing uses them); the `PCI_CFG` window is discovered but not used for
  access. virtio-mmio discovery (device tree, ACPI `LNRO0005`, the
  command line) is the caller's; the interrupt line is too.
* virtio-scsi: T10 protection information (`VIRTIO_SCSI_F_T10_PI`, which
  Linux asks for), bidirectional requests (`INOUT`, which Linux never
  issues), hotplug acted on (events are decoded; rescanning is the
  caller's), the SCSI error-handling policy (`scsi_check_sense`).
* virtio-gpu: 3D (virgl), blob resources, capsets, contexts, resource
  UUIDs, `VIRTIO_GPU_F_CONTEXT_INIT`; only 2D.
* virtio-balloon: free page hinting and reporting, page poisoning
  (`PAGE_POISON` is not offered), the OOM notifier's deflate is the
  caller's decision (`DEFLATE_ON_OOM` is only negotiated).
* virtio-console: port hot-unplug (`PORT_REMOVE`) is decoded; tearing down
  the port's queues is the caller's.
* virtio-input: the status queue carries what the caller sends (LEDs);
  force feedback is not implemented.
* The model has no virtio-mmio version 3 (probe accepts it; the tests
  check only identification).
* MSI-X table programming is the caller's (PCI capability, not virtio); the
  crate only writes virtio's vector registers.
* `Controller::reset` on the legacy transport does one read-back as Linux
  does; it cannot detect a device that ignores the write.
