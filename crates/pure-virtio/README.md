# pure-virtio

A pure, verified, `no_std` virtio stack: the PCI transport (modern and
legacy), split and packed virtqueues, and the virtio-net and virtio-blk
device types. It is the hardware knowledge of Linux `drivers/virtio/`,
`drivers/net/virtio_net.c` and `drivers/block/virtio_blk.c` (register
layouts, the status handshake, feature policy, ring index arithmetic and
event suppression, header formats, every decision) expressed as state
machines over plain data, with every effect on the world behind a trait the
caller implements. No allocation, no locks, no atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the virtio model under `wasmtime`
(`crates/pure-virtio-model/examples/virtio_wasm_demo.rs`) and QEMU's
`virtio-blk-pci` (split and packed rings) and `virtio-net-pci` on bare-metal
aarch64 (`crates/boot-qemu`, scenarios `virtio_blk_roundtrip`,
`virtio_blk_packed_roundtrip`, `virtio_net_arp_roundtrip`).

## Scope

| Implemented | Where |
|-------------|-------|
| Modern PCI transport: vendor capability discovery over a caller `PciConfig` (`VIRTIO_PCI_CAP_COMMON/NOTIFY/ISR/DEVICE/PCI_CFG`, `vp_modern_map_capability()`'s length and alignment checks), `struct virtio_pci_common_cfg` as `Reg` consts, `DeviceStatus`/`Isr` as `bitfield!` types, 64-bit features through the select registers, queue select/size/enable/addresses/notify offset × multiplier, MSI-X queue and config vectors with read-back, config generation, `queue_reset` | `pci/cap.rs`, `pci/modern.rs`, `pci/mod.rs` |
| Legacy PCI transport: the I/O register block, 32-bit features, 4 KiB-aligned PFN queue addresses with the `vring_init` layout check, 16-bit device-fixed queue size, MSI-X registers, device config at 20/24, bytewise config access | `pci/legacy.rs` |
| One `Transport` trait over both; `Controller` lifecycle: `new` (reads only), `reset` (status 0, wait for 0, `ACKNOWLEDGE`), `negotiate` (`DRIVER`, `virtio_dev_probe()`'s feature arithmetic, `VERSION_1` required on modern, 32-bit truncation on legacy), `refine_features` (the `validate()` hook), `features_ok` (`FEATURES_OK` read-back, `ACCESS_PLATFORM` platform policy), `setup_queue`, `set_queue_vector`/`set_config_vector` (`VectorRejected` on `NO_VECTOR`), `enable_queue`, `driver_ok`, `fail`, `isr`, generation-stable `read_config`, `reset_queue` (`VIRTIO_F_RING_RESET`) | `ctrl.rs` |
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
src/pci/          mod.rs: Transport trait, DeviceStatus, Isr; cap.rs: capability discovery; modern.rs; legacy.rs
src/ring/         mod.rs: Virtqueue trait, NotifyReg, QueueOptions, need_event; split.rs; packed.rs; wire.rs; layout.rs
src/net/          mod.rs: NetDevice, NetFeatures, validate; wire.rs; rx.rs (Reassembler, sizing); tx.rs; ctrl.rs
src/blk/          mod.rs: BlkDevice, Limits, Request, Transfer, submit, exec; wire.rs
src/ctrl.rs       Controller, Config, Timeouts, State (async control path over any Transport)
src/features.rs   Features (pure_hw::flags!), negotiate()
src/quirks.rs     identify() (the id table), Quirks, DeviceType
src/error.rs      Error, Wait, Invalid, Unsupported
src/proofs.rs     Kani harnesses (cfg(kani))
tests/            scenario tests against pure-virtio-model through pure-sim
benches/          criterion data-path benchmark against pure_hw::NopHal + ArrayMmio + HostDma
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
  ring type the negotiation did not pick (`Unsupported::RingType`).
* Indirect tables come from a caller pool with one table per head/id, so a
  chain's table is found by its id and needs no allocation.
* Buffers and payload are the caller's: posted as `pure_hw::Segment`s with a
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
once, at discovery, through the caller's `pure_hw::PciConfig`.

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
| `pure_hw::PciConfig` narrow defaults | T3 | Kani (`pure-hw`): 8/16-bit RMW defaults touch exactly their bytes (`pci_config_narrow_defaults`) |
| `SplitQueue`, `PackedQueue` | T2 | Scenario tests against the model's device side: wrap many times in order, indirect tables, 3-descriptor chains across the packed wrap boundary, kick suppression under the device's `Notify`/`Poll`/`Batch(n)` policies (kick count equals what the event index demands), interrupt suppression (`disable_callbacks`, `enable_callbacks`, `enable_callbacks_delayed`, `on_interrupt`), `NOTIFICATION_DATA` stores, `ORDER_PLATFORM` fences, reset; unit tests over `HostDma` for every `virtio_ring.c` path |
| Rings under random interleavings | T1 | proptests: random add/kick/tick/poll/disable/enable sequences on 4..16-slot split and packed rings, with `EVENT_IDX` and `Batch(1..4)` devices and without `EVENT_IDX` (flags only, indirect or not): no chain lost or duplicated, order kept, free count restored |
| `Controller` bring-up, both transports | T2 | Scenario tests: attach writes nothing, the status write sequence `0,1,3,0xb,0xf`, transport feature policy (refusing `RING_PACKED`, `VERSION_1` required, `ACCESS_PLATFORM_REQUIRED`), `FEATURES_OK` refused, `refine_features`, `virtnet_validate` (MTU < 68, control-queue dependencies), queue setup rules (index, size, enabled, lifecycle), MSI-X vectors and `NO_VECTOR` rejection, ISR vs vectors, config change with generation, `ConfigUnstable` under a storm, queue reset, legacy bring-up with the `vring_init` layout check and a request through `QUEUE_NOTIFY`, gone device, stuck reset within `Timeouts::reset`, `NEEDS_RESET` |
| virtio-net | T2 | Scenario tests: probe policy (mergeable/big/small, legacy 10-byte header, no `CTRL_VQ` → one pair), transmit with header, mergeable receive in one buffer and across 36 buffers, too-many-buffers drop and discard, small and big modes, every control command with the model's state checked, control command timeout, two queue pairs with per-queue vectors, link down/up and announce with `ANNOUNCE_ACK`, loopback |
| virtio-blk | T2 | Scenario tests: `virtblk_read_limits` values, write/flush/read round trips with multi-segment chains, `GET_ID`, `DISCARD`, `WRITE_ZEROES` (unmap), out-of-range and read-only `IOERR`, `UNSUPP`, forced I/O error, request timeout, broken queue, two queues on vectors 1 and 2, a packed-ring round trip |
| Random I/O vs shadow | T1 | proptests: random writes/reads/flushes against a shadow disk on split and packed rings; random frame sizes through a loopback device with random mergeable buffer sizes, `num_buffers` checked |
| Fault handling | T2 | Used entry with an id out of range or not a head (queue broken, refused adds, recovery by reset), `len` lie passed through, dropped kick (lost for good under `EVENT_IDX`, recovery by reset), config change storm, `NEEDS_RESET`, device vanishing, `FEATURES_OK` refused then cleared, stuck reset within bound |
| Whole stack | T2+ | `virtio_wasm_demo` under `wasmtime` (blk write/read, net loopback); `boot-qemu` on aarch64 against QEMU 11's `virtio-blk-pci` (split, and `packed=on` through a packed queue) and `virtio-net-pci`: write/flush/read/compare, ARP for the user-net gateway and its reply |

`scripts/kani.sh -p pure-virtio` runs the 11 harnesses (`scripts/kani.sh -p
pure-hw` the 11 there, one new). `miri test -p pure-virtio --lib` runs the
unit tests and proptests (8 cases each under Miri) clean. The `no_std`,
no-`unsafe`, no-allocation claim is checked by the `wasm32-unknown-unknown`
and `x86_64-unknown-none` builds in `scripts/check.sh`.

## Performance

`cargo bench -p pure-virtio` (criterion, `NopHal<ArrayMmio, HostDma<Vec<u8>>>`,
x86_64, 256-entry rings with `EVENT_IDX`, one operation per iteration,
release profile):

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

`scripts/asm-check.sh` asserts the `pure-hw` primitives underneath compile to
single memory instructions; `benches/datapath.rs::probe_split_add_kick` is the
`#[inline(never)]` entry a reader can inspect with `cargo asm`.

## Integrating

```text
cfg    = Config::for_pci_config(&pci_config)?                    // or Config::for_pci(id, subsystem_device, revision)
layout = pci::cap::discover(&pci_config)?                        // Ok(None): legacy device, use Legacy::new(bar0, msix)
xport  = Modern::map(&layout, |cap| map BAR cap.bar at cap.offset for cap.length)?
ctrl   = Controller::new(xport, cfg)?;  ctrl.reset(hal).await?
ctrl.negotiate(net::wanted(ctrl.kind()))?;  net::validate(&mut ctrl)?;  ctrl.features_ok()?
dev    = NetDevice::probe(&ctrl)?                                 // or BlkDevice::probe(&ctrl, ring_size)?
vq     = SplitQueue::<D, M, Token, N>::new(size, ring_mem, MODERN_ALIGN, ctrl.notifier(i)?, QueueOptions::from_features(ctrl.features()))?
ctrl.setup_queue(i, size, &vq.addrs())?;  ctrl.set_queue_vector(i, Some(v))?;  ctrl.enable_queue(i);  ctrl.driver_ok()?
data path:  vq.add(hal, &out, &inp, token)?;  vq.kick(hal);  while let Some(u) = vq.poll_used(hal) { .. }
interrupt:  if vq.on_interrupt() { drain; while !vq.enable_callbacks(hal) { drain } }
net rx:     Reassembler::used(token, len, || NetHdr::decode(&DmaBytes(&buf), hdr_len))  ->  Packet / Partial / Dropped
net tx:     write tx_header(offload).encode() into a header buffer; net::tx::transmit(&mut vq, hal, hdr_seg, payload, token)
net ctrl:   net::ctrl::exec(hal, &mut cvq, &mut buf, &Command::new(class, cmd, payload), token, ctrl.timeouts()).await
blk:        blk::submit(&mut vq, hal, &Transfer::new(Request::Out { sector }, &data), &area, &mut hdr_buf, token, &mut scratch)?
config irq: dev.config_changed(&ctrl)?  (LinkEvent: changed / up / announce)
```

* `Config::for_pci` applies `vp_modern_probe()`'s id arithmetic (so a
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
* virtio-mmio and other transports; shared memory regions
  (`VIRTIO_PCI_CAP_SHARED_MEMORY_CFG`); the `PCI_CFG` window is discovered
  but not used for access.
* MSI-X table programming is the caller's (PCI capability, not virtio); the
  crate only writes virtio's vector registers.
* `Controller::reset` on the legacy transport does one read-back as Linux
  does; it cannot detect a device that ignores the write.
