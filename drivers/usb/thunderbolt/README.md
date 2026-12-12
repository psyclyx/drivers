# pure-thunderbolt

A pure, verified, `no_std` Thunderbolt / USB4 host: the hardware
knowledge of Linux `drivers/thunderbolt` (the Native Host Interface and
its DMA rings, the control channel to routers, router and adapter
configuration space, USB4 router operations, paths and PCIe/USB3 tunnels,
and the software connection manager that enumerates routers and follows
hot plug) as plain values with every effect behind a trait the caller
implements. No allocation, no locks, no atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the model host under `wasmtime`
(`model/examples/thunderbolt_wasm_demo.rs`: a chain of two docks found by
their plug events, tunnelled, approved and unplugged). QEMU has no
Thunderbolt or USB4 device: the crate is model-only (roadmap "M").

## Scope

| Implemented | Where |
|-------------|-------|
| `nhi_regs.h` as a `hw::regs!` map (`NHI`): per-hop ring blocks and options, notify/interrupt/clear bit arrays (`unordered`), throttling, vector allocation, `REG_CAPS`, `REG_DMA_MISC`, `REG_RESET`, the mailbox and firmware status, with `bitfield!` types; the ICL vendor-specific configuration registers | `regs.rs` |
| CRC-32C (`tb_crc()`), route strings (`tb_route()`, `tb_port_at()`, `tb_downstream_route()`, `tb_route_length()`, `tb_switch_is_reachable()`), every control packet of `tb_msgs.h` the software CM uses (header, address, read/write, error, event, notification ack, plug ack, reset), frame encode/decode (`tb_ctl_tx()`, `tb_ctl_rx_callback()`), `tb_async_error()`, answer matching (`tb_cfg_match()`, `parse_header()`, `check_config_address()`) | `wire/{crc,route,ctl}.rs` |
| `struct ring_desc` and the `RING_DESC_*` flags | `wire/desc.rs` |
| `tb_regs.h`: router header and `ROUTER_CS_3/5/6/26`, adapter header and `ADP_CS_4/5`, adapter types and states, capability headers and the router capability walk step (`tb_switch_next_cap()`), lane (`LANE_ADP_CS_1`), USB4 port (`PORT_CS_18/19`), PCIe and USB3 adapter registers, `struct tb_regs_hop`, dual-link pairing (`tb_switch_default_link_ports()`) | `wire/config.rs` |
| USB4 router opcodes, the buffer allocation parameters and their validation (`usb4_switch_credits_init()`), `tb_available_credits()`, `tb_pci_init_credits()`, `tb_usb3_init_credits()`, the USB3 bandwidth units and scale (`usb3_bw_to_mbps()`, `mbps_to_usb3_bw()`), `usb4_usb3_port_max_link_rate()` | `wire/usb4.rs` |
| `Ring`: one hop's TX or RX ring over a `hw::DescRing` of 16-byte descriptors (`ring_write_descriptors()`, `__ring_notify()`, `tb_ring_poll()`, `tb_ring_poll_pending()`), `state()`/`from_parts()`; the interrupt index, vector-allocation slot and throttling arithmetic | `ring.rs` |
| `Controller`: `nhi_probe()` (`REG_CAPS`), `icl_nhi_resume()`/`icl_nhi_shutdown()` through `PciConfig` (force power, `FW_READY`, LTR), `nhi_reset()`, `nhi_disable_interrupts()`, `tb_ring_start()`/`tb_ring_stop()` with `ring_interrupt_active()` (auto-clear policy, vector, throttling, enable), poll-mode masking, `nhi_mailbox_cmd()`/`nhi_mailbox_mode()`, `nhi_shutdown()`; `IrqHandle::take_irq()` (`nhi_interrupt_work()`) and `take_ring_irq()` (`ring_clear_msix()`); `Config::for_pci` | `ctrl.rs` |
| `nhi_ids[]` (Light/Cactus Ridge on Apple's subsystem, Falcon Ridge by class, 32 Intel ids with their ops, any USB4-class function) and `nhi_pci_check_quirks()` as `hw::flags!` | `quirks.rs` |
| `Ctl`: `tb_ctl_alloc()`/`start()`/`stop()`, sync `submit`/`poll` (plug events and the notifications Linux acknowledges are acknowledged in `poll`), `tb_cfg_read()`/`tb_cfg_write()` with `TB_CTL_RETRIES` and the sequence numbers, `tb_cfg_get_upstream_port()`, `tb_cfg_reset()`, the event queue | `ctl.rs` |
| Routers and adapters as data, `tb_next_port_on_path()`, HopID allocation (`tb_port_alloc_hopid()`), `usb4_port_index()` | `topology.rs` |
| `tb_path_alloc()`, `tb_path_activate()`, `tb_path_deactivate()`, `__tb_path_deactivate_hop()` | `path.rs` |
| PCIe and USB3 tunnels: allocation with credits, `pre_activate` (LTSSM Detect; USB3 bandwidth allocation with the CM request handshake), activation and teardown (`tb_tunnel_activate()`, `tb_tunnel_deactivate()`), adapter enables, extended encapsulation (USB4 v2, Gen 4) | `tunnel.rs` |
| `Domain`: `tb_start()` (host router allocation, `tb_switch_configure()`, `tb_switch_add()`, `tb_switch_reset()` of a USB4 v1 host after a host reset, or the full scan), `tb_handle_hotplug()`, `tb_scan_port()` (unlock, `tb_switch_alloc()`, capability walk, `usb4_switch_setup()`, buffer allocation, `tb_init_port()`, link speed/width/bonded, hot plug enable, `tb_switch_configure_link()`, `usb4_switch_configuration_valid()`, `tb_tunnel_usb3()`, scan below), unplug (`tb_sw_set_unplugged()`, `tb_free_invalid_tunnels()`), `tb_tunnel_pci()`/`tb_disconnect_pci()` as `authorize`/`deauthorize`, `tb_stop()`, router operations (`usb4_native_switch_op()`), a rescan after lost events | `cm.rs` |
| `hw::errors!` vocabulary | `error.rs` |

### Linux files covered

* `drivers/thunderbolt/nhi.c`, `nhi.h`, `nhi_regs.h`, `pci.c`: the NHI, rings, interrupts, reset, mailbox, the ICL ops, the PCI table and quirks.
* `drivers/thunderbolt/ctl.c`, `ctl.h`, `tb_msgs.h` (the non-ICM part), `include/linux/thunderbolt.h` (`TB_FRAME_SIZE`, `RING_DESC_*`, `RING_FLAG_*`, `tb_cfg_pkg_type`).
* `drivers/thunderbolt/tb_regs.h`, `cap.c`.
* `drivers/thunderbolt/switch.c`: `tb_port_state`, `tb_wait_for_port`, `tb_port_unlock`, `tb_init_port`, HopID allocation, `tb_next_port_on_path`, `tb_switch_reset_host`, `tb_switch_wait_for_bit`, `tb_plug_events_active`, `tb_switch_alloc`, `tb_switch_configure`, `tb_switch_default_link_ports`, link attributes, `tb_switch_configure_link`, `tb_switch_add` (minus NVM/DROM/device model), `tb_*_port_enable`.
* `drivers/thunderbolt/usb4.c`: `usb4_native_switch_op`, `usb4_switch_setup`, `usb4_switch_configuration_valid`, `usb4_switch_credits_init`, `usb4_port_index`, `usb4_switch_map_{pcie,usb3}_down`, `usb4_port_{unlock,hotplug_enable,reset,configure}`, the USB3 bandwidth functions, `usb4_pci_port_*`.
* `drivers/thunderbolt/path.c`, `tunnel.c` (PCIe and USB3), `tb.c` (`tb_start`, `tb_stop`, `tb_scan_switch`, `tb_scan_port`, `tb_handle_hotplug`, `tb_handle_event`, `tb_handle_notification`, `tb_tunnel_pci`, `tb_disconnect_pci`, `tb_tunnel_usb3`, `tb_create_usb3_tunnels`, `tb_free_invalid_tunnels`, `tb_find_pcie_down`).

Deviations from Linux, each deliberate:

* Every wait polls (Linux sleeps on its RX ring interrupt for answers):
  the bound is Linux's, the poll interval a latency bound a caller with
  interrupts shortens by waking the future.
* While waiting for an answer the channel reads `REG_CAPS` every 10 ms
  ([`Timeouts::fatal_check`]): a vanished NHI produces no completions, so
  without it removal would look like a timeout. Linux only times out.
* Plug events and notifications read while a request waits are queued
  (16 deep); an overflow is counted and `Domain::process` rescans every
  lane adapter's link instead (Linux never drops: its work items
  allocate).
* The router capability list is walked once for all four capabilities
  `tb_switch_alloc()` looks up (Linux walks it four times), adapter
  capability lists read each header once (Linux twice), and both walks
  stop after 64 steps.
* `usb4_switch_credits_init()` runs before the adapters are read, as in
  Linux, so its validation sees no adapters; kept.
* `tb_available_credits()` divides a negative count into a `size_t`
  when the usable credits do not cover the USB3/PCIe/DMA reservation; the
  result here is 0 credits (no PCIe tunnel), not the wrapped value.
* A USB3 tunnel from the host router allocates 90 % of the slower USB3
  adapter's link rate, Linux's cap; Linux's `tb_available_bandwidth()`
  accounting against DP tunnels and the link's own bandwidth is not
  implemented (there are no DP tunnels here).
* PCIe tunnels are created on `authorize` (Linux's `approve_switch`, from
  user space with security level "user"); the caller is the policy.
* `tb_dp_port_enable(false)` during the host reset clears `VE`/`AE` in
  one dword (Linux writes two).

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, concurrency, waiting, Lifecycle, kernel wiring
src/regs.rs       hw::regs! map NHI, bitfields, the ICL VSEC offsets
src/wire/         crc, route, ctl (packets, encode/decode, Expect), desc, config (tb_regs.h), usb4
src/ring.rs       Ring (DescRing of ring_desc), interrupt/vector/throttle math
src/ctrl.rs       Config/Timeouts/Retries, State (staged!), Detected, RingOptions, Controller, IrqHandle/Irq
src/ctl.rs        Ctl: submit/poll, request/read/write, events
src/topology.rs   Port, Router<P>, Topology<R, P>, path walk, HopIDs
src/path.rs       Path, activate/deactivate
src/tunnel.rs     Tunnel (PCIe, USB3), activate/deactivate, USB3 bandwidth
src/cm.rs         Domain<R, P, T>: start, handle/process, authorize, stop
src/quirks.rs     nhi_ids[], Quirks, Board/Ops
src/error.rs      hw::errors! table
src/proofs.rs     Kani harnesses
model/            pure-thunderbolt-model: ThunderboltModel (sim::Device), ModelConfig, DeviceSpec, Fault, pci_config
```

| Context | Value | Calls |
|---------|-------|-------|
| control | `Controller<M>` (720 bytes), `Ctl<M, D>` (1016 bytes), `Domain<8, 16, 8>` (14728 bytes) | `async` over `H: Sleep + Barrier + Diag`; `Ctl::submit`/`poll`/`pump` sync |
| data | `Ring<M, D>` per hop and direction | `post`/`notify`/`send`/`poll`, sync, `B: Barrier` |
| irq | `IrqHandle<M>` (`Clone`) | `take_irq(&self) -> Irq`, `take_ring_irq` |

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::crc` | T3 | standard and RFC 3720 check values; proptests (table = bitwise, incremental); Kani `crc_table_equals_bitwise`, `crc_is_incremental` |
| `wire::route` | T3 | proptest (down then up for any path of six levels); Kani `route_down_and_up` |
| `wire::ctl` | T3 | Linux layouts pinned; proptests (address round trip, every write packet through a frame and back, a flipped bit fails the checksum, decode total); Kani `address_round_trips`, `header_and_event_packets_round_trip`, `answers_match_like_linux`, `frame_decode_is_total` |
| `wire::desc` | T3 | proptest round trip; Kani `descriptor_round_trips` |
| `wire::config` | T3 | Linux layouts pinned; proptests (hop, router and adapter headers round trip, dual links symmetric); Kani `config_layouts_round_trip`, `switch_caps_terminate`, `dual_links_are_symmetric` |
| `wire::usb4` | T3 | Linux values pinned (credits, units); proptests (USB3 units never lose bandwidth, credits bounded); Kani `buffer_alloc_parse_is_bounded`, `credits_are_bounded`, `usb3_scale_fits` |
| `ring` | T3 | unit test of post/notify/poll/from_parts over `ArrayMmio`/`HostDma`; proptest and Kani `interrupt_index_math` |
| `topology`, `path` | T3 | unit tests of the path walk (two levels, both directions), dual links, HopIDs; proptest and Kani `hopid_allocation_in_range` |
| `quirks`, `Config` | T1 | the table: ICL ops, Falcon Ridge E2E, Apple-only Light Ridge, any USB4-class function, unique ids |
| `Controller`, `Ctl`, `Domain` against the model | T2 | `tests/bringup.rs` (1: host reset, plug event, dock enumerated and configured, USB3 tunnel with 18 Gb/s allocated, PCIe on approval with the hop entries and credits checked), `tests/hotplug.rs` (9: unplug and replug, a daisy chain, the second USB4 port's protocol adapters, deauthorize, notifications, lost events and the rescan, no host reset (scan), a v2 NHI's host reset, events that are ignored), `tests/faults.rs` (12: lost answers and the retry sequence, corrupted answers, error codes (no config space, no such adapter, locked, not connected), malformed answers, unsupported buffer allocation, a router never ready, a link never up, a stuck lock, a path that never drains, a vanished NHI, firmware CM mode, the mailbox), `tests/ctl.rs` (4: submit/poll from a loop with no executor, a full TX ring, ring programming with MSI-X vector and throttling and the interrupt bits, shutdown), `tests/prop.rs` (random plug/unplug/approve sequences: the CM's routers are what is plugged, every router has its USB3 tunnel and approved ones their PCIe tunnel, HopIDs held equal hops in use) |
| audits | T2 | `tests/audit.rs`: `probe::audit::fences` and `probe::audit::sync` clean over the NHI reset, channel start, host router reset, the dock's enumeration and USB3 tunnel, PCIe approval, the unplug with both tunnels torn down, and shutdown (the fence audit found ring stop zeroing descriptors after the last fence; stop now rewinds indices only); surprise removal at every register access of the bring-up through approval ends `Gone` (or `Ok` having lost no reads), never a panic or hang |
| futures | T1 | `tests/send.rs`: every control future `Send` over `PresetMmio` + `HostDma` + `ZeroConfig` + `NopHal` |
| everything | T0 | `forbid(unsafe_code)`, clippy pedantic clean, `wasm32-unknown-unknown` and `x86_64-unknown-none`; Miri clean on the unit, bring-up, hotplug, fault and channel tests |

Counts: 35 unit tests (15 of them proptests) and 2 model unit tests, 31
scenario/property/audit tests, 16 Kani harnesses
(`scripts/kani.sh -p thunderbolt`).

### Control-future sizes

Measured by `tests/send.rs` (`PresetMmio`, `HostDma<Vec<u8>>`, `NopHal`,
`Domain<8, 16, 8>`; debug build): `Controller::init_pci` 464 bytes,
`reset` 440, `mailbox` 440, `Ctl::read` 928, `Ctl::write` 912,
`Domain::start` 3080, `process` 3424, `authorize` 1944, `deauthorize`
1744, `stop` 1056.

### Benchmarks

`benches/datapath.rs` (a TX post and notify and an empty completion poll
over `ArrayMmio`/`HostDma`/`NopHal`; frame encode, decode and answer
matching; the hop entry codec; a five-dword configuration read through
the model). Not run as part of a change; no numbers recorded yet.

## Integrating

```text
probe:
  cfg = Config::for_pci(PciKey::read_from(&pci))?         // None: not in nhi_ids[]
  nhi = Controller::new(bar0, cfg)?; nhi.init_pci(hal, &pci).await?; nhi.require_software_cm()?
  nhi.reset(hal).await?
  ctl = Ctl::new(nhi.mmio_handle(), tx_desc, rx_desc, frames, &cfg)?; ctl.start(hal, &mut nhi)?
  dom = Domain::<8, 16, 8>::new(&cfg); dom.start(hal, &mut ctl, cfg.host_reset).await?
events (RX ring interrupt, or a timer):
  changes = dom.process(hal, &mut ctl).await?
  approve a router (the user's security policy): dom.authorize(hal, &mut ctl, id).await?
remove:
  dom.stop(hal, &mut ctl, cfg.host_reset).await?; ctl.stop(&mut nhi)?; nhi.shutdown(hal); nhi.fini_pci(&pci)
```

A data client (Thunderbolt networking, the DMA test) takes a hop with
`Ring::new` and `Controller::start_ring`, posts frames with
`post`/`notify` and reaps them with `poll` from its own context; the
`IrqHandle` says which rings to look at.

## Known gaps

* No firmware connection manager (`icm.c`): an NHI in firmware CM mode
  is refused (`Unsupported::FirmwareCm`).
* No DisplayPort tunnels, DP resource handling or bandwidth allocation
  mode; no DMA tunnels and no XDomain (host-to-host) discovery or paths.
* No lane bonding (links are used single-lane; a link that comes up
  bonded is recorded as such and its credits re-read), no asymmetric
  links, no CLx, no TMU configuration.
* No retimers, NVM upgrade, DROM read or UUID; no router or port wake
  configuration, sleep or runtime PM.
* Thunderbolt 1-3 device routers are enumerated and configured (plug
  events turned on) but their link controller operations (`lc.c`: port
  configure, reset, lane bonding) are not implemented, nor is the
  hard-coded PCIe mapping of Thunderbolt 3 host routers.
* Boot-firmware tunnels are not discovered (`tb_discover_tunnels()`):
  without a host reset the CM scans and builds its own tunnels.
* USB3 bandwidth is allocated once at tunnel creation; no release or
  reclaim as other tunnels come and go.
* At most 64 HopIDs per adapter are tracked (Linux's `ida` ranges are up
  to 2047); paths only ever need a handful.
