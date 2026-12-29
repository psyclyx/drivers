# halos-thunderbolt

A pure, verified, `no_std` Thunderbolt / USB4 host: the hardware
knowledge of Linux `drivers/thunderbolt` (the Native Host Interface and
its DMA rings, the control channel to routers, router and adapter
configuration space, USB4 router operations, Thunderbolt 1-3 link
controllers and the time management unit, paths and PCIe, USB3 and
DisplayPort tunnels, and the software connection manager that enumerates
routers, bonds their links, accounts link bandwidth, pairs DisplayPort
resources and follows hot plug) as plain values with every effect behind a
trait the caller implements. No allocation, no locks, no atomics, no
`unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the model host under `wasmtime`
(`model/examples/thunderbolt_wasm_demo.rs`: a chain of two docks and a
Titan Ridge found by their plug events, the Titan Ridge bonded, timed and
its link controller told, USB3, PCIe and a DisplayPort tunnel to a
monitor, the chain unplugged, the rest put to sleep). QEMU has no
Thunderbolt or USB4 device: the crate is model-only (roadmap "M").

## Scope

| Implemented | Where |
|-------------|-------|
| `nhi_regs.h` as a `hw::regs!` map (`NHI`): per-hop ring blocks and options, notify/interrupt/clear bit arrays (`unordered`), throttling, vector allocation, `REG_CAPS`, `REG_DMA_MISC`, `REG_RESET`, the mailbox and firmware status, with `bitfield!` types; the ICL vendor-specific configuration registers | `regs.rs` |
| CRC-32C (`tb_crc()`), route strings (`tb_route()`, `tb_port_at()`, `tb_downstream_route()`, `tb_route_length()`, `tb_switch_is_reachable()`), every control packet of `tb_msgs.h` the software CM uses (header, address, read/write, error, event, notification ack, plug ack, reset), frame encode/decode (`tb_ctl_tx()`, `tb_ctl_rx_callback()`), `tb_async_error()`, answer matching (`tb_cfg_match()`, `parse_header()`, `check_config_address()`) | `wire/{crc,route,ctl}.rs` |
| `struct ring_desc` and the `RING_DESC_*` flags | `wire/desc.rs` |
| `tb_regs.h`: router header and `ROUTER_CS_3/5/6/26`, adapter header and `ADP_CS_4/5`, adapter types and states, capability headers and the router capability walk step (`tb_switch_next_cap()`), lane (`LANE_ADP_CS_0/1`, link widths), USB4 port (`PORT_CS_18/19`), TMU router and adapter registers and the Thunderbolt 3 TIME2 ones, plug events (`VSC_CS_1`, the PCIe bridge command), link controller (`TB_LC_*`), PCIe, USB3 and DP adapter registers (`ADP_DP_CS_0..8`, `DP_*_CAP`, `DP_STATUS(_CTRL)`), `struct tb_regs_hop`, dual-link pairing (`tb_switch_default_link_ports()`) | `wire/config.rs` |
| DP rates and lanes (`tb_dp_cap_get/set_rate/lanes()`, UHBR), tunnelled bandwidth (`tb_dp_bandwidth()`), the reduction table (`tb_dp_reduce_bandwidth()`), allocation-mode granularity, units and NRD fields, link bandwidth with the guard band (`tb_maximum_bandwidth()`), USB3 consumption (`tb_usb3_consumed_bandwidth()`) | `wire/dp.rs` |
| Router generation (`tb_switch_get_generation()`), controller families (`tb_switch_is_*_ridge()`), plug-event exemptions, `tb_phy_port_from_link()`, link controller register offsets (`find_port_lc_cap()`) | `wire/lc.rs` |
| USB4 router opcodes, the buffer allocation parameters and their validation (`usb4_switch_credits_init()`), `tb_available_credits()`, `tb_pci_init_credits()`, `tb_usb3_init_credits()`, the USB3 bandwidth units and scale (`usb3_bw_to_mbps()`, `mbps_to_usb3_bw()`), `usb4_usb3_port_max_link_rate()` | `wire/usb4.rs` |
| `Ring`: one hop's TX or RX ring over a `hw::DescRing` of 16-byte descriptors (`ring_write_descriptors()`, `__ring_notify()`, `tb_ring_poll()`, `tb_ring_poll_pending()`), `state()`/`from_parts()`; the interrupt index, vector-allocation slot and throttling arithmetic | `ring.rs` |
| `Controller`: `nhi_probe()` (`REG_CAPS`), `icl_nhi_resume()`/`icl_nhi_shutdown()` through `PciConfig` (force power, `FW_READY`, LTR), `nhi_reset()`, `nhi_disable_interrupts()`, `tb_ring_start()`/`tb_ring_stop()` with `ring_interrupt_active()` (auto-clear policy, vector, throttling, enable), poll-mode masking, `nhi_mailbox_cmd()`/`nhi_mailbox_mode()`, `nhi_shutdown()`; `IrqHandle::take_irq()` (`nhi_interrupt_work()`) and `take_ring_irq()` (`ring_clear_msix()`); `Config::for_pci` | `ctrl.rs` |
| `nhi_ids[]` (Light/Cactus Ridge on Apple's subsystem, Falcon Ridge by class, 32 Intel ids with their ops, any USB4-class function) and `nhi_pci_check_quirks()` as `hw::flags!` | `quirks.rs` |
| `Ctl`: `tb_ctl_alloc()`/`start()`/`stop()`, sync `submit`/`poll` (plug events and the notifications Linux acknowledges are acknowledged in `poll`), `tb_cfg_read()`/`tb_cfg_write()` with `TB_CTL_RETRIES` and the sequence numbers, `tb_cfg_get_upstream_port()`, `tb_cfg_reset()`, the event queue | `ctl.rs` |
| Routers and adapters as data, `tb_next_port_on_path()`, HopID allocation (`tb_port_alloc_hopid()`), `usb4_port_index()` | `topology.rs` |
| `tb_path_alloc()` (the lane of an unbonded dual link by `link_nr`, primary when bonded), `tb_path_activate()` with NFC credits (`tb_port_add_nfc_credits()`), `tb_path_deactivate()`, `__tb_path_deactivate_hop()` | `path.rs` |
| Link controllers (`lc.c`): `tb_lc_configure_port()`/`unconfigure`, `tb_lc_reset_port()`, `tb_lc_start_lane_initialization()`, `tb_lc_lane_bonding_possible()`, `tb_lc_set_wake()`, `tb_lc_set_sleep()`, `tb_lc_dp_sink_query/alloc/dealloc()`, `tb_lc_is_usb_plugged()`, `tb_lc_is_xhci_connected()`, `tb_lc_xhci_connect()` | `lc.rs` |
| The TMU (`tmu.c`): modes and parameters, `tb_switch_tmu_init()`, `tb_switch_tmu_configure()`, `tb_switch_tmu_enable()` (bi-directional, uni-directional, enhanced; host rate; Titan Ridge objections), `tb_switch_tmu_disable()`, `tb_switch_tmu_off()`, `tb_switch_tmu_post_time()`, time disruption on USB4 and Thunderbolt 3 | `tmu.rs` |
| DP adapters: `tb_dp_port_*()` (HPD, HopIDs, enable), `usb4_dp_port_*()` (CM ID, bandwidth mode support/enable, group, NRD, granularity, estimate, allocation with the CA/DR handshake, requests), `tb_dp_cm_handshake()` | `dp.rs` |
| Tunnels: PCIe and USB3 (allocation with credits, LTSSM Detect, USB3 bandwidth with the CM request handshake, release (`usb4_usb3_port_release_bandwidth()`), extended encapsulation) and DisplayPort (`tb_tunnel_alloc_dp()` with video NFC and AUX credits, `tb_dp_xchg_caps()` with reduction, `tb_dp_bandwidth_alloc_mode_enable()`, `tb_dp_activate()`, the DPRX look, `tb_dp_post_deactivate()`, `tb_dp_consumed_bandwidth()`, allocated and maximum bandwidth); `tb_tunnel_activate()`, `tb_tunnel_deactivate()` | `tunnel.rs` |
| `Domain`: `tb_start()` (host router allocation, `tb_switch_configure()`, `tb_switch_add()`, the host TMU, `tb_switch_reset()` of a USB4 v1 host after a host reset, or the full scan, the host's DP IN resources), `tb_handle_hotplug()` (lane, DP and xHCI events), `tb_scan_port()` (unlock, `tb_switch_alloc()`, capability walk, `usb4_switch_setup()` or `tb_plug_events_active()`, buffer allocation, `tb_init_port()`, link speed/width/bonded, `tb_switch_tmu_init()`, hot plug enable, `tb_configure_link()` with lane bonding and `tb_switch_configure_link()`, `tb_enable_tmu()`, `usb4_switch_configuration_valid()`, `tb_tunnel_usb3()` with the bandwidth the links have, DP resources, DP OUTs with HPD, scan below), unplug (`tb_sw_set_unplugged()`, `tb_free_invalid_tunnels()`, `tb_switch_unconfigure_link()`, another DP pairing), `tb_tunnel_pci()`/`tb_disconnect_pci()` as `authorize`/`deauthorize` (with Titan Ridge PCIe L1 and the Alpine/Titan Ridge xHCI), `tb_stop()`, `tb_suspend_noirq()` as `suspend`, router operations (`usb4_native_switch_op()`), a rescan after lost events | `cm.rs`, `cm/link.rs` |
| DisplayPort in the CM: resources (`tb_add_dp_resources()`, `tb_dp_resource_available/unavailable()`, `tb_switch_query/alloc/dealloc_dp_resource()`), pairing (`tb_tunnel_dp()`, `tb_find_dp_out()`, `tb_tunnel_one_dp()`), bandwidth groups, `tb_available_bandwidth()`, USB3 release and reclaim, `tb_deactivate_and_free_tunnel()`, the DPRX wait and `tb_dp_tunnel_active()`, `tb_recalc_estimated_bandwidth()`, `tb_handle_dp_bandwidth_request()` and `tb_alloc_dp_bandwidth()`, `tb_disconnect_and_release_dp()` | `cm/display.rs` |
| `hw::errors!` vocabulary | `error.rs` |

### Linux files covered

* `drivers/thunderbolt/nhi.c`, `nhi.h`, `nhi_regs.h`, `pci.c`: the NHI, rings, interrupts, reset, mailbox, the ICL ops, the PCI table and quirks.
* `drivers/thunderbolt/ctl.c`, `ctl.h`, `tb_msgs.h` (the non-ICM part), `include/linux/thunderbolt.h` (`TB_FRAME_SIZE`, `RING_DESC_*`, `RING_FLAG_*`, `tb_cfg_pkg_type`).
* `drivers/thunderbolt/tb_regs.h`, `cap.c`.
* `drivers/thunderbolt/switch.c`: `tb_port_state`, `tb_wait_for_port`, `tb_port_unlock`, `tb_init_port`, HopID allocation, `tb_next_port_on_path`, `tb_switch_reset_host`, `tb_switch_wait_for_bit`, `tb_plug_events_active`, `tb_switch_alloc`, `tb_switch_get_generation`, `tb_switch_configure`, `tb_switch_default_link_ports`, link speed/width/generation, `tb_port_set_link_width`, `tb_port_(set_)lane_bonding(_enable/_disable)`, `tb_port_wait_for_link_width`, `tb_port_update_credits`, `tb_switch_update_link_attributes`, `tb_switch_link_init`, `tb_switch_lane_bonding_enable`, `tb_switch_set_link_width` (single/dual), `tb_switch_(un)configure_link`, `tb_switch_add` (minus NVM/DROM/device model), `tb_switch_suspend`, `tb_switch_set_wake`, `tb_switch_*_dp_resource`, `tb_switch_pcie_bridge_write`, `tb_switch_pcie_l1_enable`, `tb_switch_xhci_(dis)connect`, `tb_port_add_nfc_credits`, `tb_*_port_enable`, `tb_dp_port_*`, `tb_port_reset`.
* `drivers/thunderbolt/usb4.c`: `usb4_native_switch_op`, `usb4_switch_setup`, `usb4_switch_configuration_valid`, `usb4_switch_credits_init`, `usb4_switch_lane_bonding_possible`, `usb4_switch_set_wake`, `usb4_switch_set_sleep`, `usb4_switch_{query,alloc,dealloc}_dp_resource`, `usb4_port_index`, `usb4_switch_map_{pcie,usb3}_down`, `usb4_port_{unlock,hotplug_enable,reset,configure,unconfigure}`, the USB3 bandwidth functions (allocate, release), `usb4_pci_port_*`, `usb4_dp_port_*`.
* `drivers/thunderbolt/lc.c` (all but the XDomain configuration, UUID and force power), `tmu.c` (all but `tb_switch_tmu_change_mode()`, which only CLx reaches).
* `drivers/thunderbolt/path.c`, `tunnel.c` (PCIe, USB3, DisplayPort), `tb.c` (`tb_start`, `tb_stop`, `tb_scan_switch`, `tb_scan_port`, `tb_configure_link`, `tb_enable_tmu`, `tb_increase_tmu_accuracy`, `tb_handle_hotplug`, `tb_handle_event`, `tb_handle_notification`, `tb_tunnel_pci`, `tb_disconnect_pci`, `tb_tunnel_usb3`, `tb_create_usb3_tunnels`, `tb_free_invalid_tunnels`, `tb_deactivate_and_free_tunnel`, `tb_find_pcie_down`, the DP resource, pairing, bandwidth group, bandwidth and DPRX functions, `tb_handle_dp_bandwidth_request`, `tb_alloc_dp_bandwidth`, `tb_recalc_estimated_bandwidth`, `tb_disconnect_and_release_dp`, `tb_suspend_noirq`).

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
* The DP resource list is the adapters' `dp_resource` flags walked
  device routers first, then the host router (Linux prepends each new
  device's DP IN); DP OUTs pair in topology order.
* A DP tunnel's DPRX read is not waited for in a work item: activation
  returns with the tunnel waiting ([`Changes::dp_pending`]), and each
  `Domain::process` looks once (Linux polls 25 ms every 50 ms) until
  `Timeouts::dprx` (12 s) has passed. A DPTX bandwidth request for a
  tunnel still waiting is dropped (Linux retries it three times 50 ms
  apart).
* Bandwidth a DPTX gives back is released at once (Linux reserves it for
  the group for 10 s); links are symmetric only (no Gen 4 asymmetric
  transitions), so no PCIe bandwidth is reserved (USB4 v2 Gen 4 only).
* NFC credits are added to the cached `ADP_CS_4` as Linux does; a failed
  NFC add undoes only the hops it added (Linux also subtracts the failed
  one, clamped at zero).
* The TMU capability lookup for adapters (`TB_PORT_CAP_TIME1`) is done on
  lane adapters only, the only ones the TMU code touches; a router without
  a TMU capability stays off (Linux reads through offset 0).
* PCIe tunnels are created on `authorize` (Linux's `approve_switch`, from
  user space with security level "user"); the caller is the policy.
* `tb_dp_port_enable(false)` during the host reset clears `VE`/`AE` in
  one dword (Linux writes two).

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, concurrency, waiting, Lifecycle, kernel wiring
src/regs.rs       hw::regs! map NHI, bitfields, the ICL VSEC offsets
src/wire/         crc, route, ctl (packets, encode/decode, Expect), desc, config (tb_regs.h), usb4, dp, lc
src/ring.rs       Ring (DescRing of ring_desc), interrupt/vector/throttle math
src/ctrl.rs       Config/Timeouts/Retries, State (staged!), Detected, RingOptions, Controller, IrqHandle/Irq
src/ctl.rs        Ctl: submit/poll, request/read/write, events
src/topology.rs   Port, Router<P>, Topology<R, P>, path walk, HopIDs
src/path.rs       Path (link_nr lanes, NFC credits), activate/deactivate
src/lc.rs         Lc: one router's link controller, plain data; its operations
src/tmu.rs        Mode, Tmu (per router), init/configure/enable/disable/post_time
src/dp.rs         DpPort: one DP adapter, plain data; its registers
src/tunnel.rs     Tunnel (PCIe, USB3, DP), activate/deactivate, USB3 bandwidth, DPRX, DP consumption
src/cm.rs         Domain<R, P, T>: start, handle/process, authorize, stop, scanning, routers
src/cm/link.rs    lane bonding, link configured, plug events, TMU enable, xHCI and PCIe L1, suspend
src/cm/display.rs DP resources, tunnel_dp, bandwidth accounting, USB3 release/reclaim, DPRX, BW requests
src/quirks.rs     nhi_ids[], Quirks, Board/Ops
src/error.rs      hw::errors! table
src/proofs.rs     Kani harnesses
model/            halos-thunderbolt-model: ThunderboltModel (sim::Device), ModelConfig, DeviceSpec (dock, tbt3), Monitor, Fault, pci_config, violations
model/src/router.rs  routers, lanes and bonding, TMU, link controllers, plug events, router ops, packets
model/src/dp.rs      DP adapters, the DPRX read, bandwidth allocation mode, monitors and the DPTX
```

| Context | Value | Calls |
|---------|-------|-------|
| control | `Controller<M>` (912 bytes), `Ctl<M, D>` (1208 bytes), `Domain<8, 16, 8>` (17104 bytes; a tunnel holds three paths) | `async` over `H: Sleep + Barrier + Diag`; `Ctl::submit`/`poll`/`pump` sync |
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
| `wire::dp` | T3 | Linux values pinned (rates, HBR2/HBR3/UHBR bandwidths, a reduction, granularities, NRD); proptests (reduction fits both ends and the budget, capability encodings round trip, granularity fits the fields); Kani `dp_reduction_fits`, `dp_capability_round_trips`, `dp_granularity_fits` |
| `wire::lc` | T3 | Linux's generation table and families pinned; proptest and Kani `lc_offsets_are_bounded`; Kani `generations_are_total` |
| `tmu` | T2/T3 | Linux's rates and parameters pinned; Kani `tmu_local_time_composes`; enable, disable and post-time against the model (which refuses rate and time-sync changes without time disruption and a USB4 rate before the post-time handshake) |
| `lc`, `dp`, `cm::link`, `cm::display` | T2 | against the model (below) |
| `ring` | T3 | unit test of post/notify/poll/from_parts over `ArrayMmio`/`HostDma`; proptest and Kani `interrupt_index_math` |
| `topology`, `path` | T3 | unit tests of the path walk (two levels, both directions), dual links, HopIDs; proptest and Kani `hopid_allocation_in_range` |
| `quirks`, `Config` | T1 | the table: ICL ops, Falcon Ridge E2E, Apple-only Light Ridge, any USB4-class function, unique ids |
| `Controller`, `Ctl`, `Domain` against the model | T2 | `tests/bringup.rs` (1: host reset, plug event, dock enumerated and configured, USB3 tunnel with 18 Gb/s allocated, PCIe on approval with the hop entries and credits checked), `tests/hotplug.rs` (9: unplug and replug, a daisy chain, the second USB4 port's protocol adapters, deauthorize, notifications, lost events and the rescan, no host reset (scan), a v2 NHI's host reset, events that are ignored), `tests/faults.rs` (12: lost answers and the retry sequence, corrupted answers, error codes (no config space, no such adapter, locked, not connected), malformed answers, unsupported buffer allocation, a router never ready, a link never up, a stuck lock, a path that never drains, a vanished NHI, firmware CM mode, the mailbox), `tests/ctl.rs` (4: submit/poll from a loop with no executor, a full TX ring, ring programming with MSI-X vector and throttling and the interrupt bits, shutdown), `tests/tbt3.rs` (5: a Titan Ridge enumerated with plug events, bonded at Gen 3 x2, link controller and host USB4 port configured, TMU bi-directional HiFi in sync; its PCIe tunnel with bonded legacy credits, PCIe L1 bridge writes and the xHCI connected, then disconnected on deauthorize; unplug unconfiguring the host port and replug bonding again; a Titan Ridge behind a USB4 dock; suspend putting USB4 and Thunderbolt 3 routers to sleep), `tests/dp.rs` (11: a dock monitor tunnelled from the host DP IN over the second lane, NFC credits, the capability reduction to what the lane has after USB3 gave back, USB3 reclaiming, the bandwidth group and estimate; a bonded dock's full link; DPTX bandwidth requests granted and refused; monitor unplug and USB3 reclaim; dock unplug freeing the resource and a monitor found by the replug scan; a monitor present at boot found by the scan; a DPRX read that never completes timing out both DP INs; a slow DPRX read completed by a later `process`; two monitors on a Titan Ridge sharing a group; the platform policy and `tunnel_dp` on request; suspend tearing DP down), `tests/prop.rs` (random plug/unplug/approve/monitor sequences: the CM's routers are what is plugged, every router has its USB3 tunnel and approved ones their PCIe tunnel, every monitor streams while a DP IN is free, HopIDs held equal hops in use on all four host lanes, and the model saw no wrong sequence). Every bring-up asserts the model recorded no violation; `model` unit tests show the violations it records (lane bonding before dual targets, DP capabilities before the CM handshake, a DP IN enabled without its resource, USB3 bandwidth outside the CM request, a TMU rate without time disruption, a downstream link controller marked upstream, the xHCI before PCIe) |
| audits | T2 | `tests/audit.rs`: `probe::audit::fences` and `probe::audit::sync` clean over the NHI reset, channel start, host router reset, the enumeration of a dock (USB3 tunnel) and a Titan Ridge (bonding, TMU, link controller), both PCIe approvals, a DP tunnel to the Titan Ridge's monitor, the dock's unplug with both its tunnels torn down, and shutdown (the fence audit found ring stop zeroing descriptors after the last fence; stop now rewinds indices only); surprise removal at every register access of the bring-up (dock and Titan Ridge, a DP tunnel to a monitor present at boot) through both approvals ends `Gone` (or `Ok` having lost no reads), never a panic or hang |
| futures | T1 | `tests/send.rs`: every control future `Send` over `PresetMmio` + `HostDma` + `ZeroConfig` + `NopHal` |
| everything | T0 | `forbid(unsafe_code)`, clippy pedantic clean, `wasm32-unknown-unknown` and `x86_64-unknown-none`; Miri clean on the bring-up, hotplug, Thunderbolt 3 and DisplayPort scenarios (`MIRIFLAGS=-Zmiri-disable-isolation`: proptest persistence needs `getcwd`) |

Counts: 42 unit tests (19 of them proptests) and 4 model unit tests, 47
scenario/property/audit tests, 22 Kani harnesses
(`scripts/kani.sh -p thunderbolt`).

### Control-future sizes

Measured by `tests/send.rs` (`PresetMmio`, `HostDma<Vec<u8>>`, `NopHal`,
`Domain<8, 16, 8>`; debug build): `Controller::init_pci` 464 bytes,
`reset` 440, `mailbox` 440, `Ctl::read` 1120, `Ctl::write` 1104,
`Domain::start` 5808, `process` 6448, `authorize` 2424, `deauthorize`
2208, `tunnel_dp` 5640, `suspend` 4288, `stop` 2216. (`Ctl`'s grew with
the `Timeouts` it keeps; the CM's with the DP and bandwidth steps nested
in enumeration and event handling.)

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
  changes = dom.process(hal, &mut ctl).await?             // routers, USB3 and DP tunnels, DP bandwidth requests
  if changes.dp_pending > 0: process again after cfg.timeouts.dprx_poll (a DP tunnel awaits its DPRX read)
  approve a router (the user's security policy): dom.authorize(hal, &mut ctl, id).await?
  pair DP resources now (optional; process does it on every DP plug): dom.tunnel_dp(hal, &mut ctl).await?
system sleep:
  dom.suspend(hal, &mut ctl).await?                        // DP down, routers asleep; resume = a new Domain + start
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
* No DMA tunnels and no XDomain (host-to-host) discovery or paths.
* No asymmetric (Gen 4) links and no CLx: TMU mode changes between
  enabled modes (`tb_switch_tmu_change_mode()`) are refused, and the
  TMU accuracy raise after a DP tunnel only acts on a LowRes router; the
  DP group's 10 s bandwidth reservation is not kept.
* No resume: `suspend` puts the routers to sleep, and coming back is a
  new `Domain` (`tb_resume_noirq()`'s re-identification needs UIDs and
  the DROM). `Lc::start_lane_initialization` (used by that resume) is
  implemented but has no caller here; runtime PM and wake checks are not
  done.
* No retimers, NVM upgrade, DROM read or UUID.
* A Thunderbolt 1-3 *host* router (Light/Cactus/Falcon/Alpine/Titan
  Ridge NHIs with the software CM) is not exercised by a model host: its
  hard-coded PCIe downstream mapping (`tb_find_pcie_down()`) and the DP
  IN sinks of its link controller are written but untested.
* Boot-firmware tunnels are not discovered (`tb_discover_tunnels()`):
  without a host reset the CM scans and builds its own tunnels.
* Thunderbolt 3 DP adapters' HopIDs are programmed; Thunderbolt 1 routers
  (no capability exchange) are only covered by the generation gates.
* At most 64 HopIDs per adapter are tracked (Linux's `ida` ranges are up
  to 2047); paths only ever need a handful.
