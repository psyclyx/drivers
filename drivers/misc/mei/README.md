# halos-mei

A pure, verified, `no_std` host-side transport for the Intel Management
Engine Interface (MEI, also HECI): the hardware knowledge of Linux
`drivers/misc/mei` (the ME's two circular buffers and their control/status
registers, the link reset and ready handshake, the host bus message (HBM)
protocol, per-client flow control, fragmentation and reassembly, D0i3, the
PCI device table and its firmware-SKU quirks) as plain values with every
effect behind a trait the caller implements. No allocation, no locks, no
atomics, no `unsafe`, no DMA.

It is the layer an ME client protocol (MKHI, AMTHI, HDCP, ..) talks
through: open a connection to a client UUID, send and receive whole
messages up to the client's MTU. Those protocols are not here; an MKHI
`GEN_GET_FW_VERSION` round trip is the smoke test.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the ME model under `wasmtime`
(`model/examples/mei_wasm_demo.rs`). QEMU has no MEI device: the crate is
model-only (roadmap "M").

## Scope

| Implemented | Where |
|-------------|-------|
| `H_CB_WW`, `H_CSR`, `ME_CB_RW`, `ME_CSR_HA`, `H_HPG_CSR`, `ME_TRC`, `H_D0I3C` with `hw-me-regs.h`'s names and bits (`hw::regs!` map `MEI`, `bitfield!` types); `PCI_CFG_HFS_1..6` and their masks | `regs.rs` |
| `struct mei_msg_hdr` (`MsgHdr`: addresses, 9-bit length, `extended`/`dma_ring`/`internal`/`msg_complete`, `hdr_is_valid`/`hdr_is_hbm`/`hdr_is_fixed`), `mei_data2slots`/`mei_hbm2slots`, pointer arithmetic, the split rule of `mei_cl_irq_write()` (`plan_chunk`) | `wire/hdr.rs` |
| Every HBM structure of `hw.h` the host sends (`Request`: version, stop, capabilities, enumerate, properties, add-client response, connect, disconnect, disconnect response, flow control, notify, PGI entry/exit) and receives (`Message`: all of `mei_hbm_dispatch()`'s commands), both directions encode and decode; `Version` with the `HBM_*_VERSION_*` thresholds, `Features` = `mei_hbm_config_features()` narrowed by the capabilities response, `Status` = `mei_hbm_status`, `ClientProperties` | `wire/hbm.rs` |
| Extended headers (`mei_ext_meta_hdr`, vtag TLV; GSC recognised), `uuid_le` with the `bus-fixup.c` UUIDs, 256-address sets (`valid_addresses`, `host_clients_map`), `HFS_1..3` fields (coreboot's `union me_hfsts1` for the bits Linux does not name) and `mei_fw_status2str()` | `wire/{ext,uuid,addr,fw_status}.rs` |
| The `hw-me.c` register routines as functions over `&M`: `mei_hcsr_set` (status bits masked), `set_hig`, `me_intr_clear`, `intr_enable`, `reset_release`, `host_set_ready`, the `mei_me_hw_reset` value, `hbuf_empty_slots`, `count_full_read_slots`, `mei_me_hbuf_write`, `mei_me_read_slots`, `d0i3_set`/`unset` | `link.rs` |
| `Hbm<N>`: `mei_hbm_dispatch()` as a pure state machine (`IDLE → STARTING → CAP_SETUP → ENUM_CLIENTS → CLIENT_PROPERTIES → STARTED`, `STOPPED`), returning the next request and an event; version mismatch and ME stop requests; dynamic client add; single-receive-buffer credits; `MeClients<N>` (`mei_me_client` table, at most `N`, replaced by UUID, overflow counted) | `hbm.rs` |
| `Connection` (`struct mei_cl` minus the I/O): `mei_file_state`, connect/disconnect answers, firmware disconnect requests, tx credits, notifications, the read grant, reassembly into the caller's buffer with `-EMSGSIZE` discard, vtag | `client.rs` |
| `mei_me_pci_tbl` (82 ids) → `Board` (`struct mei_cfg` rows: firmware status registers, `quirk_probe` as `Probe::{Nm, Sps4, SpsIgn}`, `get_kind`, `MEI_CFG_*` caps as `hw::flags!`) | `quirks.rs` |
| `Controller<M, N>`: `start` (`mei_start`: configure, `mei_reset` loop with `MEI_MAX_CONSEC_RESET`, `mei_me_hw_reset`, the ready wait on the ME's interrupt with `ME_RDY_HRA`, release, host ready, HBM version, capabilities, enumeration, properties), `reset`, `stop`, `poll` (one message of the interrupt thread: acknowledge, ready checks, read slots, partial-header retry, HBM dispatch, routing check), `open`/`close`, `connect_start`, `disconnect_start`, `disconnect_reply`, `read_start`, `notify_start`, `write` (one fragment, credits, `mei_hbuf_acquire`), and the `async` wrappers `connect`, `disconnect`, `send`, `recv`; `d0i3_enter` (PGI handshake + `H_D0I3C`) / `d0i3_exit`; `IrqHandle::take_irq`/`on_irq`; `init_pci` (fw status, D0i3 support), `trc`; `Escalation` = Linux's reset/disconnect decisions | `ctrl.rs` |
| `hw::errors!` vocabulary: the waits (`HwReady`, `HbmStart`, `Enumeration`, `Connect`, `Disconnect`, `Send`, `Receive`, `PgIsolation`, `D0i3`), `Invalid`, `Unsupported`, `Fault` | `error.rs` |

### Linux files covered

* `drivers/misc/mei/hw-me-regs.h`: every register and bit of the ME interface, the device ids, the `HFS` masks.
* `drivers/misc/mei/hw-me.c`: register access, `mei_me_hw_config`, interrupt enable/disable/clear, `mei_me_hw_reset`, `mei_me_hw_reset_release`, `mei_me_host_set_ready`, `mei_me_hw_ready_wait`/`mei_me_hw_start`, `mei_me_hbuf_*`, `mei_me_count_full_read_slots`, `mei_me_read_slots`, the D0i3 paths (`mei_me_d0i3_set/unset/enter_sync/enter/exit_sync`, `mei_me_d0i3_intr`), the quick and thread interrupt handlers (polled form), `mei_me_fw_status`, `mei_me_trc_status`, the `mei_cfg` table and the `quirk_probe`/`get_kind` functions.
* `drivers/misc/mei/hbm.c`: all requests and `mei_hbm_dispatch()` except the DMA ring setup and client DMA (map/unmap requests).
* `drivers/misc/mei/hw.h`: the HBM structures, versions, statuses, extended headers.
* `drivers/misc/mei/client.c`: `mei_cl_connect`, `mei_cl_disconnect`, `mei_cl_read_start`, `mei_cl_write`/`mei_cl_irq_write` (split rule, credits), `mei_cl_tx_flow_ctrl_creds(_reduce)`, `mei_hbuf_acquire`, `mei_msg_hdr_init` (vtag), `mei_cl_irq_disconnect_rsp`.
* `drivers/misc/mei/interrupt.c`: `mei_irq_read_handler` (header, extended header, ENODATA, HBM, routing, fixed-client discard), `mei_cl_irq_read_msg` (reassembly), `hdr_is_valid`, `mei_connect_timeout`, the stall timer's bounds.
* `drivers/misc/mei/init.c`: `mei_start`, `mei_reset`, `mei_stop`, `mei_device_init`'s timeouts.
* `drivers/misc/mei/pci-me.c`: `mei_me_pci_tbl`, `mei_me_quirk_probe`, `mei_me_read_fws`.
* `drivers/misc/mei/bus-fixup.c` / `mkhi.h`: the client UUIDs and the MKHI firmware-version exchange (test only).

Deviations from Linux, each deliberate:

* Every wait polls (Linux sleeps on wait queues its interrupt thread
  wakes). The ready wait requires an interrupt status bit seen since the
  reset write and `ME_RDY_HRA`, the condition under which Linux's thread
  handler sets `recvd_hw_ready`.
* `start` returns once enumeration is complete (Linux's `mei_start`
  returns after the version response and finishes enumeration from the
  interrupt thread, under the stall timer). Both bounds are Linux's.
* The split rule keeps every fragment's `length` within its 9 bits for host
  buffers deeper than 128 slots (Linux masks with 10 bits); identical for
  every real depth.
* A connection carries the link generation; after any reset it is stale
  (`Invalid::Stale`) instead of being found and disconnected on a list.
* `send`/`recv` are bounded by MKHI's `MKHI_SEND_MAX_TIMEOUT_MSEC` (4 s)
  and `MKHI_RCV_TIMEOUT` (500 ms); Linux's generic blocking calls have no
  bound. Both are `Timeouts` fields.
* The capabilities request asks for `HBM_CAP_VT` only (client DMA and GSC
  headers are not implemented); the DMA ring is never set up, which is
  Linux's "running w/o dma ring" path.
* A message header that reads all ones, or any read of the circular
  buffer followed by an `H_CSR` that reads all ones, is `Gone`, not a
  corrupted header (Linux would reset).

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, concurrency, waiting, Lifecycle, kernel wiring
src/regs.rs       hw::regs! map MEI, Hcsr/MeCsr/HpgCsr/D0i3c, PCI_CFG_HFS_*
src/wire/         hdr (MsgHdr, slots, plan_chunk), hbm (Request, Message, Version, Features, Status,
                  ClientProperties), ext (vtag), addr (AddrMap), uuid (Uuid), fw_status (Hfs1..3, FwStatus)
src/link.rs       the hw-me.c register routines over &M
src/hbm.rs        Hbm<N> state machine, MeClients<N>, ClientEvent, BusEvent
src/client.rs     Connection, Fragment, Rx, ConnEvent
src/quirks.rs     PCI_TABLE, Board, Probe, Kind, Caps
src/ctrl.rs       Config/Timeouts/Retries, State (staged!), Detected, Controller, Tx, Inbound,
                  Escalation, IrqHandle/Irq
src/error.rs      hw::errors! table
src/proofs.rs     Kani harnesses
model/            halos-mei-model: MeiModel (sim::Device), ModelConfig, Fault, App, pci_config
```

Who owns what (the execution model of `ARCHITECTURE.md`):

| Context | Value | Calls |
|---------|-------|-------|
| control | `Controller<M, N>` (registers, link state, HBM state and the `N`-client table, host addresses, the 512-byte receive buffer; 2056 bytes with `N = 32`) | `start`/`reset`/`stop`/`d0i3_*` (`async`, `H: Sleep + Diag`); `poll`, `write`, `*_start` (sync, no `hal`) |
| per client | `Connection` (state, credits, send progress, read grant, reassembly length) | brought to the controller for each operation; `on_event`/`on_data` are pure |
| irq | `IrqHandle<M>` (`Clone`) | `take_irq(&self) -> Irq` (read and acknowledge `H_CSR`); the owner applies `on_irq` and calls `poll` |

There is no data/control split of the hardware: both directions are one
pair of window registers serialised by `&mut Controller`, as Linux
serialises them under `device_lock`.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::hdr` (header codec, slot math, split rule) | T3 | proptests (split soundness for every depth/fill/header size, header round trip); Kani `empty_plus_filled_is_depth`, `plan_chunk_is_sound`, `header_round_trip` |
| `wire::hbm` | T3 | proptests: every `Message` and `Request` round trips, one byte short never decodes, decoding arbitrary bytes is total; Linux layouts pinned; Kani `hbm_decode_is_total`, `features_grow_with_the_version` |
| `wire::{ext, addr, uuid, fw_status}` | T3 | proptests (ext parse total, `AddrMap` against a sorted set); Kani `ext_parse_is_total`, `addr_map_next_from`, `addr_map_first_free`; `%pUl` and `mei_fw_status2str` formats pinned |
| `link` | T3 | proptest of slot packing; Linux masks pinned; Kani `register_pointer_views`, `reset_value_is_linuxs`, `slot_packing` |
| `hbm::Hbm` | T2 | unit tests (handshake to `STARTED`, 2.0 and too-new versions, out-of-order and idle messages, table overflow, single-buffer credits); every scenario test drives it against the model |
| `client::Connection` | T3 | proptest: reassembly of any split equals the message or overflows with its length; unit tests of `mei_hbm_cl_res`; Kani `reassembly_stays_in_the_buffer` |
| `ctrl::escalation` | T3 | unit test; Kani `connect_timeout_escalation` |
| `quirks` | T1 | 82 ids, unique; probe quirks against `HFS` values |
| `ctrl::Controller` against the model | T2 | `tests/bringup.rs` (1: register sequence, HBM dialogue in Linux's order), `tests/clients.rs` (15: echo, fragmentation both ways, MTU, receive timeout, single-receive-buffer credits, MKHI firmware version through the fixed client, refused and timed-out connects with their escalations, firmware disconnect, vtags, notifications, dynamic clients, the sync primitives from a caller loop with no executor, stale connections after reset, state checks), `tests/faults.rs` (15: ME never ready → three resets → disabled, lost version response, newer and older HBM versions, ME reset mid-run, corrupt header, pointer overflow, unconnected traffic, ME stop, D0i3 with and without its interrupt, D0i3 unsupported, stop, PCI table and SPS exclusion, a too-small client table, stalled ME and missing credits, the IRQ handle), `tests/prop.rs` (echo of random messages through random buffer depths 4..128/10..128, fragment counts checked) |
| audits | T2 | `tests/audit.rs`: `probe::audit::fences` and `probe::audit::sync` clean over bring-up, an echo exchange, a D0i3 round trip and the disconnect; surprise removal at every one of the 620 register accesses of that scenario ends `Gone` (or `Ok` only past the last access), never a panic, hang, wrong value or read of all ones believed |
| futures | T1 | `tests/send.rs`: every control future `Send` over `ZeroMmio` + `NopHal` |
| everything | T0 | `forbid(unsafe_code)`, clippy pedantic clean, `wasm32-unknown-unknown` and `x86_64-unknown-none`; Miri clean on the unit, bring-up, client and fault tests (`PROPTEST_CASES=8 MIRIFLAGS=-Zmiri-disable-isolation miri test -p halos-mei --lib --test clients --test bringup --test faults`) |

Counts: 33 unit tests (9 of them proptests), 35 scenario/property/audit
tests, 13 Kani harnesses (`scripts/kani.sh -p mei`).

### Control-future sizes

Measured by `tests/send.rs` (`Controller<ZeroMmio, 32>`, `NopHal`; the same
in dev and release): `start` 464 bytes, `reset` 440, `stop` 360, `connect`
248, `disconnect` 248, `send` 280, `recv` 280, `d0i3_enter` 384,
`d0i3_exit` 312.

### Benchmarks

`benches/datapath.rs` (the `link` primitives over `ArrayMmio`: free-slot
check, a 16-byte write, a 16-byte read; the split rule; HBM decode/encode;
a 64-byte echo against the model). Not run as part of a change; no numbers
recorded yet.

## Integrating

```text
probe:
  cfg  = Config::for_pci(PciKey::read_from(&pci))?               // None: not in mei_me_pci_tbl
  if cfg.board.excluded_by(&pci_function_0) { ENODEV }           // NM / SPS / ignition firmware
  ctrl = Controller::<_, 32>::new(bar0, cfg); ctrl.init_pci(&pci)
  ctrl.start(hal).await?                                          // reset, ready, HBM, enumeration
client:
  c = ctrl.open(&uuid)?; ctrl.connect(hal, &mut c, &mut deliver).await?
  ctrl.send(hal, &mut c, &req, &mut deliver).await?; n = ctrl.recv(hal, &mut c, &mut buf, &mut deliver).await?
  ctrl.disconnect(hal, &mut c, &mut deliver).await?; ctrl.close(c)
own loop (no executor): connect_start / write / read_start, then poll() and route each Inbound
errors: match ctrl.escalation(&e) { Reset => ctrl.reset(hal).await, Disconnect => ctrl.disconnect(..), .. }
```

`deliver` receives everything a wait reads that is not its own (other
connections' data and events, bus news) the moment it is read. While an
`async` wrapper runs on one connection, data for that same connection is
only consumed by `recv`; a caller multiplexing clients drives `poll` itself.

## Known gaps

* No DMA ring (`dma-ring.c`, `MEI_HBM_DMA_SETUP_*`) and no client DMA; no
  GSC/GSCFI heads, PXP mode or GSC extended headers (recognised, never
  produced).
* Legacy power gating through `H_HPG_CSR` (`mei_me_pg_legacy_*`) is not
  implemented; D0i3 is. No runtime-PM policy (when to gate is the
  caller's), no `pg_blocked` (`HFS_2.D3_BLOCK`) tracking.
* `mei_cl_bus` (device matching, `bus-fixup.c` fix-ups such as the OS
  version message, the watchdog/NFC quirks) and the character device are
  not here; client protocols (MKHI, AMTHI, HDCP) belong to the caller.
* At most one connect in flight is the caller's rule (Linux's
  `mei_cl_is_other_connecting`), and `max_number_of_connections` is the
  firmware's to enforce.
* The TXE interface (`hw-txe.c`) and the platform heads (`platform-vsc`,
  `gsc-me`) are separate drivers.
* The model's firmware never fragments HBM messages (real firmware need not
  either: its buffer is deeper than the largest one).
