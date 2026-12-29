# halos-bt-hci

A pure, verified, `no_std` Bluetooth HCI host core: what Linux's
`net/bluetooth/hci_core.c`, `hci_sync.c` and `hci_event.c` know about
talking to a controller (packet framing, command and data flow control,
the controller bring-up with its per-quirk deviations, inquiry, LE
scanning, connection creation and teardown), as plain values over an
abstract [`Transport`](src/transport.rs). No allocation, no `unsafe`, no
locks, no atomics, no workqueues, no `sk_buff`s. L2CAP and everything
above it are out of scope.

`halos-btusb` implements the transport over USB; `halos-bt-hci-model`
implements it over a software controller.

## Scope

| Area | Implemented |
|------|-------------|
| Wire (`wire/`) | H:4 packet types; command, event, ACL, SCO and ISO headers (`hci_handle_pack`, PB/BC flags, 14-bit ISO length); the `hci_cp_*` blocks the crate sends (Inquiry with GIAC/LIAC, Create Connection, Disconnect, LE Set Scan Parameters/Enable, LE Create Connection, ..); events as borrowed views with `hci_event.c`'s minimum-length checks: Command Complete/Status, Number Of Completed Packets, Hardware Error, Data Buffer Overflow, Inquiry Complete, all three inquiry result forms (incl. the 15-byte RSSI+pscan variant Linux detects by length), Connection Complete/Request, Disconnection Complete, LE Connection Complete / Enhanced, LE Advertising Report (stops at the first malformed report), LE Connection Update; the `hci_rp_*` return parameters of every bring-up command; `BdAddr`; LMP feature pages, LE features and the 64-octet supported-commands table with the `lmp_*_capable`/`*_capable` predicates; `hci_queue_acl`'s fragmentation plan. |
| Quirks (`quirks.rs`) | `HCI_QUIRK_*` (all 34, Linux's ordinals) as a `hw::flags!` set; `hci_broken_table[]`. |
| Reply handlers (`info.rs`) | `ControllerInfo::apply`: the `hci_cc_*` handlers as one pure function: version, commands, features (with `pkt_type`/`esco_type` derivation), extended pages and `BROKEN_LOCAL_EXT_FEATURES_PAGE_2`, buffer sizes with `FIXUP_BUFFER_SIZE`, the "no Read Voice Setting → no SCO buffers" rule and the zero-MTU `HCI_ERROR_INVALID_PARAMETERS`, LE buffer sizes v1/v2 with the `HCI_MIN_LE_MTU` check, BD_ADDR, class, name, voice setting, IAC, TX powers, page scan, error data reporting, stored keys, accept/resolving list sizes, data lengths, advertising sets; the unknown-opcode "byte 0 is status" fallback. |
| Bring-up decisions (`init.rs`) | Every condition and parameter of `hci_init1..4_sync` and `le_init2..4` as pure functions: local commands, SSP/EIR, inquiry mode, auth enable, sync flow control, LE buffer size v2, the page-1 event mask (BR/EDR and LE-only defaults, suspend masking), stored link keys, link policy, error data reporting, page scan type, extended pages, LE event mask, LE TX power reads, RPA timeout, LE host support, event mask page 2 (only when it changes something), MWS, Secure Connections, default PHY with `BROKEN_LE_CODED`; `Host` = the mgmt flags (`LINUX`: as at first open; `BLUETOOTHD`: SSP+LE+SC). |
| Flow control (`flow.rs`) | `CmdFlow`: one command credit as `handle_cmd_cnt_and_timer` keeps it (ncmd 0 never decrements, `HCI_RESET` ignores ncmd until the Reset completes, the ncmd-zero clock, `hci_cmd_timeout` restores the credit). `DataFlow`: ACL/LE/SCO/ISO pools with LE sharing the ACL pool when `le_pkts == 0`, per-connection in-flight counts, `hci_num_comp_pkts_evt` (unknown handles ignored, over-completion clamped and reported), `hci_conn_del`'s credit return, `__check_timeout`'s stall test. |
| Control (`ctrl.rs`) | `Control` (no type parameters): attach (no I/O), `open`, `init` (`hci_init_sync` or `hci_unconf_init_sync` for `RAW_DEVICE`/`EXTERNAL_CONFIG`/`INVALID_BDADDR`/`USE_BDADDR_PROPERTY`), `close` (Reset with `RESET_ON_CLOSE`), `recover` (`hci_error_reset`); the command channel as a sync pair (`submit` encodes and takes the credit, `unsubmit`, `take_reply`, `expire` = `hci_cmd_timeout`) under the async `command`/`command_bound`/`run`/`command_event` (`__hci_cmd_sync`, `_status`, `_ev`) with credit wait, answer matching by opcode, and Linux's escalation; `inquiry` (`hci_inquiry`: start, collect into the caller's slice, deduplicated by address, until Inquiry Complete), `inquiry_cancel`, `set_le_enabled`, `le_scan_start`/`stop`/`le_scan` (legacy scanning, deduplicated), `create_connection` (cancels inquiry first, Create Connection Cancel on timeout), `le_create_connection` (stops scanning, legacy/enhanced complete event by `use_enhanced_conn_complete`, LE Create Connection Cancel on timeout), `disconnect`; each long procedure also as its command half (`inquiry_start`, `create_connection_start`, `le_create_connection_start`). `Detected`: quirks a vendor setup finds, kept apart from the configured ones. |
| Data (`data.rs`) | `Data<N>`: buffer credits and the table of `N` connections (the caller's choice), `send` (credit, then transport, credit back on refusal), `on_data`/`on_event` (decode; NOCP, connection added/removed), counters. |
| Demux (`demux.rs`) | `Demux::push` routes each inbound packet (events to `Control` and `Data`, data to `Data`) and returns it decoded; `Demux::poll` = transport `recv` + `push`. `Link`: the transport, `Data` and a `deliver` handler a control-path wait borrows, so data keeps reaching the caller while it waits. |

Linux files covered: `net/bluetooth/hci_sync.c` (`hci_init0..4_sync`,
`br_init1/2`, `le_init2/3/4`, every stage function they list,
`hci_dev_init_sync`, `hci_dev_setup_sync`'s quirk handling, `hci_dev_open_sync`,
`hci_inquiry_sync`, `hci_le_create_conn_sync` (legacy command),
`hci_acl_create_conn_sync`), `net/bluetooth/hci_event.c` (`hci_cmd_complete_evt`,
`hci_cmd_status_evt`, `handle_cmd_cnt_and_timer`, `hci_num_comp_pkts_evt`,
the `hci_cc_*` handlers of the bring-up commands, the inquiry result,
connection and LE advertising report parsers' length rules),
`net/bluetooth/hci_core.c` (`hci_cmd_timeout`, `hci_ncmd_timeout`,
`hci_error_reset`, `hci_inquiry`, `__check_timeout`, `hci_link_tx_to`),
`net/bluetooth/hci_conn.c` (`hci_conn_del`'s credit return),
`include/net/bluetooth/hci.h` (opcodes, events, quirks, feature bits,
sizes, timeouts), `include/net/bluetooth/hci_core.h` (capability macros).

Deliberate deviations, each documented where it happens:

* Removing the last BR/EDR ACL connection refills the shared ACL pool only
  when no LE connection drawing from it remains (Linux's ACL branch of
  `hci_conn_del` refills unconditionally, its LE branch checks both); this
  keeps "free + in flight = pool" exact, which the property tests assert.
* `hci_inquiry` waits for Inquiry Complete without a bound; here the
  bound is `length × 1.28 s + inquiry_slack`.
* Linux queues every received frame on `rx_q` and dispatches it from
  `hci_rx_work`; here every packet is accounted for by `Demux` when the
  transport hands it over, and a packet a control-path wait does not
  consume goes to the `Link`'s `deliver` at once. Nothing is buffered, so
  nothing is dropped (the 2 KiB backlog of earlier versions is gone).
* Clearing the event filter in `br_init2` is skipped exactly as Linux skips
  it at bring-up (`HCI_EVENT_FILTER_CONFIGURED` is never set then).

## Layout and ownership

```
src/lib.rs        crate docs: layers, ownership, concurrency, waiting, Lifecycle, kernel wiring
src/wire/         mod.rs (packet types, sizes) addr.rs opcode.rs cmd.rs event.rs rp.rs data.rs features.rs
src/quirks.rs     Quirks (flags!), BROKEN_TABLE
src/info.rs       ControllerInfo + apply (hci_cc_*)
src/init.rs       Host and the hci_init1..4 decisions
src/flow.rs       CmdFlow, DataFlow, Credits, LinkType
src/transport.rs  Transport, Packet, XportError
src/ctrl.rs       Config, Timeouts, LeDefaults, Detected, State, Control (command channel, procedures)
src/data.rs       Data<N>, Inbound, TxError, DataStats
src/demux.rs      Demux, Link
src/error.rs      hw::errors!: Wait, Invalid, Unsupported, Fault
src/proofs.rs     Kani harnesses
tests/            init, discovery, faults, prop, split (halos-bt-hci-model through halos-sim)
benches/          criterion data path against hw::NopHal
```

The caller owns three values per controller and may keep them in
different contexts: a `Control` (configuration, `Detected`, the command
credit and a 256-byte reply buffer, `ControllerInfo`, host flags), a
`Data<N>` (credits and `N` connections) and the transport. `Demux` joins
them for one packet at a time; a `Link` joins transport and `Data` to a
control-path wait. Outbound data stays in the caller's DMA memory (a
`Segment` per packet); inbound packets are borrowed from the transport's
reassembly buffer until the next call. `DataFlow`, `CmdFlow` and the
`wire` codecs work on their own too.

The quirks are fixed at attach (`Config::quirks`, from the transport's id
table); what a vendor setup hook finds at run time (`btusb_setup_csr`'s
clone test) is a separate `Detected { set, clear }` recorded between
`open` and `init`, and `Control::quirks()` is the two combined.

There is no PCI identity, so no `Config::for_pci`: `Config::with_quirks`
takes the quirks the transport's id table yields
(`btusb::Binding::quirks`). `Timeouts::LINUX` holds `HCI_CMD_TIMEOUT`
(2 s), `HCI_INIT_TIMEOUT` (10 s), `HCI_NCMD_TIMEOUT` (4 s),
`HCI_ACL_CONN_TIMEOUT`/`HCI_LE_CONN_TIMEOUT` (20 s), `HCI_DISCONN_TIMEOUT`
(2 s), `HCI_ACL_TX_TIMEOUT` (45 s) and the 1.28 s inquiry unit; tests
shorten them.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire` | T0 T1 T3 | proptest round trips and totality: command encode/parse to 255 bytes, ACL/SCO/ISO headers, opcode pack, `payload_len`, every event code and LE subevent over random bytes (iterators stay in bounds), return parameters by length, fragmentation tiling; Kani: `opcode_pack_roundtrip`, `data_headers_roundtrip`, `command_encode_roundtrip`, `payload_len_total`, `event_parse_total`, `adv_reports_in_bounds`, `fragments_tile` |
| `info` | T0 T1 T3 | unit tests of each fix-up; proptest: `apply` is total and a non-zero status never changes the record; Kani: `buffer_size_reply`, `le_buffer_size_reply` |
| `init` | T0 T1 T2 T3 | unit tests against hand-computed masks; proptest over features/commands; Kani: `event_mask_essentials`, `default_phy_sane`; the scenario tests check the whole sequence |
| `flow` | T0 T1 T2 T3 | unit tests of `handle_cmd_cnt_and_timer` cases; proptest: random add/remove/send/complete sequences keep every pool within size and free + in flight = pool; Kani: `cmd_flow_credits`, `credits_clamped`, `data_flow_conservation` |
| `ctrl`, `data`, `demux` | T0 T1 T2 T3 | 32 scenarios against `halos-bt-hci-model`: the dual-mode bring-up equals `hci_init1..4`'s sequence opcode for opcode (40 commands) with Linux's event mask bytes; LE-only and Bluetooth 1.1 sequences; 8 quirk deviations, `FIXUP_BUFFER_SIZE`, `FIXUP_INQUIRY_MODE`, `RESET_ON_CLOSE` on close, raw and unconfigured controllers, `bluetoothd` host settings; inquiry (extended results, full duration), LE scan (active/passive, needs LE enabled), ACL credits to exhaustion and back via NOCP with echo, disconnect returning in-flight credits, page timeout status, LE connect and cancel on timeout, unsolicited traffic during commands delivered; 16 KiB of ACL data during a 5 s inquiry all delivered within one poll interval of arrival; the sync primitives (submit, ACL send while the command is outstanding, reply through `Demux::poll`); lifecycle transitions as `hw` events; faults: command timeout (credit restored, then recover), controller status and invalid buffer size, ncmd 0 then credits-only event, ncmd stuck (credit timeout), hardware error during a command and through `poll`, then recover, corrupt event, bogus NOCP, vanished controller, state checks. Proptest through the model: random send/advance/poll schedules never overrun the controller's buffers and every credit returns. Kani: `demux_data_leaves_control_alone` (a data packet of any bytes touches only `Data` and decodes only with a matching length), `submit_reply_once` (a submitted command's answer is taken exactly once; the credit follows ncmd) |

Surprise removal (cohesion pass 4, P4-e): `tests/gone.rs` makes the
controller leave the bus at transport call `k`
(`ModelTransport::vanish_after`) for every call of bring-up and of the
last 200 (data, disconnection, close) and 500 spread over the
inquiry and scan polling between (13 705 calls in a clean run): every
run ends `Gone`, none panics or hangs (each step bounded by
`Sim::run_within`). No finding. There is no DMA audit
here: the core writes no DMA memory (the caller lays out ACL packets;
`halos-btusb`'s audit covers the USB transport's buffers).

`Connecting` (from `create_connection_start` /
`le_create_connection_start`) is connection setup as a value: the
caller keeps its data path running (its own `Demux::poll`, `Data::send`
on other connections) and hands events to `Connecting::on_event` until
the connection completes or `expired` says to send `cancel_opcode`; the
async `create_connection`/`le_create_connection` are that loop over a
borrowed `Link` (scenario `connecting_is_a_value_the_data_path_runs_beside`).

Counts: 37 unit tests, 34 integration tests (9 init, 9 discovery, 10
faults, 1 property, 4 split, 1 removal sweep; 32 before Phase 4 of
cohesion pass 4); all pass under `cargo nextest run -p halos-bt-hci`.

T0: `#![forbid(unsafe_code)]`, clippy pedantic clean, builds for
`wasm32-unknown-unknown` and `x86_64-unknown-none`. The core, the model
and the simulator build for `wasm32-wasip1` and run under wasmtime
(`subsys/bt-hci/model/examples/bt_hci_wasm_demo.rs`: bring-up,
inquiry, LE scan, connect, ACL echo, disconnect).

Kani (`scripts/kani.sh -p halos-bt-hci`): 16 harnesses in `src/proofs.rs`,
all verified; the longest takes about 9 s. `command_encode_roundtrip`
uses concrete lengths 0, 3 and 8 (a symbolic-length copy ran for over ten
minutes); the proptest covers every length to 255.

No T4 (Linux trace equivalence) beyond the bring-up sequence comparison.

## Performance

`cargo bench -p halos-bt-hci --bench datapath`, release profile, x86_64,
against `hw::NopHal` and a transport that hands back a fixed packet.
Measured before cohesion pass 4 and not re-run since:

| Bench | Time | What |
|-------|------|------|
| `event_parse_cmd_complete` | 1.4 ns | header and Command Complete fixed part |
| `event_parse_nocp` | 4.2 ns | Number Of Completed Packets, summing its pairs |
| `event_parse_adv_report` | 5.7 ns | LE Advertising Report with a 20-byte report, iterated |
| `acl_header_roundtrip` | 1.5 ns | ACL header encode + decode |
| `flow_send_complete` | 4.6 ns | one credit taken and returned on a connection |
| `demux_poll_nocp` | 16.1 ns* | `Demux::poll` of a NOCP: decode, credit return to `Data`, hand-out |
| `demux_poll_acl` | 5.8 ns* | `Demux::poll` of a 1021-byte ACL packet (borrowed, not copied) |
| `flow_send_8_then_nocp` | 24.5 ns per 8 packets | eight credits taken, one NOCP decoded and applied |

Numbers from one run on the development machine; they move a few percent
run to run. * measured as `controller_poll_*` before the Control/Data split
(cohesion pass 4); the path is the same accounting and decode, now through
`Demux`, and has not been re-measured. The transport's own cost (USB transfers, reassembly) is
`halos-btusb`'s.

## Integrating

```text
ctl  = Control::new(Config::with_quirks(quirks)); data = Data::<8>::new()
ctl.open(hal, &mut xport).await?            // transport receive path up
link = Link::new(&mut xport, &mut data, |pkt, inbound| deliver(inbound))
<vendor setup: ctl.command(hal, &mut link, ..) / btusb::setup::run(&mut ctl, &mut link, ..)>
info = ctl.init(hal, &mut link).await?      // hci_init1..4, fills data's credits
rx:   while let Some(p) = Demux::new(&mut ctl, &mut data).poll(hal, &mut xport)? { .. }
tx:   data.send(hal, &mut xport, PacketType::Acl, handle, seg, token)?
on Fault::Hardware / Timeout{CommandCredit}: ctl.recover(hal, &mut link).await?
```

An embedder that must transmit during a long procedure, or that drives
the controller from IPC messages, uses the sync primitives from its own
loop (`ctl.submit` → `xport.send_command` → `Demux::poll` until
`ctl.take_reply()`, `ctl.expire()` at its deadline; the `*_start` halves
of inquiry and connection setup) and never holds a future.

Future sizes (`size_of_val`, over `NopHal` and a no-op transport,
`tests/split.rs`; all `Send`): `up` 1128 bytes, `command` 824,
`inquiry` 1008, `create_connection` 1032. The 258-byte encoded command
held across `send_command` is most of it.

## Known gaps

* L2CAP and above, mgmt, pairing/SMP (events are surfaced, not handled),
  `hci_powered_update_sync` beyond `set_le_enabled`.
* Extended advertising and LE Extended Create Connection. A controller
  that has extended advertising sees an extended command during bring-up
  and then refuses the legacy LE Create Connection, so LE connections do
  not work on it. Extended scanning listens on the 1M PHY alone.
* Periodic advertising; ISO/CIS/BIS setup (the CIS host feature bit is
  written); SCO/eSCO connection setup.
* `hci_read_local_codecs_sync`, LE Read All Local Features and the LE
  feature octets past 8 (Shorter Connection Interval / Channel Sounding
  decisions that need them: `le_read_conn_interval`, `le_set_def_rate`).
* The `local-bd-address` property and `set_bdaddr`, diagnostics
  (`set_diag`), MSFT/AOSP extensions, suspend/resume event filters.
* The `async` control methods borrow the transport (through `Link`) while
  they wait: received data keeps flowing to `deliver`, but transmitting
  through the same transport during a 10 s inquiry needs the sync
  primitives (`submit`, the `*_start` halves) from the caller's own loop.
* The fair scheduler (`hci_chan_sent`, quotas, priorities): the caller
  queues; `DataFlow` says when a packet may go.
* QEMU: no scenario. QEMU removed its Bluetooth emulation
  (`-device usb-bt-dongle`, `-bt`) in 5.0; the QEMU on this machine
  (11.1) has no Bluetooth device, so the crate is model-tested only.
