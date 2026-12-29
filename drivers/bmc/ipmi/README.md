# halos-ipmi

A pure, verified, `no_std` driver for the IPMI system interfaces a host
talks to its BMC through: KCS (Keyboard Controller Style, IPMI 2.0 §9) and
BT (Block Transfer, §11). It is the hardware knowledge of Linux
`drivers/char/ipmi/ipmi_kcs_sm.c`, `ipmi_bt_sm.c` and the polling loop of
`ipmi_si_intf.c` (state machines, register sequences, timeouts, retry and
recovery policy), plus the message framing of `ipmi_msgdefs.h`, expressed as
plain values with every effect behind a trait the caller implements. No
allocation, no locks, no atomics, no `unsafe`, no DMA.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the BMC model under `wasmtime`
(`drivers/bmc/ipmi/model/examples/ipmi_wasm_demo.rs`) and QEMU's
`ipmi-bmc-sim` behind `isa-ipmi-kcs` (0xca2) and `isa-ipmi-bt` (0xe4) on
bare-metal x86_64 (`harness/boot-qemu-x86`, scenario
`ipmi_device_id_kcs_and_bt`).

## Scope

| Implemented | Where |
|-------------|-------|
| KCS status/command and BT control/data/intmask registers with Linux's names and bits (`bitfield!` types and `u8` consts); `RegLayout` = Linux's `regspacing`/`regsize`/`regshift` (register `n` at `n * regspacing`, a `regsize`-byte access, the byte `regshift` bits up); ISA default ports | `regs.rs` |
| `Request`/`Response` framing (`[netfn<<2 \| lun, cmd, (cc,) data..]`), netfn/LUN packing, `CompletionCode` with Linux's names, netfn and command numbers; Get Device ID (`ipmi_demangle_device_id`: 6/11/15-byte forms, BCD firmware minor, IPMI version nibbles) and Get BT Interface Capabilities decoders and encoders | `wire/` |
| `SystemInterface` = `struct si_sm_handlers` with lifecycle names (`reset` = `init_data`, `start` = `start_transaction`, `step(regs, now)` = `event(smi, time)` with the machine measuring the interval itself, `take_result` = `get_result`, `detect` = `detect`'s all-ones test, `handoff` = BT `reset_flags` before the first transaction), `SmResult` = `si_sm_result`, `StartError` with Linux's completion codes, `Warning` (the `dev_warn` lines, recorded by the sync step and logged by the async loop) | `sm.rs` |
| `KcsSm`: `kcs_event` with every state (`IDLE`, `START_OP`, `WAIT_WRITE_START`, `WAIT_WRITE`, `WAIT_WRITE_END`, `WAIT_READ` incl. the missing-dummy-byte workaround, `ERROR0..3` abort dialogue, `HOSED`), `check_ibf`/`check_obf` countdowns, `start_error_recovery` with `MAX_ERROR_RETRIES`, `restart_kcs_transaction`, `get_kcs_result` (3-byte minimum, `IPMI_ERR_UNSPECIFIED`, `IPMI_ERR_MSG_TRUNCATED`) | `kcs.rs` |
| `BtSm`: `bt_event` with every state (`IDLE` with `SMS_ATN`, `XACTION_START`, `WRITE_BYTES`, `WRITE_CONSUME`, `READ_WAIT`, `CLEAR_B2H`, `READ_BYTES` with the netfn/seq/cmd match, `RESET1..3` warm reset, `RESTART`, `LONG_BUSY`), `reset_flags`, `drain_BMC2HOST`, `error_recovery` (retry, early-life reset, `IPMI_TIMEOUT_ERR`/`IPMI_NODE_BUSY_ERR`), sequence numbers, `BT_CAP_req2rsp`/`BT_CAP_retries` from Get BT Capabilities | `bt.rs` |
| `Interface<M, S>`: attach (`Interface::kcs`/`bt`, layout validated, all-ones → `Gone`, writes nothing), `step(now)` (the sync primitive), `exec` (`start` + `wait_for_msg_done`: a thin loop over `step(now)` sleeping `Timeouts::delay(result)`, i.e. `SI_SHORT_TIMEOUT_USEC`/`SI_TIMEOUT_TIME_USEC`, under an outer bound computed from the state machines' own, as one `hw::wait::Paced` wait labelled `Wait::Transaction` whose sleeps the machine picks (`not_yet_unread_in`), so it ends in one `Event::Waited`; the last sleep is cut at the bound), `transaction`/`command` on framed requests, `get_device_id` (`try_get_dev_id` with `GET_DEVICE_ID_MAX_RETRY`), `identify` (`si_detect`; hosed first transaction → `Unsupported::NotIpmi`), `read_bt_capabilities` (`bt_detect`'s second half), `reset_flags`, `reset`; `Config` with `Timeouts::LINUX` and `Retries::LINUX` (KCS error retries, BT retries, Get Device ID retries, spins before yielding) | `ctrl.rs` |
| `hw::errors!` vocabulary: `Wait::Transaction`; `Invalid` (`RegLayout`, `BufferTooSmall`, `Request`, `Refused(StartError)`); `Unsupported::NotIpmi`; `Fault` (`Hosed`, `LongBusy`, `Completion`, `UnexpectedResponse`, `Malformed`, `UnexpectedIdle`); `Error = hw::Error<Vocab>` with `Gone` | `error.rs` |

### Linux files covered

* `drivers/char/ipmi/ipmi_kcs_sm.c`: all of it (`kcs_event`, `start_kcs_transaction`, `get_kcs_result`, `init_kcs_data`, `kcs_detect`, the status/control codes, `IBF_RETRY_TIMEOUT`, `OBF_RETRY_TIMEOUT`, `MAX_ERROR_RETRIES`, `ERROR0_OBF_WAIT_JIFFIES`).
* `drivers/char/ipmi/ipmi_bt_sm.c`: all of it but the debug printing (`bt_event`, `bt_start_transaction`, `bt_get_result`, `bt_init_data`, `bt_detect` incl. the Get BT Capabilities probe, `reset_flags`, `drain_BMC2HOST`, `write_all_bytes`, `read_all_bytes`, `error_recovery`, `force_result`, `BT_NORMAL_TIMEOUT`, `BT_NORMAL_RETRY_LIMIT`, `BT_RESET_DELAY`).
* `drivers/char/ipmi/ipmi_si_sm.h`: `struct si_sm_handlers`, `enum si_sm_result`.
* `drivers/char/ipmi/ipmi_si_intf.c`: the polled path only: `wait_for_msg_done`, `try_get_dev_id` / `GET_DEVICE_ID_MAX_RETRY`, `si_detect`'s use of the handlers, `SI_SHORT_TIMEOUT_USEC`, `SI_TIMEOUT_TIME_USEC`, `SI_TIMEOUT_HOSED` (exposed, not applied).
* `drivers/char/ipmi/ipmi_si_port_io.c` / `ipmi_si_mem_io.c`: the `regspacing`/`regsize`/`regshift` accessors (`port_inb`..`port_outl`, `intf_mem_*`) as `RegLayout`.
* `include/uapi/linux/ipmi_msgdefs.h`: netfn and command numbers, completion codes, `IPMI_MAX_MSG_LENGTH`.
* `include/linux/ipmi_smi.h`: `struct ipmi_device_id`, `ipmi_demangle_device_id`, the `IPMI_DEVICE_SUPPORT_*`-style additional-support bits.

Deviations from Linux, each deliberate:

* `RegLayout::is_valid` rejects a `regshift` that would push the register's
  byte out of the access (Linux silently truncates `data << regshift`).
* BT refuses requests over 254 bytes (`bt::MAX_BT_REQUEST`): the BT length
  byte is `size + 1` in one byte; Linux checks only `IPMI_MAX_MSG_LENGTH`
  (272) and lets it wrap.
* `ERROR0`'s wait is the same elapsed-time countdown as the others instead of
  `jiffies`.
* `exec` steps a BT interface out of `LONG_BUSY` (a tick apart, under the
  transaction bound) before starting, as Linux's SI timer does by calling
  `event()` while idle; and reports a failure on an interface whose status
  now reads all ones as `Gone`.

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, concurrency contract, waiting, Lifecycle, kernel wiring
src/regs.rs       KCS/BT register indices and bits, kcs_map::KCS / bt_map::BT (hw::regs!), RegLayout, ISA ports
src/wire/         msg.rs (Request, Response, CompletionCode, netfn, cmd), device_id.rs (DeviceId, BtCapabilities)
src/sm.rs         SystemInterface trait, SmResult, StartError, Warning
src/kcs.rs        KcsSm, KcsState, KcsTiming (sync step)
src/bt.rs         BtSm, BtState, BtTiming, MAX_BT_REQUEST (sync step)
src/ctrl.rs       Interface<M, S> (step(now) + async), Config, Timeouts, Retries
src/error.rs      hw::errors! vocabulary: Wait, Invalid, Unsupported, Fault
src/proofs.rs     Kani harnesses (cfg(kani))
tests/            kcs.rs bt.rs faults.rs prop.rs against halos-ipmi-model through halos-sim
benches/          criterion: state-machine steps and codecs over ArrayMmio; whole transactions over the model
```

```text
Interface<M: Mmio, S: SystemInterface>   one per system interface; owns the register handle,
  │                                      the state machine (with its request/response buffers
  │                                      inline: no allocation) and the Config
  ├─ kcs(regs, cfg) / bt(regs, cfg)      attach: validate, all-ones test, write nothing
  ├─ identify / get_device_id            async, &mut self
  ├─ exec / transaction / command        async, &mut self; one transaction at a time
  ├─ read_bt_capabilities / reset_flags  BT only
  ├─ step(now)                           sync: one `event()` for a caller's own loop, timer or IRQ handler
  └─ sm() / sm_mut() / regs() / config() / reset()

KcsSm / BtSm                             usable without Interface: start, step(now), take_result
wire::*                                  pure encode/decode usable without the driver
```

Concurrency: a BMC interface serves one transaction at a time and so does
`Interface`; every method takes `&mut self`, so two CPUs sharing an
interface need the caller's exclusion. There is no DMA and therefore no
fence: register accesses are ordered by the `Mmio` contract. The register
handle is any `hw::Mmio`; on x86 that is `hw::PortWindow` over the
caller's `PortIo` at `0xca2`/`0xe4`, on a PCI or SoC interface a memory
window.

## Verification

Tiers per `ARCHITECTURE.md`. T0 (forbid unsafe, pedantic clippy clean,
wasm32 and `*-unknown-none` builds) holds for the whole crate.

| Component | Tier | Evidence |
|-----------|------|----------|
| `regs` (`RegLayout`, `kcs_state`, bitfields) | T3 | unit tests; proptests `layout_validity_and_access` (validity rule vs a reference, read/write round trip over every size/spacing/shift), `kcs_state_is_top_two_bits`; Kani `reg_layout_roundtrip` (every valid layout, every register, every value), `kcs_state_is_the_field` |
| `wire::msg` | T3 | proptests against a reference encoder (`request_encode_matches_reference`: every error case and the exact bytes), `request_decode_any_bytes`, `response_answers_rule`, `completion_code_display`, `netfn_lun_is_bit_packing`, round trips; Kani `netfn_lun_roundtrip` (all bytes), `request_encode_decode`, `response_decode_encode`, `start_error_codes_distinct` |
| `wire::device_id` | T3 | proptests against a byte-by-byte reference of IPMI table 20-2 (`device_id_matches_reference`, every accessor), `firmware_minor_is_the_bcd_digits`, `bt_capabilities_reference`; Kani `device_id_decode_encode` (every length 0..=15), `firmware_minor_is_bcd_or_none` (all bytes; the BCD is `halos-rtc`'s), `bt_capabilities_roundtrip` |
| `kcs` (state machine) | T3 | unit tests; Kani `kcs_start_rules`, `kcs_steps_are_total` (from *every* state of a loaded transaction, three steps over arbitrary register contents and elapsed times: no panic, buffers in bounds, `take_result` within `out` and at least 3 bytes; the harnesses drive `event(regs, elapsed)`, the body under `step(now)`); scenarios below |
| `bt` (state machine) | T3 | unit tests; Kani `bt_start_rules` (framing, seq, `MAX_BT_REQUEST`), `bt_steps_are_total` (one step from *any* state of the machine incl. `PRINTME`/reset states, over registers that read differently each time and any elapsed time, leaves such a state; length bytes up to 6, requests up to 3 bytes), `bt_result_fits` (`take_result` from any state); scenarios below |
| `ctrl` (transaction loop, detect, capabilities) | T2 | 12 KCS + 10 BT scenario tests: Linux's register sequence (KCS `WRITE_START` … `WRITE_END`, last byte, `READ` per byte; BT `CLR_WR_PTR`, frame, `H2B_ATN`, `H_BUSY`, `B2H_ATN`, `CLR_RD_PTR`, `H_BUSY`), `reset_flags` at detect, capabilities applied/failed, seq wrap over 300 transactions, wide/shifted layouts with no wrong-width access, attention, B2H interrupt line, truncation, caller-driven loop, reset mid-transaction, 254-byte BT limit; 15 fault tests: vanish at attach and after bring-up (→ `Gone`, mid-command within one tick), IBF stuck (3 timeouts then `Fault::Hosed`, then recovery), bogus ERROR state (→ `NotIpmi` after the abort was tried), one dropped response (abort dialogue + restart, succeeds), every response dropped (`Hosed` after 2 aborts / 3 tries), completion-code retries in `try_get_dev_id`, busy machine refused, BT dropped response retried with the same seq, early-life warm reset (`RESET1..3`) then success, wrong sequence (`bad packet` → `IPMI_TIMEOUT_ERR`), `LONG_BUSY` → `NODE_BUSY` → recovered, busy-from-start → `Timeout { Transaction }` at the computed bound, reported as one `Event::Waited` (a clean transaction reports one `ready`); 2 proptests running random requests up to 270/250 bytes over KCS and BT against the model |
| surprise removal, ordering | T2 | `tests/audit.rs`: `probe::audit::{fences, sync}` clean over KCS and BT bring-up and transactions (no DMA; every row `unordered`); `probe::Faulty` with `GoneAfter { accesses: k }` for every `k` of attach + `identify` + Get Self Test (KCS) or + Get BT Capabilities (BT): `Gone` within 5 ms of the interface leaving, or the intact result; never `Hosed`, a completion code, or a timeout |
| whole stack | T2+ | runs under `wasmtime` (`ipmi_wasm_demo`) and against QEMU `ipmi-bmc-sim` over both `isa-ipmi-kcs` and `isa-ipmi-bt` (`boot-qemu-x86`, `ipmi_device_id_kcs_and_bt`: Get Device ID, Get BT Capabilities, Get BMC Global Enables) |

* Tests: 75 (18 unit, 12 KCS scenario, 10 BT scenario, 15 fault, 3 audit, 13 property, 1 `Send`, 3 model).
* Miri: the unit, KCS, BT and fault tests (54) pass under `miri test` (`MIRIFLAGS=-Zmiri-disable-isolation`, `PROPTEST_CASES=4`).
* Kani: `scripts/kani.sh -p halos-ipmi` → 15 harnesses (14 + `elapsed_us_is_the_microseconds_between_steps`, the clock-to-countdown conversion under `step(now)`).
* Control future sizes (`tests/send.rs`, `Send` when the register type is
  `Send + Sync`): KCS `identify` 704 bytes, `command` 664, BT `identify` 704.
* The model computes its latencies against `cx.now()` at every register
  access (`sim::catch_up`), so a read between ticks no longer sees stale
  BMC state.
* T4 (register-trace equivalence with Linux) is not claimed: the scenarios
  assert Linux's ordering, but no Linux trace was captured to diff against.

## Performance

Measured before cohesion pass 4 and not re-run since.

`cargo bench -p halos-ipmi --bench datapath`, release profile, x86_64, one
core, registers an `ArrayMmio` (the step takes no `Hal`):

| Benchmark | Time | Meaning |
|-----------|------|---------|
| `kcs_step_idle` | 2.9 ns | one `kcs_event` while idle: status read, IBF check, OBF clear test, return |
| `kcs_step_write_byte` | 17 ns | one `kcs_event` in `WAIT_WRITE`: status read, state check, one data-register store (amortises a 200-byte request reload) |
| `bt_step_idle` | 2.0 ns | one `bt_event` while idle |
| `request_encode` | 3.1 ns | a 6-byte-data request framed into a buffer |
| `response_decode` | 4.8 ns | a 14-byte Get Device ID response split into header and data |
| `device_id_decode` | 6.6 ns | the 11-byte Get Device ID body demangled |
| `kcs_get_device_id_sim` | 1.4 µs | a whole Get Device ID over KCS: driver + model + halos-sim executor (an upper bound on the driver's share) |
| `bt_get_device_id_sim` | 0.32 µs | the same over BT |

Real interfaces are bounded by the BMC, not the host: a KCS byte costs an
I/O-port round trip and the BMC's reaction time; Linux's own poll interval is
250 µs.

## Integrating

Implement `hw::Mmio` over the interface registers (on x86:
`hw::PortWindow::new(your_port_io, regs::ISA_KCS_PORT)`, or a memory
window for an MMIO/PCI interface) and, for the `async` API, `hw::Sleep` +
`hw::Diag` (monotonic clock, sleep, logging). Where the interface is and how it is laid out comes from
SMBIOS type 38, ACPI `IPI0001` or the platform; that discovery is the
caller's. Then:

1. `Interface::kcs(regs, Config::isa_kcs())` (or `Interface::bt(..,
   Config::isa_bt())`; `Config::with_layout(RegLayout { .. })` for another
   geometry). `Error::Gone` means nothing answers.
2. BT: `reset_flags()`, then `read_bt_capabilities(hal).await` (an error
   keeps Linux's defaults, as `bt_detect` does).
3. `identify(hal).await` → `DeviceId` (Linux's retries on a non-zero
   completion code; `Unsupported::NotIpmi` if the first transaction hoses).
4. Any command: `command(hal, &Request::new(netfn, cmd).with_data(..), &mut
   buf).await` → the response data, or `transaction` for the raw response
   with its completion code.
5. With interrupts, your own timer or a poll loop (no executor):
   `sm_mut().start(..)`, call `step(clock.now())` on each event and act on
   the `SmResult` (`config().timeouts.delay(r)`: 250 µs, a tick, or at
   once), then `sm_mut().take_result(..)`. `take_warning()` drains the
   diagnostics. Stepping early is harmless: the machine counts real time.

`Fault::Hosed` is transient: Linux backs off `Timeouts::hosed_backoff` (1 s) and
tries again; the state machine has already reset itself.

## Known gaps

* `KcsState`/`BtState` are protocol states that change every step, not
  lifecycle stages, so they do not implement `hw::Staged`.
* SMIC (`ipmi_smic_sm.c`) and SSIF (`ipmi_ssif.c`, IPMI over SMBus) are not
  implemented; neither are the BMC-side drivers (`kcs_bmc*.c`, `bt-bmc.c`).
* No message layer: `ipmi_msghandler.c` (users, IPMB/LAN routing, Send/Get
  Message, event and receive-message queues, `Get Message Flags` /
  `Read Event Message Buffer` handling, the watchdog) is not ported. The
  `SmResult::Attn` signal is surfaced; acting on it is the caller's.
* Discovery (SMBIOS/DMI `ipmi_dmi.c`, ACPI, `ipmi_si_pci.c`,
  `ipmi_si_platform.c`, hardcoded `ipmi_si_hardcode.c`) is the caller's;
  there is no `Config::for_pci` because PCI IPMI is a class match without a
  quirk table, and no `quirks.rs` because the system-interface drivers have
  no device quirk table.
* Interrupt setup (`BT_INTMASK` `B2H_IRQ_EN`, KCS OBF interrupt via the
  BMC global enables) is the caller's; the crate is exercised polled.
* `SI_TIMEOUT_HOSED` back-off is exposed, not applied.
* T4 trace equivalence with Linux is not claimed.
* `exec` reads the status once more before every sleep and after a
  completed transaction (`Interface::present`), so a departed interface is
  `Gone` within a tick instead of being retried to the transaction bound
  (Linux checks for `0xff` only in `kcs_detect`/`smic_detect`). A caller
  driving `step` itself checks `present()` the same way.
