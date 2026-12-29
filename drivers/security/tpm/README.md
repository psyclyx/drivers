# halos-tpm

A pure, verified, `no_std` TPM 2.0 driver. It is the hardware knowledge of
Linux `drivers/char/tpm/` (the TIS/PTP FIFO and CRB register interfaces, the
locality handshake, Linux's timeouts, retry and back-off policy, vendor
quirks, and the TPM 2.0 command framing the kernel itself uses) expressed as
a state machine over plain data, with every effect on the world behind a
trait the caller implements. No allocation, no locks, no atomics, no
`unsafe`, no DMA (a TPM has none: CRB's "buffers" are registers).

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the TPM model under `wasmtime`
(`drivers/security/tpm/model/examples/tpm_wasm_demo.rs`) and QEMU's `tpm-tis`
backed by `swtpm` on bare-metal x86_64 (`harness/boot-qemu-x86`, scenario
`tpm_startup_random_extend`).

## Scope

| Implemented | Where |
|-------------|-------|
| `hw::regs!` maps (`TIS`, `CRB_HEAD`, `CRB_TAIL`, which the model imports): TIS/PTP FIFO registers per locality (`TPM_ACCESS`, `TPM_INT_ENABLE/VECTOR/STATUS`, `TPM_INTF_CAPS`, `TPM_STS` incl. burst count and `tpmFamily`, `TPM_DATA_FIFO`, `TPM_INTF_ID`, `TPM_DID_VID`, `TPM_RID`) at `0x1000 * l`; CRB locality head and control area (`TPM_LOC_STATE/CTRL/STS`, `CTRL_REQ/STS/CANCEL/START`, `CTRL_CMD_*`, `CTRL_RSP_*`), Linux's names and bits | `regs.rs` |
| TPM 2.0 framing: header, response codes (format zero/one decode, `tpm2_rc_value`, the `RETRY`/`TESTING` rule), `TPM_ALG_*` with Linux's digest sizes, `tpm_buf` as `CmdWriter`/`RespReader` over caller slices, encoders for `Startup`, `Shutdown`, `SelfTest`, `GetRandom`, `PCR_Read`, `PCR_Extend` (empty password session), `GetCapability` (`TPM_PT_*`, `CAP_PCRS`), the iTPM probe command; decoders for each response; the `tpm2_ordinal_duration` table | `wire/` |
| `Tis<M>`: `wait_startup`, `request_locality`/`relinquish_locality` (Winbond settle), `send_data` with the burst count, `dataExpect` checks and the Infineon `stsValid` retry, `recv_data`/`try_recv` with `responseRetry`, the `TPM_RETRY` loops of `tpm_tis_send_main`/`tpm_tis_recv`, `probe_itpm` (an iTPM found here is `itpm_detected()`, kept apart from the configured flags), interrupts left masked (polled) | `tis.rs` |
| `Crb<M>`: `CrbLayout::identify` (`crb_map_io`: wake-up, buffer discovery, the overlapping-buffer and region-coverage rules), `cmdReady`/`goIdle` (`tpm_crb_has_idle`), locality request/relinquish, `crb_send` (clear cancel, copy, fence, `CTRL_START`), `crb_recv`, `crb_cancel`; ACPI start methods as data (`StartMethod`) | `crb.rs` |
| `Controller<X: Interface>` (Linux's `tpm_class_ops` as a trait): `tpm_chip_start`/`stop` with the nesting count, `tpm2_probe` (`identify`), `tpm2_auto_startup` (`tpm2_get_timeouts`, `tpm2_do_selftest`, `Startup(CLEAR)` on `TPM2_RC_INITIALIZE`, field-upgrade detection, `TPM_PT_TOTAL_COMMANDS`), `tpm2_get_pcr_allocation` + `tpm2_init_bank_info`, `tpm_transmit` (save/restore, doubling `RETRY`/`TESTING` back-off to `TPM2_DURATION_LONG`), `tpm_try_transmit` (`cmd_ready`, send, completion poll under the ordinal duration, cancel on timeout, `go_idle` on every exit), `tpm2_get_random` (refill loop), `pcr_read`, `pcr_extend`, `get_tpm_pt`, `self_test`, `startup`, `shutdown` | `ctrl.rs` |
| `DidVid`-keyed vendor policy: `enum tpm_tis_flags` as `flags!`, Infineon/Winbond/STM/Atmel checks, `tpm_tis_req_canceled`, `vendor_timeout_overrides`, the Atmel 1.2 poll range | `quirks.rs` |

There is no `Config::for_pci`: a TPM is an ACPI `MSFT0101` device or a fixed
LPC window, not a PCI function. `Config::LINUX` is the whole default:
`Timeouts::LINUX` (timeouts A..D, the poll intervals, the `tpm_transmit`
back-off, CRB's handshake `Bound`) and `Retries::LINUX` (`TPM_RETRY` = 50
transfer attempts, 5 `GetRandom` refills). The vendor quirks are read
from `TPM_DID_VID` by `Tis::init` itself, once, as `tpm_tis_core_init`
does; what the driver discovers later (the iTPM) is reported separately.

### Linux files covered

* `drivers/char/tpm/tpm_tis_core.c`/`.h`: `wait_startup`, `check_locality`,
  `__tpm_tis_request_locality`, `__tpm_tis_relinquish_locality`,
  `tpm_tis_status`, `tpm_tis_ready`, `get_burstcount`, `wait_for_tpm_stat`
  (polled), `recv_data`, `tpm_tis_try_recv`/`tpm_tis_recv`,
  `tpm_tis_send_data`/`tpm_tis_send_main`, `tpm_tis_req_canceled`,
  `probe_itpm`, `tpm_tis_core_init` (vendor flags, timeouts, interrupt
  capabilities, `TPM_INTF_CAPS` decode), `vendor_timeout_overrides`,
  `tpm_tis_update_timeouts`.
* `drivers/char/tpm/tpm_tis.c`: the x86 LPC window (`TIS_MEM_X86_LPC_BASE`,
  `TIS_MEM_LEN`).
* `drivers/char/tpm/tpm_crb.c`: `crb_map_io`, `crb_map_res` checks,
  `__crb_go_idle`, `__crb_cmd_ready`, `__crb_request_locality`,
  `__crb_relinquish_locality`, `crb_status`, `crb_recv`, `crb_send`,
  `crb_cancel`, `crb_req_canceled`, `tpm_crb_has_idle`, the `ACPI_TPM2_*`
  start methods.
* `drivers/char/tpm/tpm-interface.c`: `tpm_calc_ordinal_duration`,
  `tpm_try_transmit`, `tpm_transmit`, `tpm_transmit_cmd`, `tpm_get_random`
  bounds.
* `drivers/char/tpm/tpm2-cmd.c`: `tpm2_ordinal_duration`, `tpm2_pcr_read`,
  `tpm2_pcr_extend` (no HMAC session), `tpm2_get_random`, `tpm2_get_tpm_pt`,
  `tpm2_shutdown`, `tpm2_do_selftest`, `tpm2_probe`, `tpm2_init_bank_info`,
  `tpm2_get_pcr_allocation`, `tpm2_startup`, `tpm2_auto_startup`,
  `tpm2_get_timeouts`.
* `drivers/char/tpm/tpm-chip.c`: `tpm_chip_start`/`tpm_chip_stop`
  (locality nesting).
* `drivers/char/tpm/tpm-buf.c`, `include/linux/tpm.h`: `tpm_buf` semantics,
  `TPM_HEADER_SIZE`, `TPM2_ST_*`, `TPM2_CC_*`, `TPM2_RC_*`, `TPM_ALG_*`,
  `TPM2_TIMEOUT_*`, `TPM2_DURATION_*`, `TPM_MAX_RNG_DATA`,
  `TPM2_PLATFORM_PCR`, `tpm_buf_append_empty_auth`.

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, concurrency contract, Lifecycle table, kernel wiring
src/regs.rs       TIS and CRB register maps (`hw::regs!` maps, `bitfield!` types)
src/wire/         header.rs rc.rs alg.rs buf.rs cmd.rs resp.rs duration.rs (pure, usable alone)
src/tis.rs        Tis<M: Mmio>: FIFO protocol, locality, vendor flags
src/crb.rs        Crb<M: Mmio>, CrbLayout, CrbRegion, StartMethod
src/ctrl.rs       Interface trait, Controller<X>, Config, Timeouts, Retries (async control path)
src/quirks.rs     DidVid, TisFlags (hw::flags!), vendor tables
src/error.rs      hw::errors!: Wait, Invalid, Unsupported, Fault { Rc, Canceled, Io, BadResponse }; Error = hw::Error<Vocab>
src/proofs.rs     Kani harnesses (cfg(kani))
tests/            scenario, fault and property tests against halos-tpm-model through halos-sim
benches/          criterion data-path benchmark against ArrayMmio
```

```text
Controller<X: Interface>   one per TPM; owns the interface, Config, locality nesting count,
  │                        TPM 2.0 flag, timeouts in force, PCR bank allocation
  ├─ new / init / start / stop / identify / auto_startup / get_pcr_allocation   async control path
  ├─ transmit / transmit_cmd                                                 any command in the caller's buffer
  └─ get_random / pcr_read / pcr_extend / get_tpm_pt / self_test / startup / shutdown

Tis<M: Mmio> | Crb<M: Mmio>   the register interface inside it
  data path (sync, #[inline], never waits):
  ├─ Tis::status / burst_count_now / write_fifo / read_fifo / ready / go
  └─ Crb::status / copy_to_cmd / copy_from_rsp

the command/response buffer   &mut [u8] (Linux's TPM_BUFSIZE = 4096) the caller passes to every
                              command; the response overwrites it in place
```

One command is in flight at a time by construction (the buffer and the
controller are borrowed for the call), which is what `tpm_mutex` gives Linux.
The only fence is CRB's `wmb()` between filling the command buffer and
`CTRL_START`, issued by the driver as `Fence::DmaWrite`.

## Verification

Tiers per `ARCHITECTURE.md`. T0 (forbid unsafe, pedantic clippy clean,
wasm32 and `x86_64-unknown-none` builds) holds for the whole crate.

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::header` | T3 | proptest round trip; Linux's `Startup` bytes; Kani `header_roundtrip` (all tags, lengths, codes; short input rejected) |
| `wire::rc` | T3 | proptest against `tpm2_rc_value`; Kani `rc_decode` (format one/zero, `is_retryable` = `tpm_transmit`'s test for every code and command) |
| `wire::duration` | T3 | proptest against a linear search; Kani `ordinal_duration_is_the_table` |
| `wire::buf` | T3 | proptest append/read round trip; Kani `cmd_writer_bounds`, `resp_reader_bounds` |
| `wire::cmd` | T3 | `tests/wire.rs` proptests of every encoder against an independent byte model at every buffer size (exact bytes or `Overflow { need, have }`); Linux encodings; Kani `small_encoders`, `pcr_select_one_bit` |
| `wire::resp` | T3 | `tests/wire.rs` proptests of `pcr_read`, `tpm_pt`, `pcr_allocation` (against a model of `tpm2_get_pcr_allocation`) and every truncation; Kani `get_random_clamp`, `tpm_pt_decode`, `pcr_read_decode`; for `pcr_allocation` one proof per step, so responses of any length are covered: `pcr_allocation_bounds` (the count), `pcr_selection_decode`, `pcr_bank_add` |
| `wire::alg` | T3 | proptest of `digest_size`/`Digest`; Kani `digest_sizes` |
| `regs` | T3 | unit tests against Linux values; Kani `register_decodes` (`check_locality`, invalid-status filter, burst count, interrupt mask) |
| `quirks` | T3 | unit tests; Kani `vendor_policy` (flags per vendor, `tpm_tis_req_canceled` for every status/flag set) |
| `tis` | T2 | 11 TIS scenario tests: attach reads only, `tpm_tis_core_init` register order, probe/auto startup (started and unstarted TPM), locality nesting, `GetRandom` refill, PCR extend/read against real SHA-256, the `TPM_STS` write order of a transmit, TPM 1.2 rejection, register widths |
| `crb` | T2 | 7 CRB scenario tests: `crb_map_io` layout (shared and separate buffers, bad layouts), init declines a memory-mapped start, `crb_send`/`crb_recv` sequence, locality hold, PCRs and random, firmware start methods |
| `ctrl` + faults | T2 | 20 fault tests: never ready (TIS timeout B, CRB `cmdReady`), burst count stall (timeout A, recovery once cleared), locality denied at init and at start (TIS timeout A, CRB), oversize/undersize response retried then rejected, `RETRY` back-off, `TESTING` except for `SelfTest`, never completes → cancel at the ordinal duration (TIS `commandReady`, CRB `CTRL_CANCEL` then `goIdle`), aborted command → `Canceled` on Winbond / timeout elsewhere, CRB cancel by another agent, `goIdle` timeout ignored (an `Event::Ignored`) not reported, CRB relinquish timeout, `dataExpect` stuck → `TPM_RETRY` exhausted (and the iTPM workaround), CRB error bit, field-upgrade and failure modes, device vanished before init / during start / before a command, and while one executes (`Gone` at the next poll, not at the duration) on both interfaces |
| whole stack | T2+ | 2 property tests (`GetRandom` of any length over any burst count on TIS and CRB; PCR extend chains); runs under `wasmtime` (`tpm_wasm_demo`) and against QEMU `tpm-tis` + `swtpm` (`boot-qemu-x86`, `tpm_startup_random_extend`: probe, self test, 4 PCR banks, `GetRandom`, `TPM_PT_MANUFACTURER`, PCR 16 extend in every bank, `Shutdown`) |
| `probe` audits | T2 | `tests/audit.rs`: `audit::fences` and `audit::sync` clean over bring-up (init, start, probe, auto startup, PCR allocation) and a `GetCapability` on TIS (against `regs::TIS`) and CRB (empty map: every write a doorbell); every `CTRL_START` write directly follows a `Fence::DmaWrite` (`crb_send`'s `wmb()`); `probe::Faulty` + `GoneAfter { accesses: k }` for every `k` of attach, bring-up and the first command on both interfaces (324 TIS / 166 CRB accesses, exhaustive) and of the probe handshakes alone (TIS init, CRB `crb_map_io` with and without a head): `Gone` or the intact result, never a timeout, a cancel or an all-ones decode |

* Tests: 87 (`halos-tpm` 28 unit + 54 integration across `tis`/`crb`/`faults`/`audit`/`prop`/`wire`/`send`; `halos-tpm-model` 5). Fault tests assert the `hw` wait events (`tpm: wait CrbLocality timed out ...`) rather than driver log lines.
* Kani: `scripts/kani.sh -p halos-tpm` → 16 harnesses, 16 verified, 0 failures.
* Miri was not run separately; the crate has no `unsafe`.
* T4 (register-trace equivalence with Linux) is not claimed: the scenario
  tests assert Linux's *ordering*, but no Linux trace was captured.

## Performance

Measured before cohesion pass 4 and not re-run since.

`cargo bench -p halos-tpm --bench datapath`, `ArrayMmio`, release profile,
x86_64, one core, no device:

| Benchmark | Time | Meaning |
|-----------|------|---------|
| `tis_status_read` | 1.57 ns | one `TPM_STS` byte read and the invalid-status filter |
| `tis_burst_count_read` | 1.21 ns | one `TPM_STS` dword read, bits 8..24 |
| `tis_fifo_write_32` | 1.57 ns | 32 bytes into `TPM_DATA_FIFO` (32 byte stores) |
| `tis_fifo_read_32` | 1.38 ns | 32 bytes out of `TPM_DATA_FIFO` |
| `crb_copy_to_cmd_32` | 4.07 ns | 32 bytes into the CRB command buffer (8 dword stores) |
| `crb_status_read` | 1.23 ns | `CTRL_START` read as Linux's status |
| `header_encode_decode` | 5.80 ns | a 10-byte header out and back |
| `rc_decode` | 4.52 ns | response code value and retry decision |
| `ordinal_duration` | 4.95 ns | the duration table lookup |
| `cmd_pcr_read_encode` | 5.63 ns | a whole `PCR_Read` command into a buffer |

Control futures (`tests/send.rs`, over `NopHal` and a zero-sized `Send + Sync`
register type; each is `Send`): `init` 480 bytes, `identify` 1896,
TIS `transmit` 1824, CRB `transmit` 1368, CRB `auto_startup` 1608.
A `Sync` register type is needed for `Send` futures, since the
interface is borrowed shared across sleeps.

A real TPM is slow: the LPC bus takes about 1 µs per FIFO byte and commands
take milliseconds, so the driver's own work is noise next to the device's.
These numbers show that no layer adds a call, bounds check or formatting
to the data path.

## Integrating

Implement `hw::Mmio` over the TPM's register window and `hw::Sleep` +
`hw::Barrier` + `hw::Diag` (monotonic clock, sleep, fences, optional
logging and events). Then:

1. **TIS** (ACPI `MSFT0101`/`PNP0C31` with a FIFO, or the fixed LPC window
   `regs::TIS_MEM_X86_LPC_BASE`, `TIS_MEM_LEN` bytes): `Tis::new(mmio)`.
   **CRB** (ACPI `TPM2` table start method 7, or 2/8/11/13/15 whose firmware
   start is yours): `CrbLayout::identify(hal, &Config::LINUX, &regs,
   CrbRegion { .. }, start)` then `Crb::new(regs, layout, start, is_msft0101)`.
2. `Controller::new(xport, Config::LINUX)` (writes nothing), `init`,
   `start`, `identify` (refuses TPM 1.2 with `Unsupported::Tpm1`),
   `auto_startup`, `get_pcr_allocation`.
3. Around each use, `start` / `stop` (Linux's `tpm_try_get_ops` /
   `tpm_put_ops`); pass one 4096-byte buffer to every command.
4. At shutdown: `start`, `shutdown(StartupType::State)`, `stop`.

The caller owns: the register mapping (uncached), the command buffer, any
interrupt (the driver polls; Linux's interrupt path only shortens the same
polls), ACPI `_DSM`/SMC/FF-A start calls for those CRB start methods, the
event log and PPI.

## Known gaps

* TPM 1.2 (`tpm1-cmd.c`) is detected and refused; no 1.2 command set.
* No HMAC/encrypted sessions (`tpm2-sessions.c`): `GetRandom` and
  `PCR_Extend` run unsalted, as Linux with `disable_pcr_integrity`.
* No resource manager (`tpm2-space.c`), character device, event log,
  PPI, `hwrng` registration, sysfs, or suspend/resume (`tpm_pm_suspend`).
* Interrupts: poll-only, so there is no `IrqHandle`. `TPM_INT_ENABLE` is
  left with global enable clear and the supported sources recorded; there
  is no interrupt test (`tpm_tis_probe_irq`) and no IRQ-driven wait (an
  interrupt would only shorten the same polls, which a `Sleep` that returns
  early on the TPM's interrupt already gives).
* `Controller` has no `State` enum (and so no `staged!`): its lifecycle is
  the locality nesting count and the identify result, which the accessors
  report.
* Timeouts A..D stay plain limits rather than `Bound`s: Linux pairs each
  with different poll intervals depending on the wait.
* CRB start methods other than the plain `CTRL_START` (ACPI `_DSM`, ARM
  SMC, FF-A, Pluton) are modelled as data and returned as
  `Unsupported::StartMethod` where the firmware call is needed; Intel PTT's
  quirks beyond the `cmdReady` wake-up are not included.
* SPI/I2C TIS transports (`tpm_tis_spi*`, `tpm_tis_i2c*`, vendor I2C
  drivers) are not covered: only MMIO.
* QEMU covers TIS only; CRB has been run against `halos-tpm-model` alone.
* `tpm2_get_cc_attrs_tbl` (command attribute table) is not read; the
  `TPM_PT_TOTAL_COMMANDS` count is reported.
* Surprise removal is detected where Linux does not: the completion poll
  of `tpm_try_transmit` reads `TPM_DID_VID` / `CTRL_STS` when the status
  is not complete, `crb_recv` and `tpm_tis_core_init` re-check after their
  last unguarded reads (one extra register read per poll or response).
