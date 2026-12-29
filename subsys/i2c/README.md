# halos-i2c

The I2C/SMBus core every I2C adapter and client driver in this workspace
shares: the vocabulary of Linux `include/linux/i2c.h` and
`include/uapi/linux/i2c.h`, the adapter traits (`struct i2c_algorithm`),
the `i2c_smbus_*` client helpers, SMBus PEC and the SMBus-over-I2C
emulation of `drivers/i2c/i2c-core-smbus.c`. `#![no_std]`, no allocation,
no `unsafe`, depends only on `halos-hw`.

It is a crate of its own rather than a `halos-hw` module because it is not
tiny (message model, two traits, client helpers, emulation) and only the
I2C family needs it; `halos-hw` stays the substrate every driver needs.

## Scope

| Implemented | Where |
|-------------|-------|
| `Addr`: 7- or 10-bit (the `I2C_M_TEN` flag is part of the value), `i2c_check_addr_validity`, `i2c_check_7bit_addr_validity_strict`, the wire address byte (`i2c_8bit_addr_from_msg`, the 10-bit `11110xx` prefix) | `addr.rs` |
| `Msg`/`Buf` (`struct i2c_msg`; direction is the buffer's type), `MsgFlags` (`I2C_M_*` bit-compatible, plus `I2C_CLIENT_PEC` as Linux passes it), `Func` (`I2C_FUNC_*` bit-compatible, the composite `SMBUS_EMUL`/`SMBUS_EMUL_ALL`), `linux_flags()` | `msg.rs` |
| `Xfer`, `Protocol` (Linux's numbers), `ReadWrite`, `Data` (`union i2c_smbus_data`), `check` (`__i2c_smbus_xfer`'s block-length check), `crc8_step`/`pec`/`msg_pec` (`i2c_smbus_pec`) | `smbus.rs` |
| `Adapter` (error type + `functionality`), `I2c::transfer` (`master_xfer`), `Smbus::smbus_xfer` (`smbus_xfer`), both async and generic over the caller's `H: Sleep + Diag` (no `Barrier`: no adapter publishes memory); `Client` (`struct i2c_client`'s address and PEC flag) with `quick`, `read_byte`/`write_byte`, `read/write_byte_data`, `read/write_word_data`, `process_call`, `read/write_block_data`, `block_process_call`, `read/write_i2c_block_data`, `read_i2c_block_data_or_emulated`, `write_read`/`send`/`recv` | `bus.rs` |
| `emulate::plan`/`finish` (`i2c_smbus_xfer_emulated` split around the transfer: message layout, PEC append/check, result copy), `Emulated<B>`: any `I2c` as an `Smbus` | `emulate.rs` |
| Optional `batch::Sequencer` for a single hardware submission of writes and delays, optionally starting on an external event | `batch.rs` |
| `ErrorKind` (one per Linux I2C fault code, with `is_retryable()`), `BusError` (every adapter error implements it; `bus_kind()`), `FaultKind` (an adapter's `hw::errors!` `Fault` names its class, and its `hw::Error` is a `BusError`) | `error.rs` |

`subsys/i2c/model` is the test-side counterpart: the event-level
`Target` trait (QEMU's `I2CSlaveClass` shape), `TargetBus`, an SMBus
`Eeprom` with QEMU `smbus_eeprom` semantics, `CrcEcho` (a target that is
PEC-correct for any protocol) and `SimI2c`, an ideal `I2c` adapter with
the model conventions: `ModelConfig` + `config()`, `inject(Fault::Fail
{ kind, times })` and `vanish()` (through `sim::Presence`; every
transfer then fails with `ErrorKind::Gone`).

`i2c_model::PauseAfter::new(bus, nth)` holds the selected successful
completion for cancellation tests. Count from one. A failed call consumes
no slot. Use `PauseAfter::every(bus, delay)` to delay completions on the
virtual clock. Both support I²C, masked writes and SMBus operations.

### Linux files covered

* `include/uapi/linux/i2c.h`: `struct i2c_msg` flags, `I2C_FUNC_*`,
  `I2C_SMBUS_*`, `union i2c_smbus_data`.
* `include/linux/i2c.h`: `struct i2c_algorithm` (`master_xfer`,
  `smbus_xfer`, `functionality`), `i2c_8bit_addr_from_msg`,
  `I2C_CLIENT_PEC`.
* `drivers/i2c/i2c-core-smbus.c`: `crc8`, `i2c_smbus_pec`,
  `i2c_smbus_msg_pec`, `i2c_smbus_add_pec`, `i2c_smbus_check_pec`, every
  `i2c_smbus_*` helper, `i2c_smbus_xfer_emulated`, the argument check of
  `__i2c_smbus_xfer` (its retry loop lives in each adapter, which knows its
  own retries and timeout).
* `drivers/i2c/i2c-core-base.c`: `i2c_check_addr_validity`,
  `i2c_check_7bit_addr_validity_strict`.
* `Documentation/i2c/fault-codes.rst`: `ErrorKind`.

## Layout and ownership

The adapter is the caller's value and is passed to every client call as
`&mut B`; a `Client` is plain data. The bus lock Linux takes in
`i2c_transfer` is that `&mut`. No lock, atomic or interior mutability.

For adapters with a hardware sequencer, `batch::Write` describes
one complete message with a STOP and a post-write delay. Call
`Sequencer::check_batch` for preflight without any bus operation.
`Sequencer::batch` revalidates and awaits the whole sequence. The
adapter defines the trigger, storage limits, watchdog and cancellation
recovery. See [Qualcomm CCI](../../drivers/i2c/qcom-cci) for a camera
line trigger following Linux `cam_cci_data_queue`.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `addr` | T3 | unit test; proptest `addresses_follow_linux`; Kani `addr_wire_byte` (every 7- and 10-bit value, both directions) |
| `smbus` (PEC, `check`, `Data`) | T3 | unit tests (CRC-8/SMBUS check value 0xF4); proptests `pec_is_the_textbook_crc`, `data_blocks_round_trip`; Kani `crc8_is_the_smbus_crc` (every state × byte against the textbook CRC), `check_block_lengths` |
| `emulate` | T3 | unit tests (byte data, word write with PEC, block read with PEC, bad PEC, count 33); proptests `emulated_smbus_matches_reference` (every helper over `SimI2c` against a reference EEPROM), `emulated_pec` (reads against `CrcEcho`, write PEC position and value, no PEC on I2C block); Kani `emulate_plan_fits` (every protocol/direction/PEC/length: buffers fit, layout invariants), `emulate_finish_is_total` (any count byte and PEC: no panic, count > 32 refused) |
| `bus` (`Client`) | T2 | the property tests above, and every scenario in `halos-i2c-i801` runs through `Client` |
| `error` (`BusError` over `hw::Error`) | T1 | unit test `shared_shape_classifies` (each kind, a `FaultKind` fault) |

* The driver has 17 tests (10 unit and 7 integration), plus 6 in
  `halos-i2c-model` including masked updates, cancelled SMBus writes
  and delayed reads. Run Miri with `PROPTEST_CASES=4`.
* Kani: `scripts/kani.sh -p halos-i2c` → 5 harnesses, 5 verified, 0 failures (about 10 s).

## Performance

`cargo bench -p halos-i2c --bench codec`, release, x86_64. Measured before
cohesion pass 4; not re-run since:

| Benchmark | Time |
|-----------|------|
| `pec_34_bytes` (bitwise CRC-8 over a maximal block with PEC) | 27 ns |
| `emulate_read_word_plan_finish` | 9.3 ns |
| `emulate_block_write_pec_plan` (32-byte block, PEC appended) | 37 ns |

A 34-byte block takes about 3 ms on a 100 kHz bus; a table-driven CRC was
not worth its 256 bytes.

## Errors without errno

`ErrorKind` is the I2C fault class a client sees; the crates never produce
an errno. A Linux-style glue layer that must hand one up maps the class
itself (`Documentation/i2c/fault-codes.rst`):

| `ErrorKind` | errno |
|-------------|-------|
| `NoAck` | `-ENXIO` |
| `DataNak`, `Io` | `-EIO` (DesignWare: `-EREMOTEIO` for any NOACK) |
| `ArbitrationLost` | `-EAGAIN` |
| `Timeout` | `-ETIMEDOUT` |
| `Pec` | `-EBADMSG` |
| `Protocol` | `-EPROTO` |
| `Busy` | `-EBUSY` |
| `Unsupported` | `-EOPNOTSUPP` |
| `Invalid` | `-EINVAL` |
| `Overflow` | `-EMSGSIZE` |
| `Gone` | `-ENODEV` |

An adapter's error is `hw::Error<Vocab>`: `Timeout`, `Gone`, `Invalid` and
`Unsupported` classify the same for every adapter, `Device(fault)` by the
adapter's `FaultKind`. (The method is `bus_kind()`, not `kind()`: an
`hw::Error` already has `kind()`, the cross-driver `hw::error::Kind`.)

## Known gaps

* No adapter registry, bus numbering, `i2c_client` binding, multiplexers
  (`i2c-mux`), SMBus Alert (`i2c-smbus.c` ARA), target (slave) mode or
  `I2C_FUNC_SLAVE` backends.
* `I2C_SMBUS_I2C_BLOCK_BROKEN` (6) is not offered.
* `Client::write_read` and friends report all-or-nothing; Linux's partial
  message count is not surfaced.
