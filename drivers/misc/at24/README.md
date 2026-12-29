# halos-at24

A bank-aware I²C EEPROM driver. The driver and wire format have no
allocator or kernel dependencies.

## Scope

Standard AT24 capacity and address formats from 24C01 through 24C2048,
including the four-address 24C08. The driver validates ranges before
accessing the bus. It splits transfers at the adapter limit and bank
boundary, and writes at every page boundary. Each programmed chunk is
acknowledged and verified by reading the bytes back.

## Linux files covered

`drivers/misc/eeprom/at24.c` supplies the density table, offset
translation, page clipping, I/O limits, test read and write-cycle
watchdog. This implementation also verifies each chunk and records the
range of a potentially interrupted write. It retries read-side address
NACKs only. An adapter can have its own hardware retry policy.

## Layout and ownership

`wire` holds the checked `Geometry` and computes each target address,
big-endian word-address prefix and maximum safe transfer.
`ctrl::Controller` owns the geometry, state and completed byte count.
The caller lends a bus for each call, owns all the EEPROM's addresses
and supplies storage for the application data. Reserve exclusive access
through a full operation. This target has no DMA, MMIO or IRQ.

## Integrating

1. Supply the lowest target address and capacity to `Config::new`.
   Configure `page_size` if known. The default is one byte. Limit the
   adapter to at most 128 data bytes, leaving room for the prefix on
   writes. Use `read_only` for protected calibration storage.
2. Provide power and any hardware write-protect signal. Call
   `Controller::new` then `start` to test access.
3. Call `read` or `write` with a byte offset. On interruption,
   `completed` counts whole data chunks already confirmed. If the
   controller reports `State::Uncertain`, call `start` to wait for the
   affected bank and recheck the whole indicated range. No interrupted
   write is replayed by the driver.
4. Finish `stop` before removing the supply. It waits for a possibly
   outstanding programming operation.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Geometry | T3 | Three properties and four Kani proofs for bank selection, bounds, write lengths and page preservation |
| Control | T2 | Nine scenarios including busy cycles, hardware WP, cancellation, partial writes, 16-bit indices and target disappearance |
| Integration | T2 | Three tests for `Send`, fence and sync audits and removal at every one of 327 CCI register accesses, including NACK recovery |

Using a CCI port over `ZeroMmio` and `NopHal` on x86-64 debug, the
futures for start, read, write and stop occupy 1128, 1184, 1336 and
1176 B. Run `at24_wasm_demo` in `halos-at24-model` to program and read
across a bank boundary. The Criterion target covers chunk selection.
No benchmark numbers are available.

## Known gaps

Only consecutive bank addresses with a power-of-two page size are
supported. Serial-number, MAC-address, SPD access policy, 24C00 aliases
and parts with gaps between bank addresses are outside scope. Model
busy intervals are independent per bank. The driver waits for every
cycle before advancing to another bank. The model covers the bus protocol
without simulating wear, brownout or analogue timing. No silicon or
trace-equivalence validation is claimed.

`nvmem::Reader` and `nvmem::Writer` use the normal bank-aware I²C paths for scalar cells, including fields that span two target addresses.
