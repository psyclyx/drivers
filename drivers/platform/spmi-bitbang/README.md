# SPMI over GPIO

`halos-spmi-bitbang` uses `gpio::Direction` to switch SDATA ownership
within a clock cycle. The Linux reference is the GS
`drivers/spmi/spmi_bit_bang.c` driver and `include/linux/spmi.h`.

| Command | Address | Bytes |
| --- | --- | ---: |
| Register read or write | 5-bit field in command | 1 |
| Extended register | Low byte | 1–16 |
| Extended long register | High byte then low byte | 1–8 |

`wire::Command` checks the SID, address and count before driving pins.
Extended long transfers encode all three bits of the count. The Linux
GPIO implementation masks with `0x05`, which would shorten 3, 4, 7
and 8 byte transfers. Reads clock the complete reply and check each
nine-bit frame for odd parity before publishing bytes. A failed
acknowledgement or parity check returns an error after the final park.

## Integration

1. Configure both pads for GPIO access with interrupts disabled. Supply
   the two `gpio::Line` values and minimum clock half period. The Linux
   fallback is 100 µs. The host needs a scheduler with suitable latency.
   `Command::half_periods` includes arbitration, start, data, ACK and
   park delays. Real elapsed time also includes GPIO and scheduler costs.
2. Create a `Controller` and `start` with both lines released. Borrow a
   `Port` for the duration of the client operation. Its `spmi::Spmi`
   implementation uses long commands. `Port::transaction` also supports
   register and extended commands. Requests stay on one page.
3. Reserve the bus for the caller, including the fixed active-master
   arbitration sequence. Clock edges use synchronous GPIO calls with
   async minimum delays. The controller releases SCLK and SDATA between
   transactions. The target drives SDATA during response and final park.
4. Recover a failed GPIO provider, then call `recover` after a fault
   or cancellation. An interrupted write may have taken effect. Verify
   the target before submitting another request. `stop` releases both
   pads, including after an incomplete transaction.

## Verification

| Tier | Coverage |
| --- | --- |
| T0 | no_std, bare metal, wasm32, clippy and docs |
| T1 | Opcode matrix, spans, frame lengths, parity and bit corruption |
| T2 | Wire-level target, turnaround and timing, missing devices, NACK, parity errors, cancellation before and after a write |
| T2 | Real Exynos pin controller, probe audits and all 967 MMIO removal boundaries |
| T3 | Kani proofs for single-bit error detection, long and short encoding and command sizes |

14 native tests include three properties. Three Kani harnesses pass.
The WASI demo updates one register through a simulated wire peer.
Criterion targets compile. No benchmark numbers recorded.

| 64-bit debug future over the Exynos GPIO driver | Bytes |
| --- | ---: |
| transaction | 440 |
| Peripheral read / write | 528 / 528 |

## Limits

One active master with the fixed arbitration pattern. No ownership
transfer between masters, bus discovery, interrupt handling or
non-register commands. A floating line held high can look like a
valid all-ones data frame. Check target identity where available.
`spmi_bitbang_model::Model` decodes falling edges and drives data and
ACK through the pin API. It splits extended requests above eight bytes
between two `spmi_model::TargetBus` accesses. No analogue timing model
or physical validation.
