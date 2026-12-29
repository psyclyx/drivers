# halos-slg51002

I²C driver for the eight-channel SLG51002 camera PMIC. One controller
owns the LDOs, mux-controlled GPIOs, sequence triggers, interrupt masks
and power transitions. No allocation, unsafe code or kernel is required.

## Scope

* Detect the product pattern, clear boot history and read independent
  MINV and MAXV limits on each LDO. Apply revision AA current and trim
  settings, followed by optional checked volatile overrides.
* Configure voltage, read requested and actual selectors, enable each
  LDO, check status and wait with a caller-supplied watchdog. Detect the
  bypass field on LDO5 and LDO6.
* Drive and sample four GPIOs, select a switch or drive the two matrix
  layouts for sequencing. Encode six resource and timing slots without
  changing neighbouring fields.
* Program current, temperature, matrix and OTP interrupt masks. Read all
  eight rail event triples separately from the system and OTP events.
  A completed triple survives a later failure in the same IRQ worker.
* Enable optional upstream converters, select the chip and assert PU in
  order. Check for active outputs before power-down.

## Linux files covered

| Source | Coverage |
| --- | --- |
| `include/linux/mfd/slg51002.h` | Addresses, channels, pattern IDs, trim and event masks |
| `drivers/mfd/slg51002-core.c` | Probe, protected mode, revision tuning, chip power, fault log and idle interval |
| `drivers/regulator/slg51002-regulator.c` | Voltage groups, fuse clipping, matrix enables, status and IRQ handling |
| `drivers/pinctrl/pinctrl-slg51002.c` | GPIO direction, mux output, pin and sequence control layouts |
| `drivers/regulator/helpers.c` | Voltage conversion through `halos-regulator` |

The regulator worker in the reference has seven LDO event entries plus
the system bank. This driver uses the separate LDO8 event registers from
the header and bounds rail iteration at eight. It checks software test
mode entry and exit and verifies every changed field.

## Layout and ownership

`regs` holds 16-bit register addresses. `wire` resolves channel geometry,
pin mappings, timing fields and event bits. `access` performs I²C and
protected updates. `ctrl`, `pins`, `power` and `irq` share a single
mutable controller. A caller lends an adapter, GPIO controller and
configuration slices, reserves the target address and owns all consumers.
This target has no host MMIO or DMA.

## Integrating

1. Pass the target address and OTP matrix mode to `Config::new`. Use
   `Controller::new` to attach. Supply any required mux, sequencing
   or current settings through `Patch::masked` or `Slot::patches`.
2. Use `power_on` with configured logical `PowerLines`. Alternatively,
   manage supplies externally and call `start` or `start_with` once CS
   is high. Keep overrides available for every new power cycle.
   Use `power_port` with a second transport and a `gpio::Input`
   and `gpio::Output` provider for bus-controlled enable lines. The
   [supply tests](tests/supplies.rs) use an S2MPG15 over ACPM and
   a separate camera adapter. The local GPIO paths use the same
   sequence. Enable lines need readable, configured outputs.
3. In LDO mode, use `set_voltage`, `set_enabled` and `wait_ready`. In
   pin modes, use `configure_pin` and `set_pin` with zero-based offsets.
   Voltage selection is unavailable on bypassed rails and in externally
   controlled mode.
4. In a hard IRQ handler, mask delivery and queue a serialized worker.
   Have it call `take_irq` and drain active causes before unmasking.
   Successful snapshots include earlier completed read-to-clear bursts.
5. Schedule inactivity checks at `idle_deadline`. Call `can_suspend` to
   check output state. Use `suspend` to release PU and optional
   upstream supplies while keeping CS asserted. Wake with `power_on`.
   The driver checks retained outputs, reapplies tuning and rereads
   limits. A busy result preserves active outputs. For removal use
   `power_off` or `stop` and sequence the lines externally. The
   reference CS interval is 10 ms on both assertion and release.
6. After a cancelled or failed modification call `start_with` again
   while powered. This closes any previous protected mode, reapplies
   tuning and rechecks limits. Reconcile each requested output with its
   observed state. A hardware update can be partially applied.
   For interrupted power operations keep the original wiring and
   reconcile the bus before retrying. `power_off` unwinds a partial
   managed start in reverse order. The driver retains the settle
   wait and checks each released line before cutting another supply.

For shared physical regulators, bind a `regulator::demand::Manager`
to `Controller::outputs(ready)` and the I²C transport. Each enabled
aggregate waits for VOUT_OK using that watchdog. Voltage requests
respect the fused selector range and require a programmable LDO.
Bypass and external-control outputs accept enable requests alone.
Load requests are unsupported. Keep the original overrides and all
upstream supplies live through recovery. After interrupted register
programming, recover the bus, repeat `start_with` and call
`Bank::recover` to reapply the last committed aggregate. Quiesce
dependent clients before changing or releasing their constraints.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Wire | T3 | Five properties and five Kani harnesses for pin and slot layout, selector bounds, event masking and isolated updates |
| Control | T2 | Twenty-two scenarios including shared physical votes, readiness rollback, AA and AB, pin and sequence modes, OTP clipping, power, cancellation after unlock and partial event reads |
| Integration | T2 | Seven tests for `Send`, mailbox GPIOs, uncertain supply writes, fence and sync audits and a CCI removal sweep over 1,315 register accesses |

On x86-64 debug with a CCI port over `ZeroMmio` and `NopHal`, start,
set voltage, configure pin, IRQ worker and stop use 1408, 1304, 1320,
968 and 1072 B. With the ACPM supply port, power-on,
suspend and power-off use 1384, 1120 and 1120 B. The `slg51002_wasm_demo` example runs a full LDO8
transaction and drains a current event. Criterion covers voltage mapping
and sequence slot encoding. No benchmark numbers are available.

The shared output demand future uses 1536 B on x86-64 debug with CCI.

## Known gaps

Event handling assumes read-to-clear behavior. An interrupted burst may
have consumed its event byte. After adapter removal or failure of a
supply GPIO, the caller must determine which external power lines remain
asserted. This driver has no OTP programming or persistent storage.
The model checks protocol, timing, GPIO and event behavior. It does not
simulate analogue loads or execute custom logic programmed into the
device. No physical-silicon validation is claimed.
