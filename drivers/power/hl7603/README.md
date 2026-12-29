# halos-hl7603

HL7603 and HL7603A bypass boost converter. It passes the battery through
and boosts when the battery falls below the target voltage. This is a new
crate because no existing converter driver has its registers.

## Scope

Identity, the boost control correction, output voltage from 2.85 to 4.4 V,
current limit from 4 to 8.5 A, switching mode and status.

## Linux files covered

Upstream Linux has no driver. The reference is
`oplus/kernel/charger/v2/charger_ic/oplus_hal_hl7603.c` in the OnePlus
SM8850 kernel modules release: `hl7603_hardware_init`,
`check_boost_control_twice`, `oplus_set_byb_vout` and
`oplus_get_byb_status`. No vendor text is copied.

## Layout and ownership

[`wire`](src/wire.rs) has the setpoint codes and status, and
[`ctrl`](src/ctrl.rs) the transactions. The caller lends the I²C adapter
and chooses the voltage, its ceiling and the current limit.

## Safety

- Setpoints that are not exact, out of range or above the ceiling are
  refused before any write. The vendor driver rounds and clamps.
- Every setting is read back. The vendor driver logs a mismatch.
- A chip whose backflow bit stays set after two attempts does not start.
- Test mode is closed even when the write inside it fails, and `start`
  closes one that a cancelled call left open.
- Any status except the two healthy patterns is a fault.
- The output stays on after an error or `stop`, because it supplies a
  running load.

## Integrating

1. Create the `Controller` with the board's voltage, ceiling and limit.
2. Call `start` after power-up and after any error or cancellation.
3. Use `set_output` to change the voltage and poll `status`.

## Verification

Model-only. No phone was used.

| Tier | Coverage |
| --- | --- |
| T1 | [One property test](tests/driver.rs): setpoint codes against a table |
| T2 | Eight scenarios in [driver](tests/driver.rs) and [audit](tests/audit.rs): both variants, correction, failed writes, limits, faults, removal, cancellation |
| T3 | [Three Kani proofs](src/proofs.rs): setpoint codes and status |

Removal is swept over all 452 register accesses of the real `qcom-cci`
adapter with clean fence and sync audits. Debug x86-64 futures are 1088, 992
and 920 bytes for start, set_output and status. All are `Send`.

## Known gaps

- The OnePlus 15 describes this chip as `oplus,satellite_hl7603` with
  `oplus,hl7603_vout_voltage = <0x21>`. No driver for that binding is
  published, and 0x21 is outside the output codes used here. The meaning
  of the property is unknown, so the caller must choose the voltage.
- The ID strap that selects between fitted parts and the FPGA reset path
  are board policy and left out.
- The vendor driver writes 0x68 to the configuration register for pulse
  skipping. The meaning of its other bits is unknown.
