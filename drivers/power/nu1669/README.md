# halos-nu1669

NuVolta NU1669 wireless power receiver. It charges through a regulator or
a direct path and can transmit to another device. The OnePlus 15 has it on
I²C at 0x36. This is a new crate because the chip's shared-memory firmware
protocol has nothing in common with `halos-ra9530`.

## Scope

Identity, output voltage, measurements, transmitter profile, direct path,
events, in-band packets, foreign object coefficients, reverse transmission
and programming of the chip's memory with an image from the caller.

## Linux files covered

Upstream Linux has no driver. The reference is
`oplus/kernel/charger/v2/wireless_ic/oplus_hal_nu1669.{c,h}` in the
OnePlus SM8850 kernel modules release. No vendor text is copied.

| Vendor function | API |
| --- | --- |
| `nu1669_ic_fw_is_valid`, `nu1669_checksum_fw` | `start`, `transmit`, `program` |
| `nu1669_set_vout`, `nu1669_get_*`, `nu1669_get_power_cap` | `set_output`, `sample`, `profile`, `Profile::class_mw` |
| `nu1669_set_direct_charge_enable` | `direct`, `regulated` |
| `nu1669_event_process` | `service` |
| `nu1669_send_msg`, `nu1669_send_match_q`, `nu1669_epp_send_match_q`, `nu1669_set_fod_parm`, `nu1669_set_silent` | `send`, `set_reference`, `set_fod`, `silence` |
| `nu1669_set_tx_start`, `nu1669_set_tx_enable` | `transmit`, `ping` |
| `nu1669_upgrade_firmware`, `write_mtp_*` | `program` |

## Layout and ownership

[`wire`](src/wire.rs) has the shared structure, events, limits and packets.
[`ctrl`](src/ctrl.rs) owns the command buffer and power paths, and
[`firmware`](src/firmware.rs) the programming sequence. The caller lends
the I²C adapter and the RX enable GPIO. It owns the interrupts, the boost
supply, firmware image, coefficients, limits and charge curve.

## Safety

- `service` cuts power on every receiver or transmitter protection flag
  and on an unreadable flag word. The vendor driver only reports most of
  them. The rectifier clamp is an event, as in the vendor driver.
- `supervise` cuts power when a voltage, current or temperature is above
  the caller's limit, missing or unreadable, or when the bus fails.
  `direct` runs the same check before it closes the path.
- RX enable is released before any I²C traffic, so a dead bus or stuck
  firmware cannot keep the receiver on.
- The transmitter has no such pin. It counts as stopped only when the
  firmware took the command. Otherwise the call returns
  `Fault::Unconfirmed` and the caller must remove the boost supply.
- The vendor driver writes into a command buffer that stays busy. This
  driver times out, except for a transfer that it began itself and that a
  cancelled call left untriggered.

## Integrating

1. Fill `Limits` from the board data and create the `Controller`.
2. To update, stop both paths, set the boost supply to 5.5 V, wait 100 ms,
   call `program`, then remove the supply.
3. On the connect interrupt call `start`. Route the event interrupt to
   `service` and call `supervise` on a timer.
4. Raise the output with `set_output`, then call `direct`. Go back with
   `regulated`.
5. To transmit, turn the boost supply on, then call `transmit` and `ping`.
   An ended transfer is reported as a trip, so restart it if wanted.
6. Call `shutdown` on disconnect, and after a cancelled call. After
   `Fault::Unconfirmed` remove the supply and call `power_removed`.

## Verification

Model-only. No phone was used.

| Tier | Coverage |
| --- | --- |
| T1 | [One property test](tests/wire.rs): limits against a plain comparison |
| T2 | 22 scenarios in [paths](tests/paths.rs), [firmware](tests/firmware.rs) and [audit](tests/audit.rs): every limit, each of the 32 flags, silent chip, removed adapter, failed GPIO, welded path, stuck buffer, failed acknowledge, cancellation, interrupted programming |
| T3 | [Four Kani proofs](src/proofs.rs): limits, protection flags, power class, packets |

Removal is swept over all 699 register accesses of the real `qcom-cci`
adapter with clean fence and sync audits, and RX enable ends released at
each one. Debug x86-64 futures are 1464, 1576, 1464, 1504, 1344 and 1448 bytes for start, direct,
supervise, service, shutdown and program. All are `Send`.

## Known gaps

- The unit of the junction reading is not stated in the source, so the
  limit is compared with the raw value.
- While transmitting, protection relies on the chip's flags. The driver
  does not compare measurements, because the source gives no limits.
- Standby receiver detection, the BPP toggling of RX enable, the insert
  disable and mode switch GPIOs and bridge readings are not implemented.
- The size of the program memory is not in the source. The image length is
  checked for shape only.
- On the OnePlus 15 the boost supply is controlled through the charger
  firmware, and `halos-qcom-pmic-glink` does not offer it.
- The authentication with OnePlus transmitters, fast charging strategy and
  coil alignment are policy in `oplus_chg_wls.c` and are left out.
