# halos-rmi4

A pure, verified, `no_std` driver for touchpads that speak Synaptics'
Register Mapped Interface, version 4 (RMI4), over an SMBus: most ThinkPads
of the years from 2014 on, and other laptops. It is the hardware knowledge
of Linux `drivers/input/rmi4` as plain values, without the kernel: no input
device, no serio port, no IRQ domain. No allocation, no locks, no atomics,
no `unsafe`.

It is a **client** driver: generic over `B: i2c::Smbus` handed in by `&mut`
on every call. On a laptop the adapter is `halos-i2c-i801`. Such a pad
begins as a PS/2 mouse; `halos-i8042`'s `synaptics` recognises it and
silences it there before this driver has it.

**Model-only** in this repository: QEMU emulates no such pad. The device side
is `drivers/input/rmi4/model`, an `i2c_model::Target` written from Linux.

## Scope

| Implemented | Where |
|-------------|-------|
| The mapping table of the SMBus protocol (`rmi_smb_get_command_code`): eight entries, reused for the same address and count, replaced in turn | `wire/map.rs` |
| Register reads and writes in blocks of up to 32 bytes, protocol versions 2 and 3 (`rmi_smb_read_block`, `_write_block`, `_enable_smbus_mode`) | `link.rs` |
| The page description table (`rmi_scan_pdt`), interrupt numbering, the bootloader check | `wire/pdt.rs`, `ctrl.rs` |
| F01: control, doze registers, status, name, firmware number (`rmi_f01_probe`, `_config`, `_attention`, `_suspend`, `_resume`) | `wire/f01.rs`, `ctrl.rs` |
| F03: the port for a PS/2 device behind the pad (`rmi_f03_initialize`, `_pt_open`, `_pt_write`, `_attention`) | `wire/f03.rs`, `ctrl.rs` |
| F11: every optional query in its place, size, contacts (`rmi_f11_get_query_parameters`, `_finger_handler`) | `wire/f11.rs`, `ctrl.rs` |
| F12: register descriptors read byte by byte, tuning, resolution, contacts with the pad's own palm flag (`rmi_read_register_desc`, `rmi_f12_read_sensor_tuning`, `_process_objects`) | `wire/f12.rs`, `ctrl.rs` |
| F30 and F3A: which pins are buttons, which of those the pointing stick's (`rmi_f30_map_gpios`, `rmi_f3a_map_gpios`) | `wire/gpio.rs`, `ctrl.rs` |
| `Rmi4`: `start`, `attention`, `look`, `pass_*`, `suspend`, `resume`; `State` through `lifecycle::enter` | `ctrl.rs` |
| `Error<E>`: `Gone` for a pad that does not answer its address, `Unsupported`, `Device(Fault<E>)` | `error.rs` |

### Linux files covered

`drivers/input/rmi4/{rmi_smbus,rmi_driver,rmi_f01,rmi_f03,rmi_f11,rmi_f12,rmi_f30,rmi_f3a,rmi_2d_sensor}.c`
and the platform data of `synaptics_create_intertouch()`
(`drivers/input/mouse/synaptics.c`).

Deviations, each deliberate:

* **One scan.** Linux goes through the page description table three times
  (reset, count interrupts, create functions) and reads the protocol version
  twice. Here both happen once.
* **F11's controls go back to the controls.** `rmi_f11_config()` passes the
  query base to `f11_write_control_regs()`; the same write in
  `rmi_f11_initialize()` has the control base. Here both have.
* **F01's interrupts are heard** if the pad enables them. In Linux nothing
  adds them to `fn_irq_bits`, so a pad that restarts is not noticed.
* **A pad that has restarted** also loses its mapping table here
  (`rmi_driver_reset_handler()` leaves the table as it was). The attention
  that says so may itself fail because of that: `look` begins with an empty
  table and reads everything.
* **F12's data is read only up to the end of the contacts.** Linux reads
  every data register the pad describes.
* A short block read gives zeros for what is missing, as in Linux.

## Layout and ownership

```text
caller owns: the adapter B: Smbus (by &mut per call), the Host Notify, the PS/2 side of the
             pad and its reset, the PS/2 protocol of the device behind it
Rmi4         Link (address, mapping table), Config, what each function is, interrupt masks, State
  ├─ new(client, cfg)          attach: no bus access
  ├─ start                     reset delay, version, scan, read and configure every function
  ├─ attention / look          -> Report { touches, buttons, passed, restarted }
  ├─ pass_open / _close / _write
  └─ suspend / resume
wire::*      pure decoding, usable without the driver
```

Concurrency: every operation takes `&mut self` and `&mut B`. There is no DMA
and so no fence.

## Verification

Tiers per `ARCHITECTURE.md`. T0 holds for the whole crate.

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::map` | T3 | Kani `an_entry_serves_its_transfer`, `the_table_finds_what_it_has`; proptest `the_mapping_table_never_lies` (any sequence of transfers, some of them failing, against a model of the pad's table) |
| `wire::pdt` | T3 | Kani `a_page_keeps_its_functions`, `masks_are_total`; proptest `a_table_entry_reads_back` |
| `wire::f03` | T3 | Kani `the_queue_fits` |
| `wire::f11` | T3 | Kani `f11_queries_end`, `f11_contacts_are_total`; proptest `f11_queries_end_within_reach`; unit tests with every optional query |
| `wire::f12` | T3 | Kani `a_structure_takes_any_bytes` (one byte in any state, which leads to such a state again), `the_next_register_is_there`; proptest `structures_are_read_as_linux_reads_them` against a transcription of Linux's loop |
| `wire::gpio` | T3 | Kani `f30_controls_fit`, `buttons_are_low`; proptest `f30_controls_fit` |
| `ctrl`, `link` | T2 | 14 scenarios for both generations (F11 with F30, F12 with F3A): attach touches nothing, identity and size, only the pad's address is used, fingers, palms, buttons, the port, reuse of the mapping table, a restart, sleep and wake, refusals, bus errors, and a start that fails at each of its transfers and is repeated; proptest `random_fingers_through_the_whole_stack` |
| the whole path | T2 | `tests/audit.rs`: over `halos-i2c-i801` and its model, fence and sync audits clean; the controller's registers gone after the first 300 and then every seventh access of the bring-up: `Gone`, or the intact result |

Futures (`tests/send.rs`, over `halos-i2c-i801`): `start` 1720 bytes,
`attention` 1400 bytes, both `Send`. The benchmark
(`benches/datapath.rs`) is compiled by the gate; no numbers are recorded.

## Known gaps

* Not run on a real pad from this repository.
* Only the SMBus transport; no RMI4 over I2C, SPI or HID.
* No relative reports (F11 and F12 pads that cannot say where the fingers
  are), no F21, F34 (firmware update), F54 and F55 (diagnostics), no lamps
  of F30, no change of palm detection, dribble, thresholds or doze times:
  what the pad has is read and written back, as Linux does where its
  platform data says nothing.
* `rmi_smb_probe()`'s check whether something answers the address is the
  version read here; no other address is ever used.
