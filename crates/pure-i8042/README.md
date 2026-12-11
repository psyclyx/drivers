# pure-i8042

A pure, verified, `no_std` driver for the i8042 keyboard/mouse controller and
the PS/2 devices behind it. It is the hardware knowledge of Linux
`drivers/input/serio/i8042.c` (controller), `libps2.c` (the PS/2 command
protocol), `drivers/input/keyboard/atkbd.c` (AT keyboards) and
`drivers/input/mouse/psmouse-base.c` (PS/2, IntelliMouse and Explorer mice)
expressed as state machines over plain data, with every effect on the world
behind a trait the caller implements. No allocation, no locks, no atomics, no
`unsafe`, no DMA.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the model under `wasmtime`
(`crates/pure-i8042-model/examples/i8042_wasm_demo.rs`).

## Scope

| Implemented | Where |
|-------------|-------|
| Registers with Linux names: data / command-status offsets (`I8042_DATA_REG`, `I8042_COMMAND_REG`), `I8042_STR_*` and `I8042_CTR_*` as `bitfield!` types, `I8042_CTL_TIMEOUT`, `I8042_BUFFER_SIZE`, `I8042_NUM_MUX_PORTS` | `regs.rs` |
| The command word (`opcode \| params << 12 \| results << 8`) with every `I8042_CMD_*`, `ATKBD_CMD_*`, `PSMOUSE_CMD_*`; the `ATKBD_RET_*` / `PSMOUSE_RET_*` bytes; `atkbd_set2_keycode`, `atkbd_set3_keycode`, `atkbd_unxlate_table`, `atkbd_scroll_keys` verbatim; standard / IntelliMouse / Explorer packet decoding and an encoder for models | `wire/` |
| Controller: `i8042_flush`, `__i8042_command` (with the AUX_LOOP `auxerr` rule and `noloop`), `i8042_controller_check`, `i8042_controller_selftest` (5 retries, 50 ms apart, then give up), `i8042_controller_init` (stable CTR read, keylock, direct mode), `i8042_check_aux` (loopback, AUX_TEST, toggle, polled IRQ test), `i8042_set_mux_mode` / `i8042_check_mux` / `i8042_enable_mux_ports`, port enable/disable, `i8042_controller_reset` (BIOS CTR restored), `i8042_probe`'s ordering; `i8042_handle_data`'s byte classification (MUX port from bits 7:6, MUX errors to `0xfe` + timeout/parity, `notimeout`) as the sync `poll` | `ctrl.rs` |
| PS/2 protocol: `ps2_do_sendbyte` (NAK retry), `__ps2_command` (ACK, `ps2_adjust_timeout`, `FLAG_CMD`/`FLAG_CMD1`, the 0xaa/0xab id rules), `ps2_sendbyte`, `ps2_drain`, `ps2_handle_ack`/`ps2_handle_response` as `Ps2Dev` | `ps2.rs` |
| Keyboard: `atkbd_probe` (GETID, the "ABBA" SETLEDS fallback), `atkbd_select_set`, `atkbd_reset_state`, `atkbd_set_leds`, `atkbd_set_repeat_rate`, `atkbd_activate`/`deactivate`, `atkbd_receive_byte` with translation, `xl_bit` disambiguation, `0xe0`/`0xe1` prefixes, scroll keys, BAT detection | `atkbd.rs` |
| Mouse: `psmouse_reset`, `psmouse_probe`, `intellimouse_detect`/`im_explorer_detect`, `psmouse_set_rate`/`set_resolution`/`set_scale`, `psmouse_initialize`, `psmouse_activate`/`deactivate`, `psmouse_poll`, `psmouse_receive_byte` (sync loss count, `psmouse_resetafter`, `0xaa 0x00` reconnect) | `psmouse.rs` |
| `SERIO_QUIRK_*` / `i8042.*` parameters as `pure_hw::flags!` with Linux's bit numbers, `I8042_RESET_*` mode, a sample of the DMI table and its substring lookup | `quirks.rs` |

### Linux files covered

* `drivers/input/serio/i8042.c`, `i8042.h`, `i8042-io.h`,
  `i8042-acpipnpio.h` (quirk flags, table shape).
* `drivers/input/serio/libps2.c`, `include/linux/libps2.h`.
* `drivers/input/keyboard/atkbd.c`.
* `drivers/input/mouse/psmouse-base.c`, `psmouse.h` (generic protocols only).

## Layout and ownership

```text
src/lib.rs      crate docs: layers, ownership, concurrency contract, waiting, Lifecycle, wiring
src/regs.rs     the two registers, Status and Ctr bitfields, constants
src/wire/       cmd.rs (command words, return bytes), set2.rs (keymaps), mouse.rs (packets): pure
src/ctrl.rs     Config, Timeouts::LINUX, Controller (sync poll + async control path), Kbd/AuxPort
src/ps2.rs      Ps2Dev exchange state, command/sendbyte/drain, Ps2Port + Ps2Protocol traits
src/atkbd.rs    Keyboard (control) + KbdDecoder (data path)
src/psmouse.rs  Mouse (control) + MouseDecoder (data path)
src/quirks.rs   Quirks (flags!), ResetMode, DMI table shape
src/error.rs    Error, Wait, Invalid, Unsupported
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario tests against pure-i8042-model through pure-sim; proptests
benches/        criterion data-path benchmark over ArrayMmio
```

* `Controller<M: Mmio>` owns the register handle, the CTR shadow, the BIOS's
  CTR, the translation and MUX findings. `Controller::new(regs, Config)`
  touches nothing. The keyboard and AUX `Ps2Port` views borrow it mutably, so
  a command to one device excludes the other (one data register; Linux's
  `i8042_lock`).
* `Keyboard` and `Mouse` (one per MUX port if wanted) each own their PS/2
  exchange state and decoder and touch the controller only through the port
  handed to each call.
* Routing is the caller's: `Controller::poll` returns one `Byte` tagged with
  its `Port`; the caller hands it to `Keyboard::receive_byte` or
  `Mouse::receive_byte` (`i8042_interrupt` → `serio_interrupt` →
  `ps2_interrupt`).
* There is no DMA, so no fences; port I/O is ordered by the architecture.
* There is no PCI function, so there is no `for_pci`; `Config::LINUX` is the
  default and `with_quirks` ORs in the DMI row and module parameters, as
  `i8042_pnp_init` does. The register offsets are `Config::data_off`/`cmd_off`
  so a `PortWindow` at `0x60` and a memory-mapped block both work.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::cmd` | T3 | Kani `cmd_roundtrip`: opcode/params/results round-trip for every opcode and count, `with_results` touches only its nibble, `MUX_SEND.mux(n)`; proptest `cmd_roundtrip`; unit tests against the Linux `#define`s |
| `wire::set2`, `atkbd::compat_scancode`, `default_keycode` | T3 | Kani `compat_scancode_and_keymap` (every set/prefix/code indexes the keymap; translated keymap zero above `0x100`), `xlate_inverts_unxlate` (all 127 set-1 codes); unit spot checks against `atkbd.c`; proptests `compat_scancode_in_range`, `translated_and_raw_agree` |
| `atkbd::need_xlate`, `calculate_xl_bit` | T3 | Kani `xl_bits` over all `xl_bit` × code |
| `wire::mouse` | T3 | Kani `mouse_packets`: motion within ±255 for every packet, encode→decode identity for every in-range event in all three protocols; proptest `mouse_packet_roundtrip` |
| `ctrl::classify`, `has_data` | T3 | Kani `classify_routing` over every status × data × MUX state; unit test `classify_matches_handle_data`; proptest `classify_follows_status` |
| `repeat_rate_param`, `Leds`, `resolution_param`, `rate_param` | T3 | Kani `parameter_encoders` |
| `KbdDecoder`, `MouseDecoder`, `Ps2Dev` | T1 | Unit tests (set-2 raw, translated with `xl_bit`, Pause, scroll keys, sync loss, reconnect, ACK/NAK/response flow, `ps2_adjust_timeout`); proptest `disabled_decoder_drops` |
| `Controller` bring-up, keyboard, mouse | T2 | 14 scenario tests: attach touches nothing, flush + self test, `controller_init` register order, BIOS direct mode (raw id `0xab83`), full probe with AUX loopback/toggle/IRQ test and refused MUX handshake, `RESET_ALWAYS`/`NOMUX`/`NOLOOP`/`NOAUX`/`NOKBD`, MUX detection with per-port enables and packets routed as `Port::Mux(0)`, keyboard identify/configure/decode (translated and raw), the no-GETID "ABBA" keyboard, mouse reset/probe/IntelliMouse/Explorer detection and packets, poll routing of both devices and CTR restore, custom register offsets |
| Fault handling | T2 | 13 fault tests: self test wrong answer (gives up after 6 attempts, 300 ms) vs. never answering (`Timeout`), `IBF` stuck (bounded by `ctl`), `OBF` stuck (no controller), vanished controller (`ControllerGone`, not `Timeout`), AT controller without AUX (stale loopback byte read by AUX_TEST → `NoDevice`, as Linux), inverted loopback (broken loop, IRQ test skipped), `NOLOOP` path, keyboard NAK and silence, mouse error reply and silence, out-of-sync mouse reconnect, no keyboard / no mouse plugged in |
| Model | T2 | 5 model unit tests (self test/CTR, keyboard id and translation, mouse detection sequence, faults and vanish, MUX handshake) |
| Whole stack | T2+ | `i8042_wasm_demo` under `wasmtime` (probe, keyboard, Explorer mouse, typed keys, a packet, CTR restored) |

Totals: 55 tests (17 unit, 14 bring-up, 13 fault, 6 property, 5 model) and 7
Kani harnesses (`scripts/kani.sh -p pure-i8042`: 7 of 7 verified). The
`no_std`, no-`unsafe`, no-allocation claim is checked by the
`wasm32-unknown-unknown` and `x86_64-unknown-none` builds.

## Performance

`cargo bench -p pure-i8042` (criterion, `ArrayMmio<2>` registers, x86_64,
release profile; the data path takes no `Hal`). Measured on a shared machine
with other builds running, so treat the numbers as upper bounds:

| Benchmark | What it measures | Time |
|-----------|------------------|------|
| `poll_empty` | `Controller::poll` with `OBF` clear: one status load | 2.3 ns |
| `poll_kbd_byte` | `poll` with a keyboard byte: status load, data load, classification | 3.0 ns |
| `kbd_receive_byte_translated` | one translated make/break through the PS/2 filter and `atkbd_receive_byte` | 9.7 ns |
| `mouse_receive_packet_4` | four bytes completing an IntelliMouse packet and its decode | 20.4 ns |

`benches/datapath.rs::probe_poll` is the `#[inline(never)]` entry for
`cargo asm`.

## Integrating

```text
cfg  = Config::LINUX.with_quirks(dmi_quirks(vendor, product) | module params)
ctrl = Controller::new(PortWindow::new(ports, 0x60), cfg)   // touches nothing
p    = ctrl.probe(hal).await?            // check, [self test], init, AUX/MUX detection, ports enabled
kbd  = Keyboard::new(!ctrl.is_direct()); { let mut port = ctrl.kbd_port();
        kbd.probe(..)?; kbd.select_set(.., 2, ..); kbd.reset_state(..)?; kbd.activate(..)? }
if p.aux.is_some() { mouse = Mouse::new(); let mut port = ctrl.aux_port(None);
        mouse.reset(..)?; mouse.probe(..)?; mouse.extensions(.., MouseProtocol::Explorer);
        mouse.initialize(..); mouse.activate(..)? }
IRQ1/IRQ12 or a poll loop:
  while let Some(b) = ctrl.poll() { match b.port {
    Port::Kbd => kbd.receive_byte(b.rx()),            // KbdEvent::Bat => re-probe
    Port::Aux | Port::Mux(_) => mouse.receive_byte(b.rx()) } }   // MouseRx::Reconnect => re-probe
shutdown: ctrl.controller_reset(hal, false).await     // BIOS CTR restored
```

The full version with every argument is in the `lib.rs` docs. No QEMU
scenario is wired from this crate; the x86 QEMU harness lives in
`crates/boot-qemu-x86`.

## Known gaps

* Quirk flags recorded but not acted on: `DUMBKBD`, `DRITEK` (Dritek
  extension), `FORCEMUX`, `PROBE_DEFER` (a failed CTR read is always an
  error; mapping it to deferral is the caller's), `NOPNP` and
  `FORCENORESTORE` (PNP resources and resume are the caller's). The DMI table
  is a sample of rows showing its shape, not Linux's full list.
* Suspend/resume (`i8042_pm_*`, `i8042_controller_resume`) and the
  `RESET_ON_S2RAM` path beyond the `s2r_wants_reset` argument are not
  modelled.
* The AUX IRQ delivery test is the polled form: it checks that the loopback
  byte arrives as AUX data, not that IRQ12 fires.
* Mouse protocols beyond PS/2, IntelliMouse and Explorer (Synaptics, ALPS,
  Elantech, Logitech PS/2++, Trackpoint, ...) and the A4Tech two-wheel quirk
  are not implemented; `atkbd` keymap overrides (`setkeycodes`) are the
  caller's, via `KbdEvent::Key::scancode`.
* The model has one keyboard and a mouse on MUX port 0 only; it reports no
  MUX errors and no parity/timeout errors.
