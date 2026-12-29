# halos-wcd939x-usbss (`wcd939x_usbss`)

## Scope and sources

The analog USB-C switch inside the WCD939x codec, `wcd939x_i2c@e` on the
OnePlus 15. D+/D- reach the USB PHY, the fast charger or the headphone
amplifier through it, and SBU1/SBU2 reach DisplayPort AUX or a headset's
microphone and ground. Without it there is no USB 2 on the connector while
the switch is in standby.

| Vendor source, `drivers/soc/qcom` | Here |
|---|---|
| `wcd939x-i2c.c`: `wcd_usbss_probe`, `wcd_usbss_update_reg_init` | `Controller::start` |
| `wcd_usbss_switch_update`, `wcd_usbss_display_port_switch_update`, `wcd_usbss_switch_update_defaults` | `attach`, `detach`, `swap_ground` |
| `wcd_usbss_sdam_handle_events_locked`, `wcd_usbss_standby_control_locked` | `request` |
| `wcd_usbss_audio_config` | `audio_power` |
| `wcd_usbss_is_in_reset_state`, `wcd_usbss_reset_routine` | `check`, `recover` |
| `wcd-usbss-utils.c`, `wcd-usbss-registers.h`, `wcd-usbss-reg-masks.h`, `wcd-usbss-regmap.c` | paged transfers, `regs` |

This is a new crate: no other driver here handles a USB-C analog switch.
It is model-only and has not run on the phone.

## Layout and ownership

* `regs` lists the registers this driver writes, in replay order.
* `wire` holds cables, modes and the ordered register programs as data.
* `ctrl` keeps a shadow of every written register. A masked update reads
  the switch once and then works from the shadow, so repeating a state
  costs no transfer.
* `model` is a paged register file with switch status, standby wake time,
  surge resets and a counter for switches that moved while closed.

The caller keeps the supply, the reset pins, the adapter, the mode cell,
the Type-C policy and the codec.

## Integration

1. Enable `vdd-usb-cp`, release the reset pins and call `start`. It leaves
   standby, returns the pins to USB and programs the protection. Call it
   again after any failure or dropped operation, and after losing power.
2. Decode the `usb_mode` cell with `Mode::from_cell` and pass it to
   `request`, at start and on each `usb_wcd` interrupt. While the adapter
   is suspended keep the request and deliver it after resuming.
3. Send `attach` and `detach` for USB, the charger, AUX and headsets.
   Attaching wakes the switch and restores its pulldowns. A headset
   excludes everything else: detach the old cable first. After detaching a
   headset read the mode cell again.
4. For a headset call `swap_ground` after detecting its wiring and
   `audio_power` when playback starts and ends.
5. While a cable is attached call `check` every 15 s, and 200 ms after a
   headset arrives. If it returns true, call `recover` and set up the
   codec again if `Recovered::codec` says so.
6. Call `stop` at shutdown. Pins stay on USB for charger detection.

## Differences from the vendor driver

* AUX and D+/D- switches always open before their position changes. The
  vendor changes the position first when AUX or a headset leaves, and
  replays registers in address order after a surge.
* An AUX route that does not close is opened again and reported.
* The periodic check writes back the bias registers' current contents. The
  vendor writes fixed ones, which also turn on pulldowns and a boost that
  a headset or liquid detection had turned off.
* The first mode request always takes effect. The vendor starts out
  assuming standby and ignores a request for it.
* A headset beside another cable is refused instead of logged.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Entire crate | T0 | no_std, unsafe forbidden, scoped gate including clippy, wasm32, bare metal and docs |
| Masks, modes and routes | T3 | 3 Kani harnesses, including that no position moves while its switch is closed |
| Cables and headsets | T2 | 11 scenarios with exact register contents, conflicts, retries and failed routes |
| Modes and recovery | T2 | 3 scenarios, a drop after every transfer of a headset session, and a property test that undoes a surge after any sequence |
| Adapter boundary | T2 | fence and sync audit and removal at all 1384 MMIO accesses of a GENI I²C controller |
| The phone's bus | T2 | 2 tests on a shared GENI engine behind the GPI DMA with split writes, as `i2c@a8c000` is set up: same registers as with plain writes, ring audits, removal at all 4498 DMA register accesses |
| Placement | T1 | Send test with a GENI adapter |

20 tests. `wcd939x_usbss_wasm_demo` runs under Wasmtime on
`wasm32-wasip1`. Debug future sizes in bytes with a GENI adapter,
`PresetMmio` and `NopHal`: start 1600, attach 1608, detach 1600, swap_ground
1664, audio_power 1480, request 1568, check 1320, recover 1536, stop 1648.
The benchmark compiles. No timings have been recorded.

## Known gaps

* The low-power headphone mode, which this phone's vendor driver replaces
  with the high-fidelity one.
* Linearizer taps, calibration source selection, per-switch overrides and
  raw register updates that the codec driver can request.
* Which headset wiring is present is the codec's decision.
* The removal sweep uses a switch that wakes at once, because the adapter
  model does not pass time to its targets. Timed scenarios use an ideal bus.
* Protection thresholds, leakage and audio quality need the phone.
