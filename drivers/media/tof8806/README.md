# halos-tof8806

I²C driver for the ams OSRAM TOF8806 (TMF8806), a single-zone laser
ranging sensor. It runs the measurement application in the chip's ROM.
Model-only: no hardware has run this code.

## Scope

Enable line and wake-up, identification, start of the ROM application,
version and serial number, periodic and single measurements, the
algorithm state carried between measurements, the crosstalk calibration
of a module, interrupt thresholds, the interrupt line or polling, and the
correction of distances for the chip's oscillator.

A new crate, because the command mailbox and records share nothing with
the register protocols in `camera-ctrl`.

## Linux files covered

From `oplus/kernel/camera/camera_extension/cam_sensor_module/cam_tof` in
the OnePlus SM8850 modules tree:

- `cam_tof8806/tmf8806.h`, `include/tmf8806_regs.h`: registers, commands
  and records.
- `cam_tof8806/tmf8806.c`: wake-up, standby, `tmf8806AppCheckCommandDone`,
  `tmf8806ConfigureAndExecute`, results, thresholds, clock correction.
- `cam_tof8806/tmf8806_shim.c`: `tmf8806_app_process_irq`.
- `cam_tof8806/tmf8806_driver.c`: `tmf8806_oem_start`, `tmf8806_stop`,
  `app0_fac_calib_show`.

## Layout and ownership

`wire` holds the registers and codecs and `ClockRatio`. `ctrl` owns the
state of one chip. One owner serializes all calls and lends the bus and
the enable line. No host MMIO, DMA or interrupt handler.

## Integrating

1. Switch the supply on. On the OnePlus 15 there are two nodes for the
   one part: `tof8806@41` on a GENI I²C bus with the enable line, and
   `ams,pltf_tof8806` on CCI0, whose only content is the 3.3 V supply.
2. Build a `Config` with the address (0x41 after power-on) and the
   module's stored `Calibration`. Call `Controller::new`, `power_on`.
3. Without a stored calibration call `calibrate` with a clear view and
   40960 thousand iterations, and keep the returned bytes.
4. Call `measure`, then `service` for each interrupt or once per period.
   The phone polls. That blurs the clock correction by the poll interval:
   the model test at 5 ms allows 8 % of the distance. `reliability` 0 means
   no object.
5. `stop` before the bus goes away, then `cut_power` and the supply. The
   phone sleeps 1 ms between the enable line and the supply.
6. After a dropped call or an error call `start` again, or `cut_power`.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Wire | T3 | Five properties against an independent bit writer and real arithmetic, four Kani proofs |
| Control | T2 | Ten scenarios: ranging with oscillator error, state and calibration records, thresholds, refused and ignored commands, a dropped call, the enable line |
| Integration | T2 | Fence and sync audits and removal over 1883 CCI register accesses |

Over a CCI port with `ZeroMmio` and `NopHal` on x86-64 debug, start,
measure, service, wait, calibrate, thresholds and stop use
1704, 1208, 1048, 1216, 1344, 1368 and 1352 B. The WASI example `tof8806_wasm_demo` takes three
distances from the model. No benchmark numbers are available.

## Known gaps

- Histogram readout and the diagnostic interrupt: a debug facility in
  Linux.
- RAM patches through the bootloader. The image in Linux is a 12 byte
  placeholder and nothing requests it.
- A change of the I²C address, `osc_trim` and the raw register nodes.
- The input event, the sysfs nodes and the average of the crosstalk are
  the caller's.
- `cam_tof8801` drives an older part the phone does not carry.
