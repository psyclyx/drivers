# halos-ili7807s

Ilitek ILI7807S SPI touchscreen. The ICE loader accepts binary ILI
images with AP, DATA and TUNING sections and built-in gesture handling.
The P5.x worker decodes ten touch slots or a gesture, including shape,
confidence and a separate rejected-gesture reason.

## Integrating

Supply a trusted image, SPI client and active pixel dimensions.
`Firmware::parse` checks the AF block table, B0 IRAM remaps, source and
destination extents, overlap and CRCs. The optional MP test block is
verified and never run. After reset, `start` writes the three runtime
sections and checks both the DMA1 digest and the stored IRAM CRC before
code reset. `adopt` checks an existing application without resetting it.

Set `Config::resolution` to match the panel's firmware. Choose standard
for 43-byte demo and 170-byte wake packets or high for 72 and 221 bytes.
Both formats support raw and pixel coordinates. Download reads the
coordinate units from the core version and firmware flags. For handoff,
pass the known units to `adopt`. Enable `stop_sense` when a handed-off
image needs a sense-stop before suspend.

Keep IRQ forwarding masked during download and clear stale attention
before arming. In a worker call `report` and commit verified frames to
`touch::Tracker`. Schedule `check` while active to test the SPI ACK
without draining a pending event. On an ACK failure, release all
contacts, reset and reload. Use `Panel` with `touch::power::Session`
for pin control and replay of acknowledged edge, charging, headset and
game settings. Dedicated reset permits up to two additional downloads
by default. Shared reset errors return to the display owner. Use
`suspend_wake` with `Suspend::Gesture` for retained gesture detection.

## Sources

LineageOS [P5.x transport and reports](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/touchscreen/oplus_touchscreen_v2/ilitek/ilitek7807s/ili7807s_qcom.c),
[ICE and firmware functions](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/touchscreen/oplus_touchscreen_v2/ilitek/ilitek7807s/ili7807s_ic.c),
[IRAM programming](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/touchscreen/oplus_touchscreen_v2/ilitek/ilitek7807s/ili7807s_fw.c) and
[panel firmware properties](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/boot/dts/vendor/dre/dre_tp_firmware.dtsi).

## Verification

[T1 properties](tests/controller.rs) cover normal and high resolution scaling.
[T2 model tests](tests/) cover transport, boot and firmware faults.
[T3 Kani proofs](src/proofs.rs) cover report and gesture fields.

| Component | Evidence |
| --- | --- |
| Address and reports | Four Kani proofs, randomized scaling for both formats, corruption and gesture regression tests |
| ICE and CRC | IRAM model, known CRC vector, DMA timeout, checksum disagreement, boot, hardware loss and recovery |
| Transport | GENI over its MMIO model, removal at 135 accesses, sync and fence audits |
| Firmware | Set `ILI7807S_IMAGE` to the raw property for the boot test. The 127,744-byte image was run through the SPI model |
| Power | `touch-power/tests/incell.rs` covers retention, replay, dedicated reset retries and shared reset exclusion |

An offline comparison against `ili_report_ap_mode` and
`ili_report_gesture_mode` matched all 245,957 contacts in 32,768 frames
and all 16,384 standard wake reports. In 13,056 of 16,384 high-resolution
wake reports, the second intermediate X position differed. The
[Linux implementation](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/touchscreen/oplus_touchscreen_v2/ilitek/ilitek7807s/ili7807s_qcom.c#L1394)
shifts that high byte by four. The decoder uses eight throughout the
high-resolution layout. A regression test checks that 0x12 and 0x34
produce 0x1234.

Fifteen tests. Debug x86-64 futures over GENI measure 1,704 bytes for
start and 1,520 bytes for a report. Benchmarks compile for a demo report
and 2 KiB CRC. The WASI demo boots synthetic firmware and reads a touch.

## Known gaps

No factory tests, Intel HEX parser, flash programming or external
gesture overlay. The caller authenticates firmware. No physical panel
testing.
