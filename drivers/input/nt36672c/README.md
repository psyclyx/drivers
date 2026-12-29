# halos-nt36672c

Novatek NT36672C no-flash SPI touchscreen. A matching trim ID selects
the NT36675 XDATA map. The read path drops both the address and dummy
cycles. The interrupt worker returns ten-slot snapshots, wake gestures
and explicit ESD and watchdog reports.

## Integrating

The caller supplies trusted firmware, the SPI client and reset timing.
`Firmware::parse` checks the footer, version pair, overlay table and
SRAM ranges, then recomputes the ILM and DLM CRCs. After power on, call `hold` with the reset
line asserted, release the line and call `start`. Call `start` alone after
any other reset, or `adopt` for an existing application. `Config::LINUX` supplies
bounded waits and retry counts, including two additional downloads
after a boot timeout. The final failure retains the controller's CRC
diagnostics in `boot_crc`. Only the display owner may call
`request_display_off` for a confirmed instruction bank failure.

Use `Panel` with `touch::power::Session` to replay edge rejection,
charger, headset and game settings after each download. Choose
`Suspend::Gesture` with `suspend_wake` to retain gesture sensing.
On an IRQ call `report` from a worker and commit good frames through
`touch::Tracker`. Ignore `Retry` events. After `Esd`, poll
`esd_expired` while active. Valid contacts or successful tuning reset
the inactivity interval. On expiry, a fourth watchdog report or display
reset, release old contacts and use `Session::reload`. Recover a failed
bus before attempting further panel operations.

## Sources

LineageOS
[Novatek controller](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/touchscreen/oplus_touchscreen_v2/Novatek/NT36672C_noflash/nvt_drivers_nt36672c_noflash.c),
[command IDs](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/touchscreen/oplus_touchscreen_v2/Novatek/NT36672C_noflash/nvt_drivers_nt36672c_noflash.h) and
[panel image properties](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/boot/dts/vendor/dre/dre_tp_firmware.dtsi).
See `nvt_bin_header_parser`, `Download_Firmware_HW_CRC`,
`nvt_check_crc_done_ilm_err`, `nvt_get_touch_points`,
`nvt_get_gesture_info` and `nvt_extend_cmd_store`.

## Verification

[T1 properties](tests/controller.rs) cover firmware object parsing.
[T2 model tests](tests/) cover boot, interrupt handling and link loss.
[T3 Kani proofs](src/proofs.rs) cover page splits and wake coordinates.

| Component | Evidence |
| --- | --- |
| Addressing and reports | Kani page, point and wake geometry proofs, randomized round trips, checksum and duplicate slot failures |
| Boot | SRAM-backed CRC model, bad ILM and DLM, interrupted download, retained diagnostics and Kani display recovery flags |
| IRQ worker | SPI model and GENI over its MMIO model, removal at 217 accesses, sync and fence audits |
| Reference images | Set `NT36672C_IMAGES` to a path list of binary image properties. Both 139,264-byte images were checked against independent C CRCs and run through the SPI model |
| Power | `touch-power/tests/incell.rs` covers retained gestures and settings across reload, suspend and display resume |

An offline comparison against the two Linux report functions matched
8,192 frames containing 41,196 contacts and 8,192 gesture packets.
The test suite has 18 tests and four Kani harnesses. Debug x86-64 futures
over GENI measure 1,488 bytes for start and 1,232 bytes for a report.
The benchmark decodes ten contacts. The WASI demo boots and reads one.

## Known gaps

No factory calibration, raw matrix dump or debug log interface. The
host must authenticate images and schedule ESD checks. No physical
panel testing.
