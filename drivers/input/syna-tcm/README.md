# halos-syna-tcm

Synaptics TouchComm v1 and v2 over SPI, including S3908TG, and
legacy TCM v1 over I²C. The worker uses a caller-owned 2 KiB
workspace. The decoder handles packed object fields, gestures,
Google ellipse fields and combined touch / heatmap data. Self
channels are reordered and mutual samples are decompressed to
column-major order on demand.

Use `Controller::new` for SPI or `Controller::i2c` for I²C. The
I²C endpoint borrows one additional packet buffer of at least four
bytes. After external reset it expects the startup packet, splits
long reads and writes at the smaller of the transport and device
limits and handles implicit padding. Use `with_config` to tune
deadlines, response and transport retries or request a v1
`Format::Extended` layout with optional double-tap reporting.
By default, both transports read back the existing report program.

## Power and IRQ handoff

Use `power::Panel` with `touch::power::Session` and a platform such
as `touch-power`. Keep the session alive across transitions. A fresh
panel wrapper can borrow a different scratch buffer each time. The
worker masks and drains attention, sequences power and pins, pulses
reset, installs active parameters and arms the IRQ. Check the returned
attention level for an immediate report. Release tracked contacts on
suspend, cancellation or reset. After `Fault::Reset` supply a full
start policy to `Session::reload` or the TBN worker's `reload` while
keeping the bus exclusive. A fresh hardware reset is required on I²C
once the unsolicited identify report has been consumed.

`Policy::STANDARD` uses deep sleep and rezero. `Policy::INT2` also
checks the identify report after a suspend reset. On return it checks
and disables any gesture state left by another host, revalidates the
application and restores active parameters. Cede the bus only after a
successful suspend. Reacquire it before calling resume. For local wake
gestures retain the bus with `Session::suspend_wake` and
`Sensing::Gesture`. The host controls wake routing.

The `dynamic` module handles rate, scan, filter, grip, charging,
gesture and heatmap controls. `Controller::capture` requests one raw,
baseline or delta report and converts it into column-major mutual
samples followed by separate row and column channels. Keep normal
reports quiesced until the command sequence completes.

## S3910 of the OnePlus 15

The controller sits behind the `oplus,hbp_spi_bus` client: SPI mode 0 at
19 MHz with a chip select setup time of 50 clocks, first a write of one
byte to find the protocol, then TouchComm. That bus driver adds nothing to
the wire, so `Controller::new` with a client of these settings is enough.
Power up with 10 ms between bus pins, AVDD, 1.8 V VDDI and reset, then wait
100 ms. Reset holds for 10 ms.

After reset the firmware reports contacts itself. The stock system
switches to host processing and computes contacts in a closed service from
sensor frames, report 0x23. This crate keeps `Processing::Firmware` and
passes such frames on as `Event::Other`. `gesture` decodes drawn figures,
taps and the fingerprint press from the two extra report entities. Wake
gestures are chosen by the bits in `Field::GestureType`, fingerprint
presses by `gesture::fingerprint`.

## Firmware

Authenticate and select the image and exact target in the host.
`Image::parse` checks the descriptor table, bounds, checksum of every
area, duplicate recognized sections and configuration ID. Use
`Controller::identify` for recovery, or `start` and
`Version::compare` to inspect a working image. Comparisons support
the legacy increasing-ID rule and TouchComm's changed-ID rule.
Programming always requires an explicit request.

`Controller::flash` verifies the part, ASIC, allowed areas, full erase
page ranges, application and display locations and bootloader geometry
before erasing. Supply independent byte-addressed windows including
any erased padding. Request only the replacement partitions. Code
and configuration use the normal bootloader, with optional in-cell
areas for TDDI or legacy parts. Select readback only on parts allowing
it. The reset result must report the new build and customer ID.
The legacy I²C `download` path checks the RMI F35 function and an
actual host-download request, sends volatile program memory and serves
the requested configuration areas with bounded retries. Use its
`Request::workspace` size and reset settling interval.

Keep power and access stable throughout programming. For the shared
worker, call `Session::prepare`, run the selected maintenance operation,
then start with `Cold::Prepared`. After a failure or cancellation
recover the adapter and reset the device before probing again. An
interrupted flash write can require a full bootloader update.

## Sources

- [TouchComm core and SPI front end](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/touch/synaptics/syna_gtd) including the two core implementations, base commands,
  `syna_tcm2.c`, `synaptics_touchcom_func_touch.c`,
  `synaptics_touchcom_func_base_flash.h` and `synaptics_touchcom_func_reflash.c`.
- [Legacy TCM core](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/touchscreen/synaptics_tcm) including
  `synaptics_tcm_i2c.c`, `synaptics_tcm_core.c`, `synaptics_tcm_touch.c`,
  `synaptics_tcm_reflash.c` and `synaptics_tcm_zeroflash.c`.
- S3910: `android_kernel_oneplus_sm8850-modules`, `oplus/kernel/tp/hbp/hbp`,
  `hbp_spi.c`, `chips/synaptics/s3910/syna_tcm2.c` and its `tcm` directory.

## Verification

[T1 properties](tests/) cover packet integrity and report layout.
[T2 model tests](tests/) cover I²C, SPI and reset recovery.
[T3 Kani proofs](src/proofs.rs) cover erase extents and frame bounds.

| Component | Evidence |
| --- | --- |
| Packet and layout | CRC vectors, proptest bit flips, layout mutations and arbitrary fields, Kani header and crossing-field checks, Kani v1 continuation bounds and progress |
| Device | Startup on both protocols, optional v1 trailer, v2 read negotiation, continued reads, retry on CRC, combined reports, timeout, sleep and unexpected reset |
| Legacy I²C | Packet limits, randomized split reads and writes, optional report programming, lost arbitration, no ACK, recovery and removal |
| Controller | SPI through Exynos USI and I²C through GENI with removal sweeps at 495 and 146 MMIO accesses respectively, fence and sync audits |
| SPI DMA | PL330-backed USI reads a touch report and a 576-cell mutual heatmap |
| Power and controls | Suspend reset retries, software reset, retained wake IRQ, gesture handoff, failed restoration, sensor ordering and cleanup on timeout |
| S3910 | Fingerprint press over both protocols, all figures, arbitrary entities |
| Firmware | Truncation, metadata and bit errors, generic and TDDI flash, wide erase, selection limits, readback, cancellation, boot faults, legacy I²C continuation and volatile F35 configuration |

All 49 tests passed natively. Miri covered the 11 controller tests,
including reset detection. A prior Miri pass covered 45 tests with four
cases per property. Seven Kani harnesses passed. Debug x86-64 futures
for start and report measure 1,880 and 1,256 bytes over USI,
2,368 and 1,744 over GENI. A modeled IRQ and power adapter over
USI measures 2,040 bytes for start, 2,104 for suspend and 2,128
for resume. Flash measures 2,152 bytes. The benchmark builds a
packed touch decode and CRC. The WASI demo exercises both buses,
software reset and configuration readback.

## Known gaps

No image authentication, key handling, factory limit policy, boot
partition or OTP writing, ROM bridge, or destructive erase-all
recovery. The image table supports up to 32 entries. Volatile
download uses the legacy I²C transport. Normal report handling
supports the current v2 continuation protocol and a single non-nested
object loop. Like the reference core the v1 path recognizes optional
trailer bytes without verifying a receive CRC. Commands can consume
intervening asynchronous packets. Serialize with the report worker.
The controller and bootloader models are synthetic. No physical
hardware testing. The S3910 frame format for host processing is not documented in the kernel
sources, so contacts from those frames are not computed.
