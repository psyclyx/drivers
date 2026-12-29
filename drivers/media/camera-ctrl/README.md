# halos-camera-ctrl

Big-endian register protocols for cameras, focus motors, optical
stabilizers and calibration windows on I²C and SPI. The caller supplies
a target and its commands. No lens or image sensor configuration is
selected implicitly.

## Scope

- Variable address and scalar widths, masked identity and register
  updates, sequential windows, fixed FIFO ports, single-message batches,
  bounded polls, explicit delays and little-endian OIS timestamps.
- Stream enable and release, group hold, frame controls, collision-safe
  request queues, cancellation and flush through a request ID.
- Calibration pages supporting alias selection, enable, poll, sequential
  reads, release and progress after an interrupted access.
- Voice coil profiles for AK7375 and DW9807, and caller-defined drive
  fields, direct positioning, bounded ramps, busy poll and park.
- Split AK737x and SEM1215S focus control, SEM1215 application service
  and LC898128 stabilization, mode changes and servo release.
- SEM1217S stabilization with gyro calibration, gains, Hall samples and
  its application, for a module identified by the caller.
- Chip IDs, page selection, mode preflight, geometry, CSI-2 payload rate,
  coarse integration, frame length, native gain fields, group hold,
  orientation, stream control and diagnostic patterns for supported chips.
  IMX471 also exposes static defect banks. IMX858 exposes temperature, a frame counter,
  paired or shifted integration and live transitions within a mode group.
- VL53L8 SPI family and revision identification, with bounded, zero-copy
  readout of compatible public ULD range frames.

## Linux files covered

Google `lwis_i2c.c` and `lwis_spi.c` define big-endian transfers and the
SPI write marker. Qualcomm camera techpack `cam_sensor_cci_i2c.c`,
`cam_sensor_core.c`, `cam_eeprom_core.c`, `cam_actuator_core.c` and
`cam_ois_core.c` provide the wider offsets, poll masks, per-request
controls, page map, lens operations and OIS clock update. Linux
`drivers/media/i2c/ak7375.c` and `dw9807-vcm.c` define the single-message
motor profiles.

The split-register drives follow Samsung
[is-actuator-ak737x.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/sensor/module_framework/actuator/is-actuator-ak737x.c),
[is-actuator-ak737x.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/sensor/module_framework/actuator/is-actuator-ak737x.h),
[is-actuator-sem1215s.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/sensor/module_framework/actuator/is-actuator-sem1215s.c),
[is-actuator-sem1215s.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/sensor/module_framework/actuator/is-actuator-sem1215s.h).
The SEM1215 loader and servo gates follow Xiaomi
[Sem1215.h](https://raw.githubusercontent.com/MiCode/Xiaomi_Kernel_OpenSource/b286e90108628643abec72c90deefbd1c17c4f94/techpack/camera/drivers/cam_sensor_module/cam_ois/Sem1215.h),
[Sem1215.c](https://raw.githubusercontent.com/MiCode/Xiaomi_Kernel_OpenSource/b286e90108628643abec72c90deefbd1c17c4f94/techpack/camera/drivers/cam_sensor_module/cam_ois/Sem1215.c),
[cam_ois_core.c](https://raw.githubusercontent.com/MiCode/Xiaomi_Kernel_OpenSource/b286e90108628643abec72c90deefbd1c17c4f94/techpack/camera/drivers/cam_sensor_module/cam_ois/cam_ois_core.c).
The SEM1217S follows Oplus `SEM1217S/sem1217_fw.c` and `sem1217_fw.h`,
`fw_download_interface.c` and `cam_ois_custom.c` in
`camera_extension/cam_sensor_module/cam_ois`, and
`OIS_READ_HALL_DATA_TO_UMD_SEM1217S` in `oplus_cam_ois.c`, all in the
OnePlus SM8850 modules tree.
For LC898128 the public OnePlus kernel documents word transfers in
[fw_download_interface.c](https://raw.githubusercontent.com/OnePlusOSS/android_kernel_modules_and_devicetree_oneplus_sm8650/38d50357db2728300a61b6f757f2d3a09651c155/vendor/qcom/opensource/camera-kernel/drivers/oplus/cam_sensor_module/cam_ois/onsemi_fw/fw_download_interface.c).
The controller interface and startup fields appear in
[Ois.h](https://raw.githubusercontent.com/OnePlusOSS/android_kernel_modules_and_devicetree_oneplus_sm8650/38d50357db2728300a61b6f757f2d3a09651c155/vendor/qcom/opensource/camera-kernel/drivers/oplus/cam_sensor_module/cam_ois/onsemi_fw/LC898128/Ois.h),
[OisLc898128.h](https://raw.githubusercontent.com/OnePlusOSS/android_kernel_modules_and_devicetree_oneplus_sm8650/38d50357db2728300a61b6f757f2d3a09651c155/vendor/qcom/opensource/camera-kernel/drivers/oplus/cam_sensor_module/cam_ois/onsemi_fw/LC898128/OisLc898128.h),
[OisCmd.c](https://raw.githubusercontent.com/OnePlusOSS/android_kernel_modules_and_devicetree_oneplus_sm8650/38d50357db2728300a61b6f757f2d3a09651c155/vendor/qcom/opensource/camera-kernel/drivers/oplus/cam_sensor_module/cam_ois/onsemi_fw/LC898128/OisCmd.c).

The sensor paths follow upstream `drivers/media/i2c/imx471.c`,
`ov13b10.c` and `s5kjn5.c`. Qualcomm techpack
[Oplus chip identification](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/camera/drivers/oplus/cam_sensor_module/cam_sensor/oplus_cam_sensor_dev.c)
and `oplus_sensor_imx471_get_dpc_data` document the probe IDs and the
two packed defect banks. Additional chip facts come from
[GC02M1B gain stages](https://github.com/OnePlusOSS/android_kernel_oneplus_mt6877/blob/1c191b2655a57bea7ae30094e1ee8cbc807a7b20/drivers/misc/mediatek/imgsensor/src/common/v1_1/gc02m1b_mipi_mono/gc02m1bmipimono_Sensor.c#L351-L366),
[OV02B10 timing and stream control](https://github.com/OnePlusOSS/android_kernel_oneplus_mt6877/blob/1c191b2655a57bea7ae30094e1ee8cbc807a7b20/drivers/misc/mediatek/imgsensor/src/common/v1_1/ov02b10_mipi_raw/ov02b10mipiraw_Sensor.c),
[OV02B10 byte access](https://github.com/oppo-source/android_kernel_oppo_mt6765/blob/220d8e1a728dd8a4d2f25e8aadb66be6f92b440a/drivers/misc/mediatek/imgsensor/src/common/v1/ov02b10_mipi_raw/ov02b10mipiraw_Sensor.c),
[IMX471 frame extension](https://github.com/OnePlusOSS/android_kernel_oneplus_mt6877/blob/1c191b2655a57bea7ae30094e1ee8cbc807a7b20/drivers/misc/mediatek/imgsensor/src/common/v1_1/imx471_mipi_raw/imx471mipiraw_Sensor.c),
[IMX858 registers, gain conversion and temperature](https://github.com/oppo-source/android_kernel_modules_and_devicetree_oppo_mt6991/blob/a98a9db1584a71c42919a78bfe2de7160f355ff9/vendor/mediatek/kernel_modules/mtkcam/imgsensor/src-isp8/common/imx858_mipi_raw/imx858mipiraw_Sensor.c),
[staggered mode fields](https://github.com/oppo-source/android_kernel_modules_and_devicetree_oppo_mt6991/blob/a98a9db1584a71c42919a78bfe2de7160f355ff9/vendor/mediatek/kernel_modules/mtkcam/imgsensor/src-isp8/common/imx858_mipi_raw/imx858_Sensor_setting.h#L530-L651),
[seamless transition and SOF cleanup](https://github.com/oppo-source/android_kernel_modules_and_devicetree_oppo_mt6991/blob/a98a9db1584a71c42919a78bfe2de7160f355ff9/vendor/mediatek/kernel_modules/mtkcam/imgsensor/src-isp8/common/imx858_mipi_raw/imx858mipiraw_Sensor.c#L770-L920),
[seamless fields](https://github.com/oppo-source/android_kernel_modules_and_devicetree_oppo_mt6991/blob/a98a9db1584a71c42919a78bfe2de7160f355ff9/vendor/mediatek/kernel_modules/mtkcam/imgsensor/src-isp8/common/imx858_mipi_raw/imx858_Sensor_setting.h#L946-L1123) and
[line timing, frame waits and long integration](https://github.com/oppo-source/android_kernel_modules_and_devicetree_oppo_mt6991/blob/a98a9db1584a71c42919a78bfe2de7160f355ff9/vendor/mediatek/kernel_modules/mtkcam/imgsensor/src-isp8/adaptor-subdrv-ctrl.c).
These identify chip families only.

### Binned S5KGNK references

Samsung describes the [ISOCELL GNK](https://semiconductor.samsung.com/image-sensor/mobile-image-sensor/isocell-gnk/)
and its four-pixel binning. Google's [GNK supply change](https://android.googlesource.com/kernel/devices/google/shusky/+/0bc5f54a8751f78b30652bd528b95947b1faca9c)
and [earlier rear sensor definition](https://android.googlesource.com/kernel/devices/google/shusky/+/0bc5f54a8751f78b30652bd528b95947b1faca9c/dts/google/zuma-husky-camera.dtsi#308)
give context for the [rear endpoint with 16-bit addresses and values](https://android.googlesource.com/kernel/devices/google/caimito/+/b019d385a1485447bf9a0d730cb09cd9bcc6456f/dts/google/zuma-komodo-camera.dtsi#618).
The community Linux [camera inclusion](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/arch/arm64/boot/dts/exynos/google/zumapro-caiman.dts#L16)
and [explicit module name](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/arch/arm64/boot/dts/exynos/google/zumapro-caimito-camera.dtsi#L198-L202)
corroborate the family. A caller must independently identify the
installed module and select the profile.

The community Linux V4L2 driver documents
[identity, operating bank, control registers and limits](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/i2c/s5kgnk.c#L1-L40),
[exposure, blanking and analogue gain](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/i2c/s5kgnk.c#L4122-L4182),
[word-wide stream selection](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/i2c/s5kgnk.c#L4249-L4282)
and [the first ID read](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/i2c/s5kgnk.c#L4370-L4380).
The optional size check uses the standard Linux
[CCS output size words](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/media/i2c/ccs/ccs-regs.h#L217-L224).
These are protocol references. No mode table, platform data or firmware is included.

### SPI range sensor references

Google's [device tree rename](https://android.googlesource.com/kernel/devices/google/shusky/+/688a37cabb46a17e71e4915f0c2982539fde4c35%5E!/)
and [device policy rename](https://android.googlesource.com/device/google/zuma-sepolicy/+/0a1cba518a3ac8cc5a06075df531250ff12635b4%5E!/)
both map `tof-vl53l8` to `tof-tarasque`. The
[production include](https://android.googlesource.com/kernel/devices/google/caimito/+/b019d385a1485447bf9a0d730cb09cd9bcc6456f/dts/google/zumapro-caiman-mp.dts#12)
selects the [camera definitions](https://android.googlesource.com/kernel/devices/google/caimito/+/b019d385a1485447bf9a0d730cb09cd9bcc6456f/dts/google/zumapro-caiman-common.dtsi#15)
with this name on an enabled [LWIS SPI endpoint](https://android.googlesource.com/kernel/devices/google/caimito/+/b019d385a1485447bf9a0d730cb09cd9bcc6456f/dts/google/zuma-komodo-camera.dtsi#246).
[LineageOS](https://github.com/LineageOS/android_kernel_google_gs-6.1_devices/blob/ba698eb0f2346c989675398171b045d486534f60/google/caimito/dts/zuma-komodo-camera.dtsi#L246-L278)
carries the same endpoint. These sources identify the family and bus.
The precise product suffix and the installed firmware's output format
remain unverified. No automatic binding is provided.

The serial interface follows [Google lwis_spi.c](https://android.googlesource.com/kernel/google-modules/lwis/+/ebbe2ddaff80a0a6eca6fed3d4679bb5a5a70255/lwis_spi.c#111)
and ST [DS14161 section 5](https://www.st.com/resource/en/datasheet/vl53l8cx.pdf#page=16).
The supported readout follows ST's public VL53L8CX ULD 2.0.0
[identity check](https://github.com/STMicroelectronics/x-cube-tof1/blob/c12709c3ac802d91dd2a215178f53cb94c024709/Drivers/BSP/Components/vl53l8cx/modules/vl53l8cx_api.c#L219-L241),
[output sizes](https://github.com/STMicroelectronics/x-cube-tof1/blob/c12709c3ac802d91dd2a215178f53cb94c024709/Drivers/BSP/Components/vl53l8cx/modules/vl53l8cx_api.c#L521-L612),
[block identifiers](https://github.com/STMicroelectronics/x-cube-tof1/blob/c12709c3ac802d91dd2a215178f53cb94c024709/Drivers/BSP/Components/vl53l8cx/modules/vl53l8cx_api.h#L101-L151),
[ready and result functions](https://github.com/STMicroelectronics/x-cube-tof1/blob/c12709c3ac802d91dd2a215178f53cb94c024709/Drivers/BSP/Components/vl53l8cx/modules/vl53l8cx_api.c#L713-L908)
and [word order](https://github.com/STMicroelectronics/x-cube-tof1/blob/c12709c3ac802d91dd2a215178f53cb94c024709/Drivers/BSP/Components/vl53l8cx/porting/platform.c#L49-L66).
See [UM3109 chapters 4 and 5](https://www.st.com/resource/en/user_manual/um3109-a-guide-for-using-the-vl53l8cx-lowpower-highperformance-timeofflight-multizone-ranging-sensor-stmicroelectronics.pdf#page=13)
for motion and target status and the [ST notices](VL53L8-NOTICE).
Other firmware can share the [L8 revision](https://github.com/stm32duino/VL53L8CH/blob/d55589a1e4ba190a100558367b1b4143da56a749/src/vl53lmz_api.c#L220-L249).
Always verify format compatibility separately.

## Layout and ownership

`wire` describes the protocol and packers. `transport` works directly
with `i2c::I2c` and `spi::Spi` adapters. `ctrl` and `io` own the target
and execute prevalidated operations. `frame`, `calibration` and
`actuator` handle the corresponding higher-level operations.

`sensor` owns the I²C control path, including delivery of a prevalidated
mode table and controls. `sensor::Program` can also generate a borrowed
`Frame` for an external scheduler driving the lower-level `Controller`.
One owner serializes a target and its aliases. A worker supplies an
exclusive bus loan and buffers per call. A `FrameQueue` holds borrowed
command lists, so their source memory must stay live until dispatch or
cancellation. There are no target-side host registers or DMA descriptors.

## Integrating

1. Arrange power, reset and bus access. Supply `Config::new` with a
   seven-bit I²C address or `spi::Client`. SPI uses an 8- or 16-bit
   address and reserves its top bit for writes. Set payload limits to
   match the adapter and peripheral. Include an `Identity` if available.
2. Construct a `Controller` and call `start`. Determine output and staging
   needs with `requirements`. Run setup commands with `execute`. Only
   `WriteBatch` requires caller staging space. `Addressing::Linear`
   assumes byte address increments between chunks. Choose `Single` if
   repeated transactions alter protocol semantics. The timestamp uses
   the HAL clock in nanoseconds. Supply the device's expected timebase.
3. Issue `read_pages` while idle. Use `stream_on` with a release command,
   queue frame updates and call `apply_frame` from a serialized worker.
   The external frame scheduler chooses whether to use normal or skip
   programs. Release with `stream_off` or `stop`.
4. On interrupted transfers `progress` reports confirmed commands or
   pages and whole chunks. A failed message can have side effects before
   failure. Use `stop` or `start` to retry pending releases after adapter
   recovery. Group hold releases can latch partial updates. Reinitialize
   the peripheral before relying on previous settings.
5. For a lens, construct `Actuator` with verified travel limits.
   Establish the initial position before `start`, choose `move_to` for
   ramped motion or `set` for a direct command. `stop` attempts parking
   when position is known, then standby. After cancellation during a
   move, reestablish a known position externally.

### Hardware-timed frame updates

For an I²C adapter implementing [`Sequencer`](../../../subsys/i2c),
use `Controller::apply_batch` with a queued `Frame` and
`frame::Storage<N>`. Supply one slot per scalar write plus two for a
group hold, if used. The future also holds `N` message descriptors.
The complete sequence must fit the hardware queue. Pauses after writes
round up to microseconds. The adapter starts the first write on the
given trigger, or immediately if `None`.

`Sensor::update_batch` provides the same operation with internal
scratch for a write-only sensor program. On [CCI](../../i2c/qcom-cci)
pass `Some(SyncPoint)` with the externally routed CSID, its programmed
channel ID and the desired line. Budget time for all messages, the
target's latch timing and the adapter watchdog. `Chip::Imx858` updates
require a masked register change. Use `Sensor::update` for those. The
narrow `Chip::Imx858Linear` changes are write-only.

Both APIs preflight the full program and publish the frame number only
after a successful report. If a batch fails or is cancelled, recover
the adapter and stop the controller before reinitializing. A missing
report leaves the hold release pending, even if the target saw only part
of the list. Never resubmit an unconfirmed update.

## Sensor and accessory power

`power::Sequence` follows Qualcomm techpack `cam_sensor_util.c`,
`cam_sensor_core_power_up`, `cam_config_mclk_reg` and
`cam_sensor_util_power_down`. Provide explicit startup and shutdown
steps. Shutdown can use its own order and delays. Each startup
resource has one corresponding shutdown step. A GPIO may change
several times during startup to generate reset or standby pulses.

1. Establish pinmux, inactive output levels, parent headroom and
   shared provider ownership. Reserve exact-rate master clocks and
   preflight the rates against the supported clock tree. A clock
   provider may otherwise round a request or honor a higher vote.
2. Bind `power::Ports` to level-based supplies, an optional binary
   clock-domain vote, a clock provider and GPIO outputs. Pair each
   provider with its own transport. Use `regulator::demand::Switch`
   for individual voltage and load constraints. If present, the
   clock-domain request must surround every clock request.
3. Call `Ports::start`, then start the bus and target and run
   identification, setup and streaming. Stop the target and all
   users of its clocks and outputs before calling `Ports::stop`.
4. After interruption, retain every provider. Recover the transport,
   provider and shared managers in dependency order. Retry the same
   operation or call `stop` to unwind partial startup. Only resources
   in the possibly issued prefix participate. An interrupted settling
   delay restarts in full. A confirmed change is never reissued solely
   because the delay was interrupted.

The [hardware integration](tests/power_stack.rs) uses one simulated
timeline for GENI, the PM8008 bridge, two shared supply clients, a
GDSC, GCC master and CCI clocks, TLMM reset and the CCI sensor.
It checks two power cycles while a peer retains the domain and one
rail, then exercises a torn voltage write and a stalled clock update.

### Retried focus writes

A focus write which fails is final by default. On the OnePlus 15 add
`with_retry(Retry::ONEPLUS15)`: up to ten more writes, the first at once
and the others 3 ms apart, as Oplus does in `cam_actuator_i2c_modes_util`.

Linux begins to repeat on `-EINVAL` only. `cam_cci_irq` sets that for a
NACK, a queue over- or underflow, a command error and a read FIFO error.
A lost completion is `-ETIMEDOUT` and ends the retries at once. The same
errors are repeated here: `NoAck`, `DataNak` and `Io`. Timeouts, removal,
rejected requests, all other bus errors and SPI errors are not. Linux is
looser in two places. Once it is repeating, any error but a timeout
continues it, and it also repeats requests its own checks refuse.

Both halves of a split write are repeated together. The position is
unknown from the first write until one succeeds, so also after the last
failure and after a dropped future. `stop` then skips the parking ramp.
The policy covers `set`, `move_to` and the ramp in `stop`. Linux repeats
the register lists that set the lens up as well. Here enabling and
disabling the output is not repeated, nor is the status read which some
drives need before a command. A CCI has by then made its own attempts.

## Split focus drives and optical stabilization

Supply `actuator::Travel` with verified minimum, maximum, park, step
and settle values. The complete ramp stays within the admitted range.
Only the second message latches a new code. After an interrupted split
write the owner reports no position and skips the parking ramp.

- `Actuator::ak737x` uses 8-bit addresses, 8-bit data and separate high
  and low writes for the 12-bit code. On supported modules use
  `Ak737x::identity` with the actual product register, and `hall`,
  `voltage` and `temperature` for raw diagnostics. The caller arranges
  any required sleep to standby transition.
- `Actuator::sem1215s` uses 16-bit addresses, 8-bit data and separate
  low and high writes for the 10-bit code. It checks AF control readback,
  polls for active status before motion and confirms idle at shutdown.
  `sem1215_service` grants exclusive access to the shared controller.
  `sem1215_with_timeouts` accepts an explicit update schedule for loader
  entry, each payload, checksum verification and restart. The Linux
  defaults are 60, 20, 200 and 200 ms.
  Read status at any time while operational. Park before `quiesce`.
- `lc898128::Controller` uses 16-bit addresses and 32-bit data.
  Supply an already booted or sleeping controller. `start` checks ROM
  state and returns version, actuator and gyro information. `apply`
  submits axis, mode, SSC, pan/tilt and correction commands, awaiting
  each acknowledgement. `stop` releases correction and servos before
  standby. Retry `stop` after an interrupted handshake. `gyro_gains`
  returns signed raw calibration words.

### Optional SEM1215 application service

No normal lens operation writes the application. Use `Service::install`
only for a confirmed compatible loader and an authorized 32 KiB image.
The caller validates authenticity, version policy and uninterrupted
power. `Application::parse` checks geometry and reads the image version.
Choose a 32, 64, 128 or 256 byte payload and supply `Payload::staging()`
bytes for the transfer. The driver skips an equal version. Otherwise it
quiesces active servos, transfers whole blocks, checks loader status and
the 16-bit sum, resets and confirms the application version.

Do not cancel an installation. `transferred` counts confirmed whole
payload bytes. During an interrupted update `interrupted_update` stays
set and further lens operations are inhibited. Recover the target
externally and construct a new owner. No partial replay is attempted.

### SEM1217S stabilizer

`sem1217::Controller` drives the stabilizer of a telephoto module: servo
on and off, gyro offsets and gains, Hall samples, flash and application.
It shares the loader with `actuator::sem1215`. The application is 48 KiB
instead of 32, registers are read a byte at a time, and the checksum is
not read back, because the published driver never does so.

**The OnePlus 15 probably does not have this chip.** The only thing that
names it there is a commented-out line, `ois,name="sem1217s"` on
`ois_tele` in `infiniti-camera-sensor-mtp-T0.dtsi`. The sensor
configuration of the stock system (`infiniti_qrd_ois_system.json`,
CPH2745_17.0.2.301) names `akm7323` for the telephoto camera and
`dw9828c` for the main one, on buses of the sensor DSP, which runs the
stabilization. The live `qcom,ois` nodes carry supplies and no name. The
kernel sources have no driver for either chip, and neither has this
crate. Use `sem1217` only on a board known to carry the part.

**The chip has no published identity register.** Linux compares only the
version of the application with its image, and so does this driver. Until
that has matched, all servo and calibration calls fail and nothing is
written. `start` with the expected version fails on any other. `start`
without one reads the version and the two states, and leaves `install`
as the only way on. `Application::parse` also wants the image to end in
"1217", which is how the one published image ends.

1. Apply `startup(io, servo)` through `power::Ports`: 1.8 V for I/O, then
   2.8 to 3.0 V for the servos, each for 300 mA, then 30 ms. `shutdown`
   is the way down.
2. Construct the controller at `ADDRESS` (0x61) with 16-bit offsets and
   8-bit values. The chip answers for focus and calibration memory too.
   Serialize any other user of the address.
3. Call `start`. To bring the application up to date, pass the caller's
   image to `install`. No image is included. Its authenticity, the
   decision to write it and steady power are the caller's. After an
   interrupted installation the owner refuses everything: cut the power
   and begin again with a new one.
4. `enable(Servo::Correct(Mode::STILL))` starts correction. Still is the
   only mode the source names. `Mode::from_raw` takes one the caller
   knows. `samples` returns up to ten Hall positions, the oldest first,
   and their age at the end of the transfer.
5. `calibrate` measures the gyro offsets with the servo off and the
   phone at rest. `set_gains` needs the servo on. `store` writes both to
   flash, replacing the factory's values. Linux always stores right
   after calibrating. Here it is a separate call.
6. `stop` waits for a calibration or a flash write still in progress and
   switches the servo off. Retry it until it succeeds before removing
   power, also after an error or a dropped future.

Linux only writes the off command. This driver also waits for the ready
state, and for the running state after enabling correction. Both states
are named in `IsOISReady`. The `enable` wait is the one to look at first
if a real module times out.

## SPI range readout

1. Obtain exclusive access to a known, initialized VL53L8-family
   endpoint. A separate trusted owner controls acquisition. Use mode 3
   at up to 3 MHz. Construct `vl53l8::Layout` with the actual 4×4 or 8×8
   grid, one through four target slots per zone and the optional
   `Fields`. The reader requires the public metadata, common, count,
   distance and target-status blocks. Include `Fields::MOTION` only for
   the matching public indicator block. `Layout::bytes` ranges from 128
   through 3364 bytes.
2. Construct `vl53l8::Controller` with the SPI client and maximum read
   payload, at least four bytes. `start` selects page zero, checks
   device 0xf0 and revision 0x0c separately, then restores page two.
   The sole writes are to the page selector. `page_pending` tracks
   unconfirmed release, including a dropped future.
3. In worker context call `read` with a paced `hw::Bound` and a byte
   buffer. After a data-ready interrupt use a zero limit to sample once.
   A timeout leaves the last accepted count unchanged. A four-byte status
   read brackets each frame on both sides, including split transfers.
   The reader rejects device errors, a changing stream count, mismatched
   header and footer IDs, inconsistent block headers or excess targets.
   Unknown revisions and block layouts report distinct `Unsupported`
   errors. SPI has no target ACK. A high data line can produce a bad ID
   or device status. Adapter removal reports `Gone`.
4. `Frame` borrows the wire bytes. Read a `zone` and its reported
   `hit` entries in native order. Check the raw status or use
   `TargetStatus::from_raw`. Distances preserve signed quarter
   millimetres. Rate, uncertainty and reflectance fields retain their
   fractional bits. `motion` exposes the two global words, status,
   aggregate counts and 32 raw levels. The caller maps aggregates and
   zones and chooses which returns to use. `Frame::parse` also accepts
   an independently captured complete frame with the same layout.
5. On an interrupted transaction recover the adapter before `start` or
   `stop`. A fresh `start` preserves duplicate suppression. `stop`
   releases a pending page and clears the remembered count. Stop the
   reader before handing back power or acquisition control.

See [tests/ranging.rs](../google-lwis/tests/ranging.rs) for pin interrupt
delivery through LWIS to a USI worker.

## Image sensors

Construct `Sensor::new(address, chip)`. The caller selects the profile
from trusted hardware information and supplies the mode table. The
driver checks the identity in `start`. Use ordinary `Controls` for single exposures or an
`Exposure` request for the other supported capture modes.

| Chip | Address width | Frame controls | Extra operations |
| --- | --- | --- | --- |
| IMX471 | 16 | Group hold, global digital gain | Static FD and single defects, pattern |
| IMX858 | 16 | Group hold, 3-bit integration shift, two-exposure RAW10 FDOL | Temperature, pattern, frame counter, control readback |
| IMX858 linear | 16 | 3-trio RAW10, single integration, frame length and analogue gain | Byte-wide stream gate |
| OV13B10 | 16 | Three-byte exposure and split digital gain | Phase-compensated orientation, pattern |
| OV02B10 | 8 | Page one refresh and blanking offset | Page three stream control and delayed standby |
| GC02M1B | 8 | Byte-safe shutter and timing changes, sixteen analogue stages and residual gain | Pattern and output dimensions on page one |
| S5KGNK | 16 | Binned RAW10, word-wide frame length, integration and analogue gain | Reset-bank ID read and word-wide stream gate |
| ISOCELL | 16 | Caller-selected page, limits, hold and counter | S5KJN5 profile, pattern and bounded standby poll |

1. Read IMX471 defect banks with `defects` while idle. `Defects` owns
   space for five FD and 299 single coordinates. It exposes valid data
   only after a complete read. Retry limits are explicit.
2. Supply `Setup` to `configure` while stopped. The table can initialize
   the chip or select a mode. Exclude stream enable and hold. The driver
   checks all direct writes before changing any register. The caller
   validates any indirect-window effects and per-mode timing restrictions.
   Set `verify` to read back width and height where supported. OV02B10
   requires caller-verified geometry.
3. Express analogue and digital gain in units of 1/1024. Use `Gain::minimum`
   or choose values within `chip.limits()`. `Controls::timed` rounds
   intervals up to line periods and extends the frame to preserve the
   exposure margin. Mode validation budgets the primary long packets,
   all C-PHY copies and filler, and frame markers. Use `Mode::outputs`
   for the complete packet budget and allow for PHY overhead separately.
4. Establish orientation and receiver Bayer order. Call `stream_on`,
   issue serialized `update` calls with increasing request IDs, then
   `stream_off` or `stop`. Stop reselects the stream bank even if an
   interrupted transfer changed pages. A failed transfer may have
   partially latched. Recover the adapter, stop and configure afresh.

### IMX858 single-exposure V4L2 controls

The [public IMX858 V4L2 port](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/i2c/imx858.c#L1-L36)
describes a 3-trio RAW10 mode. Its [probe](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/i2c/imx858.c#L405-L414)
reads the same ID as `Chip::Imx858`. The caller must select a control
profile from independent knowledge of the sensor mode.

| Profile | Analogue request | Frame length limit | Writes on a single-exposure update |
| --- | --- | --- | --- |
| `Chip::Imx858Linear` | 1× to 16× | 65,535 lines | Frame length, coarse integration and analogue code |
| `Chip::Imx858` | 2× to 1,000× | 65,532 lines | Group hold, automatic-extension control, coarse shift, frame length, integration, analogue and digital gain |

Choose `Imx858Linear` for the [linear control interface](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/i2c/imx858.c#L163-L223)
with its [byte stream gate](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/i2c/imx858.c#L290-L318).
Use `Controls` with a minimum of four exposure lines, a 48-line margin
and unity digital gain. `Gain::from_sony_code` accepts native analogue
codes 0 through 960 for this profile. The existing `Chip::Imx858`
continues to support shifted, staggered and seamless transitions.
Its extra features, control readback and standby polling require that
profile and its corresponding register banks.

The linear profile bounds the active area by the published
[3840 × 2736 format](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/i2c/imx858.c#L244-L259). The caller supplies the table,
dimensions, minimum frame length, line clocks and actual rate. Verify
the mode is stopped, unshifted and single-exposure and initialize any
other fields the mode needs. After a reset use the settling intervals
below. Arrange enough blanking time for the three control transfers.
A shrinking frame shortens the integration first. No group hold or
frame counter is assumed. After a failed update, stop and reinitialize.
Drain the receiver and allow the required standby interval externally
before reusing or disconnecting the sensor.

### S5KGNK single exposure

Select `Chip::S5kgnk` for the published 3-trio C-PHY binned RAW10
control format up to 4032 × 3024. Supply the output dimensions, clock,
line length, minimum frame length and link for the chosen mode. Confirm
all per-mode restrictions independently. Start from the reset bank.
`start` reads ID `0x08ef` at offset zero before any page write. Supply
trusted reset, initialization and mode writes to `configure`, including
the required waits between phases using `Write::delay`. An empty table
requires a stopped and already configured sensor. Only enable `verify`
if the module supports CCS output size readback.

The driver restores page `0x4000` after setup and before each stream
change. It owns both bytes at `0x0100`. Partial writes and nonzero
standby words on that page are rejected. Use four or more integration
lines with a 16-line frame margin. Analogue gain spans 1× to 32× in
steps of 1/32. Request unity digital gain. This profile issues only the
three published controls. Program changes within blanking because
there is no group hold in this sequence. On a shrinking frame, exposure
is shortened first to keep the frame margin. After a failed transfer,
recover and stop before reset and full reconfiguration. The driver has
no confirmed frame counter for this profile. Quiesce the receiver and
observe the module's drain interval externally before power removal.
Orientation, pattern, HDR and remosaic controls remain unsupported.

### Receiver dimensions and auxiliary packets

The [receiver output](https://github.com/Trijal08/kernel-mainline/commit/895d3b259129f5508a2cd39b1555dac696f42c82)
can include margins beyond the active sensor size. Keep the active
width and height in `Mode`. Call `Mode::delivered` with the full width
and height for the receiver, or `Mode::layout` when both sizes agree.
Use `Mode::outputs(chip, layouts)` with this primary layout first,
followed by all other packet streams from the same mode. It checks
the complete group at minimum frame length, including line markers
and a single pair of frame markers per virtual channel. Use the
returned `csi2::frame::Multiplex` for receiver routing. Size the
[native writer](../google-lwis/README.md#native-raw10-image-capture)
for the entire transmitted extent. A buffer sized for the visible
crop alone may be too small.

The [Linux receiver filters](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L304-L358)
describe primary RAW10 and a quarter-height RAW10 sideband on another
virtual channel. One path also receives embedded data on the primary
channel. The [capture tests](../google-lwis/tests/camera.rs) check
the active filters and sample placement using synthetic dimensions.
The model's `Frame::window` places the active pixels at caller-supplied
offsets, even inside a RAW packing group. Margin samples are zero in
the model. Auxiliary data remain opaque. The caller verifies all
stream dimensions and packet types for the selected sensor mode.

### Reset and resume timing

For IMX858 the [sensor power timing](https://android.googlesource.com/kernel/devices/google/caimito/+/0633781a1238e79027f78068ced4035c8df63769%5E!/)
and [separate stream delay](https://android.googlesource.com/kernel/devices/google/caimito/+/604e0c60fcc1c94facf1ec9efab8fdffcce39863)
establish separate first-access and first-stream limits. The
[corrected T6/T8 timing](https://android.googlesource.com/kernel/devices/google/caimito/+/24b851fad661689c567467fa93410c120d86d51d)
also applies before reading the ID or writing settings. The
[later startup](https://github.com/LineageOS/android_kernel_google_gs-6.1_devices/blob/ba698eb0f2346c989675398171b045d486534f60/google/caimito/dts/zuma-komodo-camera.dtsi#L361-L362)
and [resume](https://github.com/LineageOS/android_kernel_google_gs-6.1_devices/blob/ba698eb0f2346c989675398171b045d486534f60/google/caimito/dts/zuma-komodo-camera.dtsi#L778-L779)
intervals differ from the earlier examples. Obtain both intervals for
the actual module and clock. The driver supplies no defaults.

On each cold start or resume after reset, record the later of master
clock stabilization and reset release on the HAL clock. Call
`Sensor::after_reset(edge, timing)` on a new or stopped owner. Supply
`sensor::ResetTiming` with both durations measured from that edge.
If the platform has already covered both waits, omit the call.

`start` waits until `registers_at` before any ID or bank selection.
`stream_on` waits until `stream_at` before enabling transmission.
Configuration time counts toward the latter limit. Both deadlines can
be used to schedule an adapter loan. Cancellation during either wait
has no bus effects. The owner retains the absolute times through
`stop`, and a new edge can extend them. Use the same monotonic clock
throughout. After a transaction has begun, apply normal adapter and
sensor recovery before reuse.

### Exposure and frame confirmation

For `Chip::Imx858` free-running capture use `Exposure::Long` in either
`Setup::controls` or `Sensor::update`. Use `Mode::lines32` for durations
beyond one 16-bit register. The driver applies the smallest supported
shift using the chip driver's strict intermediate limit and rounds the
coarse count up. Requests beyond 128 × 65,484 lines fail before writes.
A shifted frame permits hardware extension. `Applied::frame_lines`
describes the programmed interval before extension. Use
`Applied::long_lines` for effective integration. A regular `Controls`
update clears both the shift and automatic extension. The caller checks
per-mode timing steps and excludes external synchronization (MCSS)
when using long exposures.

For `Chip::Imx858` staggered RAW10 use a verified two-image FDOL table with
`Exposure::Staggered`. Supply the table's full readout length and
minimum frame in line periods. The owner checks the mode bit at 0x3190,
including on an adopted sensor, and budgets both image streams. It rounds
integrations and the frame up to eight lines before converting to
double-line units. It accounts for the prior short integration during
a transition. Both gains and both coarse settings share one hold when
streaming. The common Linux adapter uses three positions for staggered
fields. The IMX858 descriptor only populates two. This implementation
uses 0x0224, 0x0216 and 0x0218 from the sensor's own second bank, also
confirmed in its mode table. Use a stopped sensor and matching setup
for changes outside a supported seamless group.

Use `Mode::imx858_outputs` to preflight the complete C-PHY or D-PHY
packet group before setup. After setup, `Sensor::imx858_outputs` also
checks the active control banks. Select `Imx858Output::Short` with
a distinct VC for staggered RAW10. For a single-exposure table with
phase pixels, select `PhaseRows` for full-width quarter-height data or
`PhaseGrid` for half-width half-height data. The second filter uses
user-defined type 0x30 on the primary channel with RAW10 packing.
These helpers check rate and geometry. The caller verifies the table's
actual VC and phase settings. See the
[paired capture integration](../google-lwis/tests/paired.rs).

`Sensor::wait_frame` checks the live counter on `Chip::Imx858` and enabled
ISOCELL profiles. A failed wait leaves the stream running. The source
can skip counters or wrap to zero. After the documented sensor latency,
`Sensor::verify_imx858` checks dimensions, line clocks, bit depth and
both active control banks. Allow enough time for the last exposure in
`sensor::Timeouts::standby` when configuring the owner. Standby
confirmation during teardown is bounded and retryable. `Chip::Imx858` checks
for standby before any table or initial exposure writes, including
when adopting an existing mode. A live sensor blocks setup until the
prior user stops it or the owner resets it. Stopping an interrupted
live transition clears pre-shutter and fast mode immediately after
the stream-off command, before the standby poll.

### Live IMX858 transitions

`Sensor::seamless` accepts the target `Mode` and `Exposure`, a borrowed
delta table, a frame extension duration and the existing synchronization
role. Both modes must share a seamless group, RAW10 dimensions, pixel
clock and physical link. Check that group and prepare the receiver for
the new VC and data type before switching. Use unshifted exposures
throughout. The driver checks line and frame lengths, FDOL selection and
the set of fields writable during a live change.

Use increasing frame IDs shared with `Sensor::update`. On the first SOF
call `extend` to preserve prior integration and allow for the requested
delay and any staggered readout overlap. On the second call `switch` to
write FAST_MODETRANSIT_CTL, the delta, both applicable banks and the
27-bit pre-shutter count under group hold. The pre-shutter calculation
uses the destination's nominal frame rate, the prior active height and
the sensor's 2750 µs setup time. MCSS master or slave selection adjusts
the count by 50 lines. On the third call `complete` to clear and check
the one-shot bits and verify active controls and geometry. A dropped
session after `extend` leaves the longer frame in effect. Interruption
during switching or cleanup requires `stop` or a fresh `start`. The owner
remembers any hold and uncleared one-shot controls for recovery.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Power | T3 | A property and two Kani harnesses cover partial startup, repeated reset and master-clock domain ordering |
| Power control | T2 | Five scripted scenarios and four hardware integration tests cover delays, cancellation, failure, independent shutdown, sharing and recovery |
| Wire | T3 | Four properties and eight Kani harnesses for widths, register prefixes, direction bits, identity, window bounds, focus encoding and travel, and slot identity |
| Control | T2 | Twenty scenarios for I²C, SPI, streams, frame order, OIS time, alias cleanup, single-message drives, cancellation and faults |
| CCI sequencer | T2 | Six tests cover all write-only profiles, line routing, capacity, sub-microsecond holds, byte NACKs, timeout, cancellation and recovery |
| Optics fields | T3 | Two generated tests and five Kani harnesses for split positions, loader payloads and checksums, DSP startup fields and modes |
| Optics commands | T2 | Fifteen tests covering AF, acknowledgements, shared service access, install framing, faults and cancellation |
| Focus retry | T2 | Thirteen tests: off by default, count and spacing, every kind of bus error, split writes, exhaustion, timeout, removal and cancellation, one of them generated. Over CCI a refused write recovers and is repeated, a stalled one is not, and removal is swept over all 283 accesses. Without the retry ten of them fail |
| SEM1217S | T2 | Twenty tests: refusal of an unidentified chip, boot, servo, cancellation, calibration, flash, gains, samples, installation and its failures. Two of them are generated tests, for the samples against the published conversion and for the gains. Two Kani harnesses cover every sample buffer and every gain. Removal is swept over all 1111 CCI accesses of a session, and at 163 points of the 18057 of an installation |
| Sensor fields | T3 | Eleven generated tests and fifteen Kani harnesses for geometry, reset and frame timing, shifts, paired readout margins, pre-shutter, gains, bank controls, defect alignment and crop offsets |
| Sensor control | T2 | Forty-eight scenarios covering all profiles, reciprocal gain codes, complete receiver windows, cold and resumed reset timing, stream recovery, diagnostics, packed image data, shifted and staggered requests, live transitions and interrupted holds |
| Ranging fields | T3 | Four Kani proofs and two properties cover identity, readiness, result sizes, compact decoding, motion, target status, byte lanes and split reads |
| Ranging control | T2 | Twelve scenarios include all 512 layouts, mid-frame replacement, malformed blocks, cancellation, transport and page-release failures |
| Integration | T2 | Seven tests covering `Send`, fence and sync audits, and removal across 307 generic CCI, 709 paged CCI, 3458 staggered and live-switch HSI2C, 525 IMX858 linear HSI2C, 751 S5KGNK HSI2C, 1604 optics HSI2C, 768 generic USI SPI and 420 VL53L8 USI SPI accesses. A full synthetic 32 KiB application also traverses CCI and HSI2C FIFOs |

The power-stack futures with GENI, PM8008, GDSC, GCC and TLMM
use 2136 B for startup and 2160 B for shutdown on x86-64 debug.

With `NopHal` and a CCI port over `ZeroMmio` on x86-64 debug, start,
execute, frame, page read and stop futures use 1360, 1512, 1760, 1600
and 1352 B. Lens move and stop use 1376 and 1472 B. Sensor start, defect
read, configure, stream on, update, stream off and stop use 1472, 1368,
2344, 1744, 2496, 1384 and 1408 B. Frame counter wait and IMX858
readback use 1216 and 2232 B. Staggered configure and update use
2376 and 2512 B. A hardware-sequenced update uses 2224 B. Live extension, switching and confirmation use
1856, 2264 and 2328 B. SEM1215S start, set, stop and install use 1744, 1320, 1472
and 2280 B. LC898128 start, apply and stop use 1416, 1416 and 1424 B.
SEM1217S start, enable, calibrate, set gains, samples, install and stop
use 1432, 1664, 1720, 1192, 1112, 2248 and 1656 B.
With a USI SPI host and the same stubs, VL53L8 start, read and stop use
1208, 1072 and 1232 B.

`camera_ctrl_wasm_demo` exercises a stream and exposure update under
WASI. `camera_sensor_wasm_demo` reads defects, configures synthetic
geometry, updates integration, packs an image row, drives a binned
S5KGNK analogue update, budgets a second virtual channel and exercises a shifted 2.5 second exposure
before switching live to two integrations.
`camera_lens_wasm_demo` moves and parks a lens while a second
peripheral handles stabilization. `camera_range_wasm_demo` reads two
returns from one zone over simulated SPI. The Criterion
target covers list validation, frame dispatch, OV13B10 program creation
and focus encoding. No benchmark numbers are available.

An external model check replayed 29 register lists assembled from the
published chip drivers, including upstream CCI and vendor byte tables.
All 5699 writes passed preflight and the expected geometry and control
fields were observed over three frames per list, including both IMX858
staggered banks. A second check drove all six directed transitions
between three published IMX858 modes using their 48, 50 and 48 write
deltas. Each completed with the expected frame and integration banks.
Both checks used synthetic links. No register lists are shipped.

A host comparison against the linked Linux S5KGNK and linear IMX858
control routines exercised every legal analogue gain code at the
minimum and maximum integration. Across 3,908 settings the register
addresses, widths and values matched for all 19,540 frame length,
integration, gain and stream gate writes.

A separate comparison against the published C routines checked all
5120 focus codes across both split formats, 10,240 register writes, 22
stabilizer commands and the loader checksum and version on a synthetic
application. The register addresses and values matched throughout.

An independent host comparison ran the public ST ULD identity,
ready and raw-result C functions over the model's 512 synthetic
layouts. Stream counts, temperatures, 20,480 zones, 25,597 reported
targets and the motion arrays matched. All 512 deliberately corrupted
footer IDs were rejected. This checks decoder compatibility with the
published routines. It does not identify a deployed firmware format.

## Known gaps

This crate does not contain proprietary sensor mode tables, autofocus
algorithms, OIS firmware images, external sync setup, HDR fusion,
private calibration interpretation or Linux userspace
packet parsers. It reports confirmed commands and assumes the supplied
lens timing is sufficient. The sparse model decodes bus framing, register
bytes and FIFO accesses. The sensor model also decodes banked register
state, latches and generated rows. Real settling time, optics, exposure
latency and calibration contents require independent validation.
For the SEM1217S the source shows no focus position register, no mode
other than still, and neither the meaning of the Hall and offset units nor
the status after centering. The factory's rewrite of the calibration
memory at 0xc000 is left out. The driver has only run against its model.
The SEM1215 OIS profile selection, proprietary calibration formats and
LC898128 firmware download remain external. VL53L8 readout requires
caller-confirmed ULD compatibility. Firmware loading, ranging setup
and shutdown, emitter control, calibration and all private or alternate
output formats remain external. The SPI target model emits synthetic
frames and has an externally timed interrupt. No physical sensor or
board has been tested.
