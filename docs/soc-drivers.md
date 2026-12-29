# Integrating SoC drivers
| Rendering | [Adreno on the N200](../drivers/gpu/adreno/tests/platform/main.rs) powers up through the real clock, power domain, SMMU and secure-call drivers. [One client over both GPUs](../subsys/gpu/tests/client/main.rs) checks isolation, faults, hangs and sleep. |

Pick the controller by IP block, silicon revision and attached devices.
The [crate index](../README.md#layout) links the drivers, their shared
families, protocol codecs, bus cores and host-side models. For a working
composition start with the integration tests below. Their addresses, power
supplies, timings, queues and peer responses belong to the test fixtures.

## Hardware references

Three LineageOS configurations motivated this work. They describe the mix of
devices and revisions. Each driver's README identifies the Linux routines,
register definitions or specifications it implements.

* For the Pixel 9 Pro, see the [Zuma Pro production overlay](https://github.com/LineageOS/android_kernel_google_gs-6.1_devices/blob/ba698eb0f2346c989675398171b045d486534f60/google/caimito/dts/zumapro-caiman-mp.dts),
  [module list](https://github.com/LineageOS/android_kernel_google_gs-6.1_devices/blob/ba698eb0f2346c989675398171b045d486534f60/google/caimito/insmod_cfg/init.insmod.caiman.cfg)
  and [Google kernel modules](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164).
  Check the enabled controller nodes as well as the module names. For
  example, the active CS35L41 amplifiers sit on SPI. The optional
  [battery limit recovery table](https://github.com/LineageOS/android_kernel_google_gs-6.1_devices/blob/ba698eb0f2346c989675398171b045d486534f60/google/zumapro/dts/zumapro-board-bcl.dtsi#L242)
  lists 23,670,000 kHz for the middle CPU cluster at stage two, followed
  by 2,450,000 kHz at stage three. The [limiter](../drivers/power/google-bcl/)
  rejects decreasing recovery ceilings. Leave staged recovery disabled
  unless the platform supplies verified limits.
* For the OnePlus Nord N200, see the [Holi platform](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/boot/dts/vendor/dre/holi.dts),
  [production overlay](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/boot/dts/vendor/dre/dre-20818-mtp-overlay.dts)
  and [attached devices](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/boot/dts/vendor/dre/dre-mtp-overlay.dtsi).
  The display and touch parts have multiple suppliers. Use the matching
  panel command set, sensor configuration and firmware.
* For the OnePlus 15, see the [device trees](https://github.com/LineageOS/android_kernel_oneplus_sm8850-devicetrees/tree/b15fc52171c5e52a2c52d03d2d6641d9ffdc95d7),
  [SoC drivers](https://github.com/LineageOS/android_kernel_oneplus_sm8850/tree/b41ca28f591b992d4a6141c14f253877a6f2420a),
  [vendor modules](https://github.com/LineageOS/android_kernel_oneplus_sm8850-modules/tree/68e2422e0ef71e3938f5b545256b53e4807093de)
  and [module lists](https://github.com/LineageOS/android_device_oneplus_sm8850-common/tree/025f3da91a5feb92acbbe5762a801e1ed545e12a).
  Build the tree on `canoe-v2.dts`, the base with the modem. The module
  lists cover several phones, so check the enabled nodes first.
  [OnePlus 15](oneplus-15.md) lists what is covered and what is not.

There is no machine selection or automatic probing of a phone. An embedder
chooses the drivers and passes resources from its own platform description.
Silicon tables such as PLL parents, pin functions, register offsets, PMU
programs and panel commands live with their respective blocks. The code
for a board's power rails, address map, interrupt routing and boot order
stays with the embedder. The GPU drivers run and isolate command streams.
Building those streams is a user-space driver's job.

## Checking pin assignments

An external replay used the active pin states from the two reference
trees. Only the caller supplied the mappings. The numbers below
count assignments, including repeated pin use for active and sleep
states. A state with separate mux and pad children contributes both.

| Block | Replay and integration notes |
| --- | --- |
| [Exynos pinctrl](../drivers/platform/exynos-pinctrl/) | All 101 assignments applied and read back. Five requests specified sleep fields on always-on banks. Check `Group::has_sleep` and omit unsupported sleep fields. The API takes a drive multiplier starting at one. The register code starts at zero. |
| [TLMM](../drivers/platform/qcom-tlmm/) | All 186 assignments applied after resolving one [reversed pin and function](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/boot/dts/vendor/qcom/holi-pinctrl.dtsi#L365-L377). The adjacent pull and direction settings and the [fingerprint ID reference](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/boot/dts/vendor/qcom/holi-mtp.dtsi#L131-L136) agree on GPIO 53. Select GPIO input. Use `Pad` for storage, including the pull-only eMMC return clock. |
| [LPASS LPI](../drivers/platform/lpass-lpi/) | Replaying 48 pad and mux settings in both directions produced 1,824 matching checks across the 19 pads. The [DMIC01](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/boot/dts/vendor/qcom/holi-lpi.dtsi#L1507) and [DMIC23](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/boot/dts/vendor/qcom/holi-lpi.dtsi#L1561) microphone data sleep requests spell the bias as `pull-down`. The replay requested `Pull::Down` explicitly. Verify the electrical bias before applying it. |
| [QPnP](../drivers/platform/qpnp/) and [MAX77779](../drivers/power/max77779/) | All four serial GPIO settings applied. Across ten QPnP settings and six simulated subtypes, 59 applied and one correctly rejected supply index one on a low-voltage pad with only supply zero. Probe the subtype before applying a supply selection. |

## Wiring a controller

1. Give each owner its MMIO window or a view of its parent bus. For example,
   an ACPM service can supply an I²C adapter and a PMIC arbiter can supply
   SPMI. A child driver uses the bus trait. A consumer of GPIO, clocks,
   regulators or resets takes a provider or a vote on one. Keep the provider
   alive until its last user has shut down.
2. Supply the memory, bus addresses and stream IDs for the chosen DMA
   domain. Keep mappings live until both the device and the IOMMU have
   retired them. Use the device-specific completion, recovery or reset path
   before recycling buffers. A cancelled wait may leave work in flight.
3. Run the control path in a context that can sleep. Provide the clock,
   barriers and diagnostics through [`hw`](../base/hw/). Deliver hardware
   events to the interrupt or poll path. Run deferred work in the caller's
   own executor. The driver README describes which values may be used from
   separate contexts and which need serialization.
4. Pass firmware, persistent data, calibration and policy explicitly.
   Firmware that requires authentication still needs a functioning trusted
   service. Model peers let tests control timing, error returns and resets.
   They give no evidence that production firmware will accept a particular
   image or memory layout.

## Compositions to run

The test crates may depend on multiple drivers. Their production libraries
depend only on the layers described in [the architecture](../ARCHITECTURE.md#layers-of-the-workspace).

### Power, clocks and wake sources

| Path | Example and boundary under test |
| --- | --- |
| Power | [Qualcomm CPU idle and RPM](../drivers/power/qcom-lpm/tests/idle.rs) and [Exynos system sleep](../drivers/power/exynos-pd/tests/sleep.rs) exercise low-power entry and wake decisions. [Exynos idle](../drivers/power/exynos-pd/tests/idle.rs) rechecks per-CPU, cluster and system deadlines after programming. [Domain recovery](../drivers/power/exynos-pd/tests/local.rs) handles a lost reply after the power request takes effect. |
| Clock recovery | [Exynos pads](../drivers/clock/exynos-cmu/tests/controller.rs) remain gated while firmware updates the source one bit at a time. [Qualcomm clocks](../drivers/clock/qcom-cc/tests/control.rs) check fractional dividers, PLL updates and reset pulse width. [CPU limits](../drivers/clock/qcom-epss/tests/control.rs) verify interrupt acknowledgement and retry a reasserted limit. [Power domains](../drivers/power/qcom-gdsc/tests/domain.rs) preserve the settling interval across cancelled rail votes. |
| Sleep recovery | [Timer readback](../drivers/power/qcom-lpm/tests/timer.rs) covers both CPU return orders. [Reprogramming](../drivers/power/qcom-lpm/tests/recheck.rs) blocks an obsolete wake deadline. [RPM over GLINK](../drivers/platform/qcom-rpm/tests/restart.rs) rejects votes from an earlier firmware boot. |
| PMU interrupts | [CPU partitions](../drivers/perf/arm-pmu/tests/ppi.rs) route a shared PPI number to distinct PMU handlers and let one CPU mask overflow while its peer continues counting. |
| Wake sources | [GPIO and AoC interrupts](../drivers/platform/exynos-pinctrl/tests/wake.rs) check effective PMU masks and read service IDs before IRQ dispatch. [GIC snapshots](../drivers/irq/gic/tests/bringup.rs) capture pending SPIs on an aborted suspend. [GIC recovery](../drivers/irq/gic/tests/faults.rs) exercises a stalled redistributor wake and a partial interrupt route write. |
| Voltage changes | [S2MPG14/15](../drivers/power/s2mpg14/tests/levels.rs), [PM8008](../drivers/power/pm8008/tests/recovery.rs), [RT6160](../drivers/power/rt6160/tests/control.rs) and [RPM](../drivers/power/qcom-rpm-regulator/tests/votes.rs) finish delayed voltage changes across lost replies, cancellation and recovery. |
| Camera supplies | [An ACPM GPIO](../drivers/power/slg51002/tests/supplies.rs) drives chip select for a second PMIC. [Runtime idle](../drivers/power/slg51002/tests/control.rs) releases optional converters while retaining chip select. |
| Remote processor supplies | [Qualcomm PIL and RPM](../drivers/platform/qcom-pas/tests/rpm.rs) uses one connection for clocks and LDO performance levels. The test cancels startup and shutdown before and after each firmware request. |
| PMIC interrupts | [SPMI interrupt handling](../drivers/platform/qcom-spmi/tests/pic.rs) batches up to eight lines per page and checks shared latches when the summary is late. [USB Power Delivery](../drivers/usb/qcom-pdphy/tests/stack.rs) negotiates a contract using the same arbiter. [I²C PMIC recovery](../drivers/i2c/qcom-i2c-pmic/tests/recovery.rs) checks STAT training and recovery at every transfer boundary. |
| RTC alarms | [S2MPG14](../drivers/power/s2mpg14/tests/acpm.rs) fires both comparators over the ACPM service. [PMK8350](../drivers/platform/qpnp/tests/clock.rs) signals the SPMI arbiter across a counter wrap. |

### Charging and temperature

| Path | Example and boundary under test |
| --- | --- |
| Battery warnings | [Droop interrupts](../drivers/power/max77779/tests/droop.rs) retain simultaneous threshold events through cancellation. [VIMON](../drivers/power/max77779/tests/vimon.rs) drains a triggered capture. The [clock limiter](../drivers/power/google-bcl/tests/governor.rs) applies and releases frequency ceilings. [RTC scratch](../drivers/power/s2mpg14/tests/audit.rs) retains an overcurrent timeout through the ACPM interface. |
| PMIC energy | [ODPM counters](../drivers/power/s2mpg14/tests/odpm.rs) verify calibrated measurements, shared rails, suspend and recovery after an interrupted snapshot. [Thermistor tests](../drivers/power/s2mpg14/tests/meter.rs) check first conversions, independent warning and fault limits, shared meter reset and polling for edges that share an ADC code. |
| Thermal trips | [Window selection](../subsys/thermal/tests/window.rs) and [TSENS](../drivers/thermal/qcom-tsens/tests/control.rs) rearm the nearest edges. [TMU](../drivers/thermal/gs-tmu/tests/retune.rs) changes thresholds without disturbing pending events. [Modem reports](../drivers/thermal/cp-thermal/tests/controller.rs) exercise registration and sample invalidation. |
| Accelerator cooling | [GCIP voting](../drivers/thermal/gs-cooling/tests/gcip.rs) combines host, governor and notifier limits. [Edge TPU](../drivers/accel/google-edgetpu/tests/cooling.rs) handles bus-speed restrictions and suspended updates. [GXP](../drivers/accel/google-gxp/tests/cooling.rs) restores its accepted limit on a new boot. |
| Sensor recovery | [TM7](../drivers/iio/qcom-vadc/tests/retune.rs) acknowledges stale directions after a trip window changes. [S2MPG15](../drivers/power/s2mpg14/tests/ntc_timing.rs) preserves thermistor setup and conversion delays through cancellation and reset. |
| Thermal management | [Cooling and clock votes](../drivers/thermal/gs-cooling/tests/ctrl.rs) cover shared ceilings and interrupted changes. [Qualcomm NTC inputs](../drivers/iio/qcom-vadc/tests/ntc.rs) cover battery measurement, threshold polarity, simultaneous IRQs and retry after partial acknowledgement. |
| Battery gauge | [Pack identification](../drivers/power/qcom-qg/tests/identity.rs) checks the same battery stays connected through acquisition. [SOC reporting](../drivers/power/qcom-qg/tests/soc.rs) carries a FIFO observation into the hardware register and retention page. [Learning](../drivers/power/qcom-qg/tests/learning.rs) retries an interrupted save without double counting. |
| Pack history | [Cycle counts](../drivers/power/max77779/tests/cycles.rs) survive interrupted storage updates. [Capacity health](../drivers/power/google-cpm/tests/health.rs), [temperature compensation](../drivers/power/google-cpm/tests/sensors.rs) and [time-to-full estimates](../drivers/power/google-cpm/tests/ttf.rs) use the supplied pack data. |
| Wireless power | [RA9530](../drivers/power/ra9530/tests/alignment.rs) checks transmitter identity before and after reading current and frequency. [Supply changes](../drivers/power/ra9530/tests/supply.rs) recheck negotiated power and coil calibration. |
| Charge limits | [Temperature and voltage tiers](../drivers/power/google-cpm/tests/battery.rs) set pack limits and [sustained heat](../drivers/power/google-cpm/tests/defender.rs) can pause charging while retaining system power. |
| Battery alarms | [Two PMICs](../drivers/power/qcom-bcl/tests/irq.rs) share an interrupt controller and [independent current limits](../drivers/power/qcom-bcl/tests/inputs.rs) survive interrupted changes. |
| Battery control | [DCP qualification](../drivers/power/qcom-smb5/tests/sweep.rs) exercises transient limits and droop. [QG, ADC5 and SMB5](../drivers/power/qcom-smb5/tests/dcp/mod.rs) run one charger through temperature changes, interrupted updates, termination and loss of authorization. [PD votes](../drivers/power/qcom-smb5/tests/pumps.rs) expire independently of the negotiated contract. |
| Charger initialization | [SMB5](../drivers/power/qcom-smb5/tests/startup.rs) checks safe startup and the legacy Type-C hold. [SDAM](../drivers/power/qcom-smb5/tests/sdam.rs) supplies charger status and voltage. [BQ25601D](../drivers/power/bq25600/tests/charger.rs) requires explicit selection because its part number is shared with the BQ25601. |
| Charge interruption | [SMB5 termination](../drivers/power/qcom-smb5/tests/termination.rs) can suspend input after charge completion. [LN8411](../drivers/power/ln8411/tests/converter.rs) confirms the pump is off before gate release. [MAX77779](../drivers/power/max77779/tests/paths.rs) keeps the boost delay after the switch opens. |
| Charging | [Programmable and inductive charging](../drivers/power/google-cpm/tests/devices.rs) and [parallel charging](../drivers/power/qcom-smb5/tests/parallel.rs) exercise contracts and supply handover. [Nested PMIC interrupts](../drivers/power/max77779/tests/irq.rs) cover shared enables and the charge path tests follow overcurrent warnings through derating and recovery. |

### Storage, memory and DMA

| Path | Example and boundary under test |
| --- | --- |
| Stream ownership | [SysMMU v9](../drivers/iommu/sysmmu-v9/tests/streams.rs) verifies stream identifiers and masks after resume. [S2MPU](../drivers/iommu/gs-s2mpu/tests/device.rs) rejects stale fault reports after rebinding and tests emergency isolation. |
| Fault recovery | [SMMUv2](../drivers/iommu/smmu-v2/tests/device.rs) holds a stalled request until the fault has cleared and requires a fresh report after rebinding. [GPI](../drivers/dma/qcom-gpi/tests/controller.rs) checks that a late fault cannot stop a new channel pair. [PL330](../drivers/dma/pl330/tests/faults.rs) blocks channel reuse until the previous event clears. |
| Storage | [Exynos UFS](../drivers/storage/ufs/tests/exynos.rs) and [Qualcomm UFS](../drivers/storage/ufs/tests/qcom.rs) share the UFS host. [SDHCI](../drivers/storage/sdhci/) includes the SDCC and CQHCI paths. |
| Storage clocks | [QMP power loss](../drivers/storage/ufs/tests/pm/collapse.rs) exercises interrupted rail and symbol clock changes. [SDCC recovery](../drivers/storage/sdhci/tests/msm.rs) blocks commands until the DLL and clock rate are restored. |

### Display, input and media

| Path | Example and boundary under test |
| --- | --- |
| Display handoff | [DSI and PHY](../drivers/display/qcom-dsi/tests/handoff.rs) and [SDE](../drivers/display/qcom-sde/tests/handoff.rs) check a running video configuration before takeover. [Low-power transitions](../drivers/display/qcom-dsi/tests/phy.rs) include interruption during ULPS. |
| Display interrupts | [MDSS dispatch](../drivers/display/qcom-sde/tests/mdss.rs) services a frame, a DSI video interrupt and a rotator completion arriving on the same parent. |
| Display | [CM4 and DSIM](../drivers/display/gs-cm4/tests/dsim.rs) cover both resolutions. The [panel audit](../drivers/display/gs-cm4/tests/audit.rs) interrupts each register access from startup through shutdown. The [MDSS panel stack](../drivers/display/mdss-panel/tests/stack.rs) runs from panel bias through fault recovery. |
| Input | [Key combinations](../drivers/input/gpio-keys/tests/combo.rs) combine ordered PMIC power edges and debounced GPIO keys. [In-cell touch](../drivers/input/touch-power/tests/incell.rs) uses a shared display reset and firmware replay. [Touch handoff](../drivers/input/google-tbn/tests/panel.rs) exercises bus arbitration with the coprocessor. |
| Camera | [CCI to TFE](../drivers/media/qcom-tfe/tests/sensor.rs) captures from a synthetic sensor. [CSIS and LWIS](../drivers/media/google-lwis/tests/pipeline.rs) schedule work on frame boundaries. [Sensor to ISP](../drivers/media/google-lwis/tests/camera.rs) checks RAW10 and RAW12 frames through capture and processing. [RAW10 write DMA](../drivers/media/google-lwis/tests/raw10.rs) covers packed and 16-bit samples, stride and destination bounds. [Continuous capture](../drivers/media/google-lwis/tests/raw10_stream.rs) reuses two DMA buffers and drains safely on starvation. [Ranging](../drivers/media/google-lwis/tests/ranging.rs) follows a GPIO interrupt through a USI worker to an SPI frame. |
| Media | [Warp, scale and JPEG](../drivers/media/exynos-mcsc/tests/compose.rs) and [warp to video encoder](../drivers/media/exynos-mfc/tests/compose.rs) share DMA surfaces across engines. |
| Protected video | [Secure buffers](../drivers/security/gs-secure-buffer/tests/audit.rs) forward a DMA loan to Trusty. [MFC](../drivers/media/exynos-mfc/tests/security/trusty.rs) binds the firmware and video buffers to the codec. |

### Audio and firmware

| Path | Example and boundary under test |
| --- | --- |
| Audio and USB | [SoundWire](../drivers/sound/wcd937x/tests/route.rs) turns codec signals into a bus schedule. [AoC USB](../drivers/usb/aoc-usb/tests/integration.rs) hands off isochronous queues with secondary events. |
| AoC sleep and reset | [Control](../drivers/platform/google-aoc/tests/control.rs) orders sleep, wake and memory requests. [AAudio](../drivers/sound/aoc-audio/tests/audit/mapped.rs) maps playback and capture buffers through that service. [Watchdog recovery](../drivers/platform/google-aoc/tests/recovery.rs) includes acknowledgement, sensor rail cycling and a retry after interrupted reset. |
| DSP audio | [Playback and capture](../drivers/sound/q6audio/tests/audit.rs), [listen](../drivers/sound/q6listen/tests/audit.rs) and [voice](../drivers/sound/q6voice/tests/transfer.rs) transfer samples through translated v500 mappings and check buffer ownership on reset. |
| Firmware | [GXP and Edge TPU](../drivers/accel/google-edgetpu/tests/offload.rs) share a loader, peer memory and fences. [AoC channels](../drivers/platform/google-aoc/tests/pair.rs) divide one memory lease between services. |

### Communication and radios

| Path | Example and boundary under test |
| --- | --- |
| Shared-memory messages | [SMQ over SMP2P](../drivers/platform/qcom-smp2p/tests/smq.rs) checks peer readiness, block ownership, queue wrap and restarts. The [bus test](../drivers/platform/qcom-smp2p/tests/audit.rs) uses SMEM, a TCSR lock and IPCC. |
| Cellular | [QRTR to IPA](../drivers/net/qcom-ipa/tests/stack.rs) uses GLINK, shared memory and IPCC. The [USB modem bridge](../drivers/net/qcom-ipa/tests/modem/bridge/usb.rs) uses DWC3 rings with modem-owned packet processing. [CPIF](../drivers/net/exynos-cpif/tests/stack.rs) negotiates with the packet processor. |
| Bluetooth | [Qualcomm serial DMA](../drivers/platform/qcom-geni/tests/serial_dma.rs) preserves data across baud changes. [HCI over UART](../drivers/bluetooth/hci-uart/tests/audit.rs) boots both radio families and exercises in-band wake. |
| WLAN firmware | [Adrastea](../drivers/wireless/ath10k/tests/adrastea.rs) uses three receive endpoints. Firmware capabilities determine whether the transmit length includes the HTC header. |
| WLAN services | [WCN3990 data paths](../drivers/wireless/ath10k/tests/management/path.rs) carry a Wi-Fi Aware match through to Ethernet. [Wi-Fi Direct](../drivers/wireless/brcmfmac/tests/p2p/negotiation.rs) exercises both group roles. [Station timing](../drivers/wireless/brcmfmac/tests/ftm.rs) checks the associated peer before starting a burst and before releasing a result. |
| WLAN sleep | [WCN3990 suspend](../drivers/wireless/ath10k/tests/management/sleep.rs) keeps the notification path active. A [wake indication](../drivers/wireless/ath10k/tests/management/wake.rs) can arrive before the firmware acknowledges suspend. |
| Wireless | [WCN3990](../drivers/wireless/ath10k/tests/stack.rs) passes WLAN firmware state from ICNSS to the data path. [WLAN and IPA](../drivers/wireless/ath10k/tests/wdi/mapping.rs) checks translations in both SMMU contexts. [GNSS](../drivers/gnss/exynos-gnss/tests/dma.rs) uses a DMA-backed serial bus. |

### Trace and diagnostics

| Path | Example and boundary under test |
| --- | --- |
| Trace | [Exynos](../drivers/trace/exynos-etr-miu/tests/bridge.rs) connects a CoreSight sink to a DWC3 endpoint through the MIU. [Qualcomm](../drivers/trace/qcom-qdss/tests/usb.rs) sends live ETR data through a bulk IN queue and reports overrun. |
| Debug status | [GSA](../drivers/security/google-gsa/tests/controller.rs) and [DBGC](../drivers/platform/exynos-dbgc/tests/channel.rs) report status independently. [Monitor and snapshot tests](../drivers/platform/exynos-snapshot/tests/lockup.rs) cover a revoked conduit and the four-byte timer exchange. |
| Reset records | [Ramoops](../drivers/platform/ramoops/tests/log.rs) recovers records from the previous boot. [DSS and DBGC](../drivers/platform/exynos-snapshot/tests/audit.rs) share per-core status. [Suspend records](../drivers/platform/exynos-snapshot/tests/suspend.rs) preserve timing across a simulated reset. [Qualcomm minidump](../drivers/platform/qcom-memdump/tests/smem.rs) publishes its table through SMEM with a [register trace buffer](../drivers/platform/qcom-memdump/tests/rtb.rs). |
| Monitor logs | [Exynos](../drivers/platform/exynos-seclog/tests/audit.rs) and [Qualcomm](../drivers/platform/qcom-tzlog/tests/audit.rs) exercise separate firmware handoffs and buffer ownership protocols. |

### Running selected tests

These commands run in the development shell.

```sh
cargo test -p halos-qcom-smp2p --test smq --test audit
cargo test -p halos-qcom-smb5 --test startup --test sdam --test termination
cargo test -p halos-ra9530 --test alignment
cargo test -p halos-touch-power --test incell
cargo test -p halos-google-lwis --test pipeline --test camera
cargo test -p halos-qcom-tfe --test sensor
cargo test -p halos-aoc-usb --test integration
cargo test -p halos-exynos-snapshot --test audit
cargo test -p halos-ath10k --test wdi --test management --test adrastea
cargo test -p halos-google-aoc --test control --test recovery
cargo test -p halos-qcom-cc --test control
```

## Differences from the reference drivers

These choices affect outlying inputs or particular register layouts.
The linked drivers describe how to reproduce them.

| Driver | Behavior to check when integrating |
| --- | --- |
| [Qualcomm EPSS](../drivers/clock/qcom-epss/) | A wrapping cycle count includes the transition from the maximum value to zero. The [reference calculation](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/cpufreq/qcom-cpufreq-hw.c#L223-L232) loses one cycle per wrap. |
| [Holi interconnect](../drivers/interconnect/qcom-icc/) | Clock requests round up to meet the requested bandwidth. The kernel truncates fractional hertz. In 786,432 comparisons, 65 rates crossed a kHz boundary. BIMC arbitration uses masked updates in place of the vendor's reversed mask and value arguments. Confirm the priority field widths on hardware. |
| [Qualcomm sleep timer](../drivers/power/qcom-lpm/) | Use the exact 19.2 MHz ratio for the full interval. The vendor conversion approximates the fractional part of waits of at least one second. A countdown that exceeds the register width saturates. |
| [Qualcomm fuel gauge](../drivers/power/qcom-qg/) | Taper interpolation uses a 64-bit product. The C expression can overflow a signed 32-bit intermediate. |
| [SMB5](../drivers/power/qcom-smb5/) | Temperature hysteresis cannot raise a hard charging cutoff. Nine of 262,144 simulated observations differed from the vendor algorithm at the hot boundary. |
| [RA9530](../drivers/power/ra9530/) | A failed or cancelled alignment read clears the filter. A failed current read in the C worker contributes a zero sample. End-of-transfer retries stop early when the receiver reports its output is already off. |
| [MAX77779](../drivers/power/max77779/) | A learned full capacity of zero invalidates a history record. Zero also denotes an unset minimum in the reference filter. |
| [Google battery current limiter](../drivers/power/google-bcl/) | The optional frequency recovery ramp is disabled by default. The [published second stage](https://github.com/LineageOS/android_kernel_google_gs-6.1_devices/blob/ba698eb0f2346c989675398171b045d486534f60/google/zumapro/dts/zumapro-board-bcl.dtsi#L240-L250) gives CPU cluster 1 a ceiling of 23,670,000 kHz followed by 2,450,000 kHz. The driver rejects that decrease. It does not infer a replacement frequency. |
| [ILI7807S](../drivers/input/ili7807s/) | The second intermediate X coordinate in a high-resolution gesture uses an eight-bit shift, consistent with the other coordinates. The vendor routine shifts by four. Standard gestures are unaffected. |
| [Pablo VOTF](../drivers/media/pablo-votf/) | C2AGENT writer five, frame size and first token use the explicit register tables. The generic C address calculations disagreed for 2,284 of 81,104 generated fields. |

## Evidence and limits

Read each crate's verification section alongside its API. Arithmetic and
wire layouts have unit tests, property tests and bounded proofs. Models
exercise lifecycle, ordering, cancellation, device removal and recovery.
WASI examples run the same library against a software device. QEMU tests
cover the existing emulated controllers and transports. These checks do
not establish that any of the phones boots or that its peripherals have been
validated on hardware.

Several paths depend on external information. Examples include camera
tuning and proprietary ISP programs, radio firmware and calibration,
secure services and hardware-specific power limits. See [sensor and lens
control](../drivers/media/camera-ctrl/), [LWIS](../drivers/media/google-lwis/),
[Exynos power management](../drivers/power/exynos-pd/),
[wireless firmware](../drivers/wireless/brcmfmac/) and
[trusted services](../drivers/security/trusty-smc/) for the relevant contracts.
Do not transfer a fixture's operating points, charging policy or thermal
limits to hardware without independent validation.
