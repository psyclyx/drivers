# OnePlus 15 (SM8850)

What this repository drives on the OnePlus 15 (`infiniti`, boards 24831 and
24863, SoC "canoe"), and what it does not. Everything here is model-only:
nothing has run on the phone. Each crate's README lists its own evidence and
gaps.

## References

All under `~/projects/drivers/reference/` in the main checkout (gitignored,
so not in a worktree; read them there, never copy vendor source here).

| Path | What |
|---|---|
| `phones/infiniti/infiniti-24831.{dts,nodes}` | production device tree, overlays applied. `.nodes` lists the enabled nodes; it decides what is on the phone. Built on `canoe-v2.dts`, the base with the modem; `modemless/` holds the same on `canoep-v2.dts`, which lacks IPA and the SMEM mailbox, and board 24863 |
| `android_device_oneplus_sm8850-common/modules.load*` | modules the phone loads (lineage-24.0, 025f3da9) |
| `android_device_oneplus_infiniti` | board configuration (17e40e73) |
| `android_kernel_oneplus_sm8850` | Qualcomm SoC drivers, 6.12 (b41ca28f) |
| `android_kernel_oneplus_sm8850-modules` | display, camera, video, audio, WLAN, GPU, NFC and Oplus modules (68e2422e) |
| `android_kernel_oneplus_sm8850-devicetrees` | device tree sources (b15fc521) |
| `linux` | mainline, sparse. Prefer it where it supports the block (Linux calls the SoC `kaanapali`/`sm8850`) |

A loaded module is not proof of a device: the lists cover several phones.
Check `.nodes` first.

## Covered

| Area | Blocks |
|---|---|
| Power votes | RPMh RSC/TCS and command DB, RPMh clocks and regulators (ARC, VRM, XOB, PBS), BCM voter and the canoe NoCs (`qcom-icc`), AOSS QMP, PDC and PCIe PDC, CRM, RPMh stats, system PM violators |
| Clocks | `qcom-cc` for canoe: GCC, GPUCC and GX, DISPCC, VIDEOCC, CAMCC, CAMBISTMCLKCC, EVACC, TCSRCC, their PLL types; `qcom-gdsc` rows; MMRM |
| SoC | `qcom-tlmm` canoe; LLCC with EDAC and PMU; SCMI and CPUCP (mailbox, log, fast, performance); DCVS, memlat, bwmon4/5; `qcom-lpm` cluster modes, CPUSS sleep stats; `qcom-tsens` v2 rows; LMH; MPAM; SDEI; watchdog; GIC CPU classes; Gunyah doorbell, message queue, resource manager, mem-buf |
| PMICs | SPMI arbiter v8; the PMK8850, PMH0101, PMH0110, PMIH010x, PMH0104, PMD802x, PMR735D parts: GPIO, PON, RTC, SDAM, PWM, temp alarm, ADC5 gen4, BCL v5, flash, AMOLED ECM, eUSB2 repeater, HV haptics (SPMI and SoundWire), power telemetry, ECID, voltage adjustment index, restart reason (reboot to recovery or bootloader) |
| Charging | PMIC GLINK: battery manager, UCSI, altmode, ADC, log; the NU1669 wireless receiver and the HL7603 converter |
| Storage and buses | MSM PCIe root complex and PHY with CRM; UFS QMP v4-canoe PHY and host rows, ICE and HWKM; M31 eUSB2 PHY; QMP USB3/DP combo for canoe; `dwc3-msm`, WCD939x USB subsystem switch; GENI and GPI rows; SDHCI row; EUD |
| Wireless | Peach WLAN (WCN786x) in `ath11k` over `mhi`, CNSS power sequencing and QMI; its Bluetooth part: shared power (`qcom-wcn-power`), setup from the shared peripheral core on and HCI on two wires (`hci-uart`), SoundWire audio ports (`btfm-swr`). The setup was read off the stock library, see below; SN-series NFC and eSE |
| Display and input | SDE for canoe with its hardware votes, DSI 2.10 and PHY v7.2, 3 nm DP PLL and DP controller, DSC, HDCP, writeback, the phone's panels; Synaptics S3910 touch over the HBP bus, ultrasonic fingerprint, MKH100A cover sensor, IR blaster |
| GPU | Adreno 840 (gen8-2-1): GMU, HFI, hardware scheduling, preemption, recovery; its SMMU; hardware fences, IPCLite, synx |
| Camera | CPAS, CDM 2.2, CSIPHY 2.4.0, CSID 1080, MC-TFE 1080, lite paths, TPG 1.0.4, ICP v2.1 (its firmware runs IPE and OFE), JPEG 780; sensor and lens control, EEPROM, flash; TOF8806 |
| Video | canoe v2 VIDC (HFI gen 2+), EVA/CVP |
| Audio | GPR, AudioReach (SPF, PRM, audio packet), LPASS CDC macros and clock manager, LPI pins, SoundWire masters, WCD939x, TFA98xx, `lpass-bt-swr`, USB audio offload. SLIMbus 1.5 is written, but its node is disabled on this phone |
| Remote processors, security, trace | canoe PAS (ADSP, CDSP, modem, SoCCP, SPSS), SPCOM and SPSS utilities, SMP2P/IPCC/SMEM rows, FastRPC and CDSP resource manager, memshare, minidump, dump table, ramoops; SMMU rows (QTB500, `qsmmu-v500`), SMMU proxy; smcinvoke, TME, QCE and BAM 1.7, TRNG, TZ log; CoreSight additions (UETM, secure ETR, trace NoC, CSR) |
| Modem data | IPA v5.5 with its GSI, `rmnet_ipa`, the SMP2P handshake with the modem, SMEM mailbox |

## Not covered

No driver source is published for these, so there is nothing to follow:

* the satellite chips (`cetc,rsmc`, `oplus,702_satellite`) and the ICC
  microcontroller (`oplus,icc_mcu_dev`)
* the PMIC watchdog (`pon_pmicwd`): no published driver binds its node
* the optical stabilisers. The stock sensor configuration names `dw9828c` for
  the main camera and `akm7323` for the telephoto, on buses of the sensor DSP,
  which runs them. The published tree has no driver for either. Its comments
  name other chips (`bu63169`, `sem1217s`); `camera-ctrl` drives the SEM1217S,
  which this phone probably does not have
* the exact TFA98xx amplifier, from published source. The stock tuning file
  points to a TFA9865 MN1A3, which `tfa98xx` supports

Written from the stock software, not from published source:

* the setup of the WCN786x Bluetooth. Power, wiring, SoC IDs and the wake byte
  are published, the commands are not. `hci-uart` follows the stock library
  `android.hardware.bluetooth@1.0-impl-qti.so` of CPH2745 17.0.2.301. The
  evidence is static reading only, and nothing ran on hardware. Before
  Bluetooth the host loads a peripheral core, which the chip shares with UWB,
  and a security core, then starts Bluetooth. The files are `brhperifw`,
  `brhperinv`, `tmel_peach`, `brhbtfw` and `brhbtnv` with the ROM version, on
  the phone's Bluetooth partition. The line runs at 4 Mbit/s. Two points are
  open and need the caller's consent: the address command (the stock way, an
  NVM tag, needs none) and simultaneous discovery with wideband speech. The
  [README](../drivers/bluetooth/hci-uart/README.md) names the evidence for
  each step

Published, but not written here:

* the camera front end's clock votes through the CRM, VDC compression, and
  the audio processor's direct link to the WLAN
* the Oplus charging policy above the charger firmware
* IPA 5.5 offloads for WLAN and USB tethering

The display's firmware interface (`qcom,hfi-core`) is not needed: the engine
is driven through its registers, see `drivers/display/qcom-sde13`.

Left out on purpose: debug and test nodes, governors and cooling policy, and
the vendor's information nodes. They drive no hardware of their own.
