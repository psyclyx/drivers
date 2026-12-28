# OnePlus 15 (SM8850)

Branch `oneplus-15`. The standing instructions are `docs/agent-brief.md`;
this file adds what is specific to the phone. Scope: every device the
OnePlus 15 (`infiniti`, boards 24831 and 24863, SoC "canoe") enables that a
crate here does not drive yet, or drives only for another chip.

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

## Lanes

| Lane | Scope |
|---|---|
| rpmh | RPMh RSC/TCS and command DB, RPMh clocks and regulators (ARC, VRM, XOB, PBS), BCM voter and the canoe NoCs (`qcom-icc`), AOSS QMP, PDC and PCIe PDC, CRM (cesta), RPMh stats, system PM violators |
| clocks | `qcom-cc` for canoe: GCC, GPUCC and GX, DISPCC, VIDEOCC, CAMCC, CAMBISTMCLKCC, EVACC, TCSRCC, their PLL types; `qcom-gdsc` rows; MMRM |
| soc | `qcom-tlmm` canoe; LLCC with EDAC and PMU; SCMI and CPUCP (mailbox, log, fast, performance); DCVS, memlat, bwmon4/5; `qcom-lpm` cluster modes, CPUSS sleep stats; `qcom-tsens` v2 rows; LMH; MPAM; SDEI; watchdog; GIC ITS check; Gunyah doorbell, message queue, resource manager, mem-buf |
| pmic | SPMI arbiter v8; the PMK8850, PMH0101, PMH0110, PMIH010x, PMH0104, PMD802x, PMR735D parts: GPIO, PON, RTC, SDAM, PWM, temp alarm, ADC5 gen4, BCL v5, flash, AMOLED ECM, eUSB2 repeater, HV haptics (SPMI and SoundWire), power telemetry, ECID |
| charging | PMIC GLINK: battery manager, UCSI, altmode, ADC, log; the Oplus charging stack that runs on the host: VOOC/ADSP voocphy, UFCS, PPS, CPA, NU1669 wireless receiver, HL7603, dual-battery and impedance logic |
| io | MSM PCIe root complex and PHY with CRM; UFS QMP v4-canoe PHY and host rows, ICE and HWKM; M31 eUSB2 PHY; QMP USB3/DP combo for canoe; `dwc3-msm`, WCD939x USB subsystem switch; GENI and GPI rows; SDHCI row; EUD |
| wireless | Peach WLAN (WCN786x) in `ath11k` over `mhi`, CNSS power sequencing and QMI, direct link; Bluetooth on WCN786x with its SoundWire audio ports; SN-series NFC and eSE; IPA in its own lane |
| display | SDE for canoe, HFI core, DSI 2.10 and PHY v7.2, 3 nm DP PLL and DP controller, DSC/VDC, HDCP, writeback, the phone's panels; Synaptics S3910 touch over the HBP bus, ultrasonic fingerprint, MKH100A cover sensor, IR blaster, ICC MCU |
| gpu | Adreno 840 (gen8-2-1): GMU, HFI, hardware scheduling, preemption, recovery; its SMMU; hardware fences, IPCLite, synx |
| camera | CPAS, CDM 2.2, CSIPHY 2.4.0, CSID 1080, MC-TFE 1080, lite paths, TPG 1.0.4, ICP v2.1, IPE, OFE, JPEG 780, camera CRM; the phone's sensors, actuators, OIS, EEPROM, flash; TOF8806 |
| video | canoe v2 VIDC (HFI gen 2+), EVA/CVP |
| audio | GPR, AudioReach (SPF, PRM, audio packet), LPASS CDC macros and clock manager, LPI pins, SoundWire masters, WCD939x, TFA98xx, `lpass-bt-swr`, SLIMbus 1.5, USB audio offload |
| remote | canoe PAS (ADSP, CDSP, modem, SoCCP, SPSS), SPCOM and SPSS utilities, SMP2P/IPCC/SMEM rows, FastRPC and CDSP resource manager, memshare, minidump, dump table, ramoops; SMMU rows (QTB500, `qsmmu-v500`), SMMU proxy; smcinvoke, TME, QCE and BAM 1.7, TRNG, TZ log; CoreSight additions (UETM, secure ETR, trace NoC, CSR), RSMC and satellite control pins |
| ipa | IPA v5.5 with its GSI, `rmnet_ipa`, the SMP2P handshake with the modem, SMEM mailbox |

## Rules for this branch

- One worktree and branch per lane: `~/projects/drivers-worktrees/op15-<lane>`,
  `op15-<lane>`. Unlike the brief says, commit there, in small commits with
  this repo's message style. Never push, never touch another worktree, and
  never touch `main`, `n200` or `oneplus-15`.
- Extend a crate when the block is a revision of one it already drives: a
  row in its per-version table, with the Holi tests unchanged. Make a new
  crate when the programming model is another one. Say which in the README.
- A crate belongs to the lane whose scope names it. A change another lane
  needs is an additive one in the lowest layer; keep it small.
- Hardware facts come from the sources above. Cite the file and function.
  Never fill a gap with a guess: leave it out, return `Unsupported`, and put
  it under Known gaps. Firmware blobs and calibration belong to the caller.
- Nothing here has run on the phone. READMEs say "model-only".
- Debug and test nodes (`*-test`, `rdbg`, kernel hooks, log drivers with no
  device behind them) and pure software policy are out of scope. List what
  a lane leaves out, and why, in its report.
- Shared files (root `Cargo.toml`, `README.md`, `docs/roadmap.md`): add
  lines only, in place, never reorder.
