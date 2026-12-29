# drivers

Pure, verified, high-performance Rust reimplementations of Linux device
drivers that any kernel can embed, and that compile to WebAssembly.

A driver here never touches hardware, memory it did not receive, time, or a
lock. It is a state machine over plain data; every effect goes through a trait
the caller implements. The hardware knowledge comes from the Linux sources
(register sequences, timeouts, quirks); Linux's concurrency, allocation and
scheduling do not come along.

See [`ARCHITECTURE.md`](ARCHITECTURE.md) for the contract and
[`CLAUDE.md`](CLAUDE.md) for the working rules. The
[SoC driver guide](docs/soc-drivers.md) maps the Arm, Google Tensor,
Samsung Exynos and Qualcomm components to their providers, models and
integration tests.

[Getting started](#getting-started) · [Drivers](#drivers-by-device-class) · [Shared crates](#shared-crates-and-harnesses) · [Verification](#verification)

## Layout

Directories group crates by layer (`ARCHITECTURE.md`, "Layers of the
workspace"), drivers by device class, and each model sits in `model/`
inside its crate. Every crate declares its layer in
`[package.metadata.drivers] role`; packages keep the `pure-` prefix, code
names the bare lib (`use hw::..`, `use nvme::..`). A dependency may only
point down the layers, and never from one driver to another.

### Drivers by device class

Each row links to a driver or family crate and its model where available.

#### Audio (18)

| Class | Crate | Role |
|-------|-------|------|
| sound | [`pure-aoc-audio`](drivers/sound/aoc-audio/) | AoC PCM, compressed audio, microphones, call and media control over service IPC + [`pure-aoc-audio-model`](drivers/sound/aoc-audio/model/) |
| sound | [`pure-bolero`](drivers/sound/bolero/) | Qualcomm Bolero 2.x and LPASS CDC 2.8 receive, transmit and voice-activation macros + [`pure-bolero-model`](drivers/sound/bolero/model/) |
| sound | [`pure-cirrus-dsp`](drivers/sound/cirrus-dsp/) | Family crate for Cirrus HALO DSP register protocol, firmware and coefficient loader + [`pure-cirrus-dsp-model`](drivers/sound/cirrus-dsp/model/) |
| sound | [`pure-cs35l41`](drivers/sound/cs35l41/) | Cirrus Logic CS35L41 smart amplifier with SPI and HALO speaker protection + [`pure-cs35l41-model`](drivers/sound/cs35l41/model/) |
| sound | [`pure-hda`](drivers/sound/hda/) | Intel HD Audio controller and codecs with the scoped generic parser; sync verb submit/poll, `Escalation` command-mode ladder (`sound/hda/{core,common,controllers/intel.c,codecs/generic.c}`) + [`pure-hda-model`](drivers/sound/hda/model/) (controller, virtual codec, stream DMA) |
| sound | [`pure-hda-core`](drivers/sound/hda-core/) | Family crate for hda/sof: the HD Audio controller and stream descriptor register layouts, the `LLCH` capability walk, the shared stream descriptor steps (`include/sound/hda_register.h`, `sound/hda/core/ext`) |
| sound | [`pure-q6audio`](drivers/sound/q6audio/) | Qualcomm QDSP6 audio service clients over APR for AFE, ASM and ADM + [`pure-q6audio-model`](drivers/sound/q6audio/model/) |
| sound | [`pure-q6apm`](drivers/sound/q6apm/) | Qualcomm AudioReach graphs, shared memory streams and LPASS resource votes + [`pure-q6apm-model`](drivers/sound/q6apm/model/) |
| sound | [`pure-q6listen`](drivers/sound/q6listen/) | Qualcomm Listen Stream Manager for keyword detection and look-ahead capture over APR + [`pure-q6listen-model`](drivers/sound/q6listen/model/) |
| sound | [`pure-q6voice`](drivers/sound/q6voice/) | Qualcomm ADSP CVD voice manager, vocoder stream and voice processor + [`pure-q6voice-model`](drivers/sound/q6voice/model/) |
| sound | [`pure-qcom-swr`](drivers/sound/qcom-swr/) | Qualcomm LPASS SoundWire bus manager, command FIFO and banked streams + [`pure-qcom-swr-model`](drivers/sound/qcom-swr/model/) |
| sound | [`pure-qcom-uaudio`](drivers/sound/qcom-uaudio/) | Qualcomm USB audio QMI stream service and DSP DMA leases + [`pure-qcom-uaudio-model`](drivers/sound/qcom-uaudio/model/) |
| sound | [`pure-sia8109`](drivers/sound/sia8109/) | SI-IN SIA8109 amplifier with one-wire mode selection + [`pure-sia8109-model`](drivers/sound/sia8109/model/) |
| sound | [`pure-tfa98xx`](drivers/sound/tfa98xx/) | NXP/Goodix TFA986x, TFA9873 and TFA9874 smart amplifiers with container tuning + [`pure-tfa98xx-model`](drivers/sound/tfa98xx/model/) |
| sound | [`pure-sof`](drivers/sound/sof/) | Sound Open Firmware host side for Intel cAVS 1.5–2.5 / ACE 1.0–3.0 DSPs: chip rows, core power/reset/stall, ROM handshake and HD Audio code-loader download (Skylake/Kabylake: the code-loader DMA in BAR 4), `FW_READY`, IPC3 and IPC4 channels (sync submit/poll + `async` wrapper), IPC4 library loading, D0i3, firmware image parsing (`XMan`, Reef, `$AE1`/`$AM1`), panic/oops decode → `Escalation` (`sound/soc/sof/{ipc3,ipc4,loader,core}*.c`, `sound/soc/sof/intel/{hda-dsp,hda-loader,hda-ipc,hda-stream,hda-ctrl,hda-loader-skl,cnl,mtl,lnl}.c`) + [`pure-sof-model`](drivers/sound/sof/model/) (DSP, ROM incl. Skylake's code-loader DMA, minimal IPC3/IPC4 firmware with library loading) |
| sound | [`pure-usb-audio`](drivers/sound/usb-audio/) | USB Audio Class 1/2 over [`pure-usb`](subsys/usb/): class descriptors, format/rate selection, the UAC2 clock walk, isochronous sizing with feedback (`sound/usb/{card,stream,format,clock,endpoint,pcm,quirks}.c`); model in [`pure-usb-model`](subsys/usb/model/) |
| sound | [`pure-wcd937x`](drivers/sound/wcd937x/) | Qualcomm WCD9370 and WCD9375 SoundWire codec, microphone and headset control + [`pure-wcd937x-model`](drivers/sound/wcd937x/model/) |
| sound | [`pure-wcd939x`](drivers/sound/wcd939x/) | Qualcomm WCD9395 SoundWire codec with headphone, earpiece, four converters and microphone supplies + [`pure-wcd939x-model`](drivers/sound/wcd939x/model/) |

#### Buses and peripherals · I²C, PCI, serial, SPI, USB and virtio (28)

| Class | Crate | Role |
|-------|-------|------|
| i2c | [`pure-i2c-acpm`](drivers/i2c/i2c-acpm/) | Google ACPM Speedy PMIC register adapter + [`pure-i2c-acpm-model`](drivers/i2c/i2c-acpm/model/) |
| i2c | [`pure-i2c-designware`](drivers/i2c/i2c-designware/) | Synopsys DesignWare I2C master: timing math, FIFO transfers, abort decoding, SDA recovery, the dw PCI table and platform (`platdrv`) configuration; an Intel LPSS function composes with [`pure-intel-lpss`](drivers/platform/intel-lpss/) (`drivers/i2c/busses/i2c-designware-*.c`) + [`pure-i2c-designware-model`](drivers/i2c/i2c-designware/model/); model-only |
| i2c | [`pure-i2c-i801`](drivers/i2c/i2c-i801/) | Intel ICH/PCH SMBus host: every transaction type, block buffer and byte-by-byte, PEC, kill, Host Notify (`drivers/i2c/busses/i2c-i801.c`) + [`pure-i2c-i801-model`](drivers/i2c/i2c-i801/model/) (ICH9 SMBus with SPD EEPROMs) |
| i2c | [`pure-qcom-cci`](drivers/i2c/qcom-cci/) | Qualcomm camera control interface I2C master and synchronized writes + [`pure-qcom-cci-model`](drivers/i2c/qcom-cci/model/) |
| i2c | [`pure-qcom-i2c-pmic`](drivers/i2c/qcom-i2c-pmic/) | Qualcomm I2C PMIC bridge and interrupt concentrator + [`pure-qcom-i2c-pmic-model`](drivers/i2c/qcom-i2c-pmic/model/) |
| pci | [`pure-exynos-pcie`](drivers/pci/exynos-pcie/) | Samsung Exynos Gen3 PCIe root complex, PHY, iATU, MSI and link power + [`pure-exynos-pcie-model`](drivers/pci/exynos-pcie/model/) |
| pci | [`pure-qcom-pcie`](drivers/pci/qcom-pcie/) | Qualcomm SM8850 PCIe root complex: PHY sequence, state manager program, ECAM, stream table, link power, speed changes and hand-over while the system sleeps (`drivers/pci/controller/pci-msm.c`) + [`pure-qcom-pcie-model`](drivers/pci/qcom-pcie/model/); model-only |
| pci | [`pure-s51xx-pcie`](drivers/pci/s51xx-pcie/) | Samsung S51xx external modem PCIe endpoint + [`pure-s51xx-pcie-model`](drivers/pci/s51xx-pcie/model/) |
| serial | [`pure-pl011`](drivers/serial/pl011/) | Arm PrimeCell PL011 UART with the ST, NVIDIA and SBSA variants (`drivers/tty/serial/amba-pl011.c`) + [`pure-pl011-model`](drivers/serial/pl011/model/) |
| serial | [`pure-uart8250`](drivers/serial/uart8250/) | 8250/16550-family UART: autoconfig, startup, termios, FIFO data path (`drivers/tty/serial/8250/8250_port.c`, `8250_pci.c` class rows) + [`pure-uart8250-model`](drivers/serial/uart8250/model/) |
| spi | [`pure-intel-spi`](drivers/spi/intel-spi/) | Intel PCH/PCU SPI flash controller: hardware and software sequencers, flash descriptor, regions, access permissions, protected ranges, BIOS write protection, the flash through [`pure-spi-nor`](spec/spi-nor/) (`drivers/spi/spi-intel{,-pci}.c`) + [`pure-intel-spi-model`](drivers/spi/intel-spi/model/); model-only |
| usb | [`pure-aoc-usb`](drivers/usb/aoc-usb/) | Google AoC USB service, xHCI context and isochronous ring handoff over IPC + [`pure-aoc-usb-model`](drivers/usb/aoc-usb/model/) |
| usb | [`pure-dwc3`](drivers/usb/dwc3/) | Synopsys DesignWare USB3 DRD (DWC_usb3/31/32): core bring-up, event buffer, dual-role switch handing the xHCI window to the caller, gadget mode (endpoint commands, TRB rings, ep0 SETUP/DATA/STATUS machine, halts, dequeue, isochronous endpoints started by frame number with the STAR 9001202023 probe, bulk streams with the NoStream restart, TX FIFO resizing), power management, endpoint offload, `dwc3-pci`/`dwc3-haps` glue tables (`drivers/usb/dwc3/{core,gadget,ep0,drd,host,dwc3-pci}.c`) + [`pure-dwc3-model`](drivers/usb/dwc3/model/) (core with event buffer, endpoint commands, TRB processing, a virtual host on the cable servicing isochronous intervals by frame number and bulk streams, the xHCI model in its window) |
| usb | [`pure-dwc3-exynos`](drivers/usb/dwc3-exynos/) | Exynos9 DWC3 and xHCI glue, role transitions, shared DisplayPort votes and power + [`pure-dwc3-exynos-model`](drivers/usb/dwc3-exynos/model/) |
| usb | [`pure-dwc3-msm`](drivers/usb/dwc3-msm/) | Qualcomm USB3 MSM wrapper with QSCRATCH, role and power management, DBM and GSI offload + [`pure-dwc3-msm-model`](drivers/usb/dwc3-msm/model/) |
| usb | [`pure-wcd939x-usbss`](drivers/usb/wcd939x-usbss/) | WCD939x USB-C analog switch: USB, charger, DisplayPort AUX and headset routing with surge recovery (model-only) + [`pure-wcd939x-usbss-model`](drivers/usb/wcd939x-usbss/model/) |
| usb | [`pure-eusb-repeater`](drivers/usb/eusb-repeater/) | Single-port eUSB2 to USB 2.0 I2C repeater power and analog tuning + [`pure-eusb-repeater-model`](drivers/usb/eusb-repeater/model/) |
| usb | [`pure-qcom-eusb2-repeater`](drivers/usb/qcom-eusb2-repeater/) | Qualcomm PMIC eUSB2 repeater enable, tuning and role workaround + [`pure-qcom-eusb2-repeater-model`](drivers/usb/qcom-eusb2-repeater/model/) |
| usb | [`pure-exynos-usbdrd`](drivers/usb/exynos-usbdrd/) | Exynos USB DRD, eUSB2, Synopsys USB and DisplayPort combo PHY + [`pure-exynos-usbdrd-model`](drivers/usb/exynos-usbdrd/model/) |
| usb | [`pure-max77759`](drivers/usb/max77759/) | MAX77759 and MAX77779 USB Type-C port controller and BC1.2 detector + [`pure-max77759-model`](drivers/usb/max77759/model/) |
| usb | [`pure-qcom-eud`](drivers/usb/qcom-eud/) | Qualcomm EUD USB mux, cable state and charger handoff + [`pure-qcom-eud-model`](drivers/usb/qcom-eud/model/) |
| usb | [`pure-qcom-pdphy`](drivers/usb/qcom-pdphy/) | Qualcomm PMIC USB Power Delivery PHY over SPMI + [`pure-qcom-pdphy-model`](drivers/usb/qcom-pdphy/model/) |
| usb | [`pure-qmp-usbdp`](drivers/usb/qmp-usbdp/) | Qualcomm QMP v3 USB3 and DisplayPort combo PHY + [`pure-qmp-usbdp-model`](drivers/usb/qmp-usbdp/model/) |
| usb | [`pure-qusb2`](drivers/usb/qusb2/) | Qualcomm QUSB2 v2 UTMI PHY, calibration, power management and D+/D- wake detection + [`pure-qusb2-model`](drivers/usb/qusb2/model/) |
| usb | [`pure-m31-eusb2`](drivers/usb/m31-eusb2/) | M31 eUSB2 PHY behind a Qualcomm wrapper, with its repeater and debugger hand-over (model-only) + [`pure-m31-eusb2-model`](drivers/usb/m31-eusb2/model/) |
| usb | [`pure-thunderbolt`](drivers/usb/thunderbolt/) | Thunderbolt/USB4 host: NHI DMA rings with interrupt mapping and throttling, the control channel (CRC-32C frames, sync submit/poll, Linux's retries, plug events and notifications acknowledged), router and adapter configuration space, USB4 router operations and buffer allocation, paths and PCIe/USB3/DisplayPort tunnels with credits, link bandwidth accounting, USB3 release/reclaim and DP bandwidth allocation mode, Thunderbolt 1-3 device routers (link controller, lane bonding, TMU, plug events, Titan Ridge PCIe L1 and xHCI), the software connection manager with hot plug and sleep (`drivers/thunderbolt/{nhi,pci,ctl,switch,usb4,cap,path,tunnel,tb,lc,tmu}.c`) + [`pure-thunderbolt-model`](drivers/usb/thunderbolt/model/) (NHI and a tree of USB4 and Titan Ridge routers with DP adapters and monitors, recording wrong sequences); model-only |
| usb | [`pure-xhci`](drivers/usb/xhci/) | xHCI host controller with suspend, secondary event rings and external producers; feature `usb` implements `usb::HostController` (`XhciHost`) (`drivers/usb/host/xhci*.c`) + [`pure-xhci-model`](drivers/usb/xhci/model/) (xHC with root hub and virtual devices) |
| virtio | [`pure-virtio`](drivers/virtio/virtio/) | virtio PCI (modern/legacy) and MMIO transports, split/packed virtqueues; device classes as features: net, blk, scsi, console, rng, input, gpu (2D), balloon, Trusty IPC (`drivers/virtio/`, `virtio_{net,blk,scsi,console}.c`, `virtio-rng.c`, `drm/virtio/`) + [`pure-virtio-model`](drivers/virtio/virtio/model/) |

#### Clocks, interrupts, timers, RTCs and watchdogs (22)

| Class | Crate | Role |
|-------|-------|------|
| clock | [`pure-exynos-cmu`](drivers/clock/exynos-cmu/) | Exynos Zuma clock management units, serial clocks and Q-channel control + [`pure-exynos-cmu-model`](drivers/clock/exynos-cmu/model/) |
| clock | [`pure-gs-dvfs`](drivers/clock/gs-dvfs/) | Google Tensor ACPM frequency and voltage scaling with ECT and FVMAP + [`pure-gs-dvfs-model`](drivers/clock/gs-dvfs/model/) |
| clock | [`pure-qcom-cc`](drivers/clock/qcom-cc/) | Qualcomm Holi and canoe (SM8850) clock controllers, resets and frequency measurement + [`pure-qcom-cc-model`](drivers/clock/qcom-cc/model/) |
| clock | [`pure-qcom-mmrm`](drivers/clock/qcom-mmrm/) | Qualcomm multimedia peak current budget for camera, video, vision and display clocks |
| clock | [`pure-qcom-epss`](drivers/clock/qcom-epss/) | Qualcomm EPSS CPU performance domains and CPUCP L3 votes + [`pure-qcom-epss-model`](drivers/clock/qcom-epss/model/) |
| clock | [`pure-qcom-rpmcc`](drivers/clock/qcom-rpmcc/) | Qualcomm SMD RPM clock and oscillator votes + [`pure-qcom-rpmcc-model`](drivers/clock/qcom-rpmcc/model/) |
| clock | [`pure-qcom-rpmhcc`](drivers/clock/qcom-rpmhcc/) | Qualcomm RPMh oscillator, clock buffer and IPA clock votes for SM8850 + [`pure-qcom-rpmhcc-model`](drivers/clock/qcom-rpmhcc/model/) |
| clock | [`pure-s5910`](drivers/clock/s5910/) | S5910 SPMI DCXO buffer power sequences + [`pure-s5910-model`](drivers/clock/s5910/model/) |
| irq | [`pure-apic`](drivers/irq/apic/) | x86 local APIC (xAPIC MMIO, x2APIC MSRs behind a caller trait), its timer and IPIs, and the I/O APIC (`arch/x86/kernel/apic/{apic,io_apic,ipi,x2apic_*}.c`) + [`pure-apic-model`](drivers/irq/apic/model/) |
| irq | [`pure-gic`](drivers/irq/gic/) | Arm GICv3 (distributor, redistributors, system-register CPU interface behind a caller trait) and GICv2 (`drivers/irqchip/irq-gic{-v3,,-common}.c`) + [`pure-gic-model`](drivers/irq/gic/model/) |
| irq | [`pure-gic-its`](drivers/irq/gic-its/) | Arm GICv3 interrupt translation service: PCIe messages to LPIs, with their tables + [`pure-gic-its-model`](drivers/irq/gic-its/model/) |
| irq | [`pure-qcom-mpm`](drivers/irq/qcom-mpm/) | Qualcomm Holi 96-source MPM wake controller and RPM sleep handoff + [`pure-qcom-mpm-model`](drivers/irq/qcom-mpm/model/) |
| irq | [`pure-qcom-pdc`](drivers/irq/qcom-pdc/) | Qualcomm power domain controller of SM8850: wakeable interrupts, also of PCIe + [`pure-qcom-pdc-model`](drivers/irq/qcom-pdc/model/) |
| rtc | [`pure-pl031`](drivers/rtc/pl031/) | Arm PrimeCell PL031 RTC with the ST variants, calendar from [`pure-rtc`](spec/rtc/) (`drivers/rtc/rtc-pl031.c`) + [`pure-pl031-model`](drivers/rtc/pl031/model/) |
| rtc | [`pure-rtc-cmos`](drivers/rtc/rtc-cmos/) | MC146818 RTC + CMOS NVRAM: update-safe time read/set, alarms, interrupts, NVRAM, calendar from [`pure-rtc`](spec/rtc/) (`drivers/rtc/{rtc-cmos,rtc-mc146818-lib}.c`) + [`pure-rtc-cmos-model`](drivers/rtc/rtc-cmos/model/) |
| timer | [`pure-arm-timer`](drivers/timer/arm-timer/) | Arm generic timer: rate, counter width, one-shot clockevent, event stream, frame grants, SPI selection, counter access save and restore, errata table (`drivers/clocksource/arm_arch_timer.c`) + [`pure-arm-timer-model`](drivers/timer/arm-timer/model/) |
| timer | [`pure-exynos-mct`](drivers/timer/exynos-mct/) | Exynos multi-core timer v3 clocksource and per-CPU clock events + [`pure-exynos-mct-model`](drivers/timer/exynos-mct/model/) |
| timer | [`pure-hpet`](drivers/timer/hpet/) | IA-PC HPET: enable/validate, counter, clockevent comparators, FSB/MSI route (`arch/x86/kernel/hpet.c`) + [`pure-hpet-model`](drivers/timer/hpet/model/) |
| timer | [`pure-pit`](drivers/timer/pit/) | Intel 8253/8254 PIT: clockevent, clocksource latch, TSC-calibration arithmetic (`drivers/clocksource/i8253.c`, `arch/x86/kernel/{i8253,tsc}.c`) + [`pure-pit-model`](drivers/timer/pit/model/) |
| watchdog | [`pure-exynos-wdt`](drivers/watchdog/exynos-wdt/) | Samsung Zuma dual-cluster S3C2410 watchdog with programmable pretimeout + [`pure-exynos-wdt-model`](drivers/watchdog/exynos-wdt/model/) |
| watchdog | [`pure-qcom-core-hang`](drivers/watchdog/qcom-core-hang/) | Qualcomm secure per-CPU stall detector + [`pure-qcom-core-hang-model`](drivers/watchdog/qcom-core-hang/model/) |
| watchdog | [`pure-qcom-wdt`](drivers/watchdog/qcom-wdt/) | Qualcomm MSM APSS watchdog + [`pure-qcom-wdt-model`](drivers/watchdog/qcom-wdt/model/) |

#### Displays, GPUs, accelerators and LEDs (26)

| Class | Crate | Role |
|-------|-------|------|
| accel | [`pure-gcip-mailbox`](drivers/accel/gcip-mailbox/) | Family crate for Shared Callisto and Rio accelerator mailbox and DMA queues + [`pure-gcip-mailbox-model`](drivers/accel/gcip-mailbox/model/) |
| accel | [`pure-google-edgetpu`](drivers/accel/google-edgetpu/) | Google Rio Edge TPU control and submission engine + [`pure-google-edgetpu-model`](drivers/accel/google-edgetpu/model/) |
| accel | [`pure-google-gxp`](drivers/accel/google-gxp/) | Google Callisto DSP management controller + [`pure-google-gxp-model`](drivers/accel/google-gxp/model/) |
| display | [`pure-bochs`](drivers/display/bochs/) | Bochs/QEMU DISPI display over the MMIO BAR or I/O ports: mode set, byte order, panning, blanking, EDID (`drivers/gpu/drm/tiny/bochs.c`) + [`pure-bochs-model`](drivers/display/bochs/model/) |
| display | [`pure-exynos-decon`](drivers/display/exynos-decon/) | Samsung Exynos DECON mixer, DSC, DQE and output controller + [`pure-exynos-decon-model`](drivers/display/exynos-decon/model/) |
| display | [`pure-exynos-dp`](drivers/display/exynos-dp/) | Samsung Exynos DisplayPort source, AUX, SST link training and audio + [`pure-exynos-dp-model`](drivers/display/exynos-dp/model/) |
| display | [`pure-exynos-dpp`](drivers/display/exynos-dpp/) | Samsung Exynos display preprocessor, DMA and writeback + [`pure-exynos-dpp-model`](drivers/display/exynos-dpp/model/) |
| display | [`pure-exynos-dsim`](drivers/display/exynos-dsim/) | Samsung Exynos DSIM host and D-PHY + [`pure-exynos-dsim-model`](drivers/display/exynos-dsim/model/) |
| display | [`pure-exynos-g2d`](drivers/display/exynos-g2d/) | Samsung Exynos G2D standalone image compositor, scaler and job manager + [`pure-exynos-g2d-model`](drivers/display/exynos-g2d/model/) |
| display | [`pure-exynos-hdcp`](drivers/display/exynos-hdcp/) | Samsung DisplayPort authentication client for the Trusty HDCP service + [`pure-exynos-hdcp-model`](drivers/display/exynos-hdcp/model/) |
| display | [`pure-gs-cm4`](drivers/display/gs-cm4/) | CM4 OLED controller with DSC, variable refresh and low-power modes + [`pure-gs-cm4-model`](drivers/display/gs-cm4/model/) |
| display | [`pure-mdss-panel`](drivers/display/mdss-panel/) | Qualcomm MDSS DSI panel command sets, CABC and status reads + [`pure-mdss-panel-model`](drivers/display/mdss-panel/model/) |
| display | [`pure-qcom-dp`](drivers/display/qcom-dp/) | Qualcomm DisplayPort source with the version 8 combo PHY and 3 nm PLL (SM8850) + [`pure-qcom-dp-model`](drivers/display/qcom-dp/model/) |
| display | [`pure-qcom-hdcp`](drivers/display/qcom-hdcp/) | Qualcomm HDCP 2.2 client for DisplayPort over a trusted application + [`pure-qcom-hdcp-model`](drivers/display/qcom-hdcp/model/) |
| display | [`pure-qcom-dsi`](drivers/display/qcom-dsi/) | Qualcomm 6G DSI v2.4 and v2.10 hosts, v3 and v7.2 D-PHY + [`pure-qcom-dsi-model`](drivers/display/qcom-dsi/model/) |
| display | [`pure-qcom-rotator`](drivers/display/qcom-rotator/) | Qualcomm SDE R3 rotator, downscaler and register DMA queues + [`pure-qcom-rotator-model`](drivers/display/qcom-rotator/model/) |
| display | [`pure-qcom-sde`](drivers/display/qcom-sde/) | Qualcomm Snapdragon Display Engine 6.6 + [`pure-qcom-sde-model`](drivers/display/qcom-sde/model/) |
| display | [`pure-qcom-cesta`](drivers/display/qcom-cesta/) | Qualcomm display side of the CESTA hardware voter (SM8850) + [`pure-qcom-cesta-model`](drivers/display/qcom-cesta/model/) |
| display | [`pure-qcom-sde13`](drivers/display/qcom-sde13/) | Qualcomm Snapdragon Display Engine 13.0 (SM8850) + [`pure-qcom-sde13-model`](drivers/display/qcom-sde13/model/) |
| display | [`pure-qcom-wled`](drivers/display/qcom-wled/) | Qualcomm WLED5 SPMI backlight, torch and flash + [`pure-qcom-wled-model`](drivers/display/qcom-wled/model/) |
| display | [`pure-simplefb`](drivers/display/simplefb/) | Firmware framebuffer: `screen_info`/EFI GOP/`simple-framebuffer` validation, formats, BAR relocation (`simplefb.c`, `sysfb/{simpledrm,efidrm}.c`, `firmware/sysfb*.c`) + [`pure-simplefb-model`](drivers/display/simplefb/model/) |
| gpu | [`pure-adreno`](drivers/gpu/adreno/) | Qualcomm Adreno 619 "holi" GPU: power, command processor, per-process address spaces, recovery (`drivers/gpu/drm/msm/adreno/a6xx_{gpu,gmu}.c`) + [`pure-adreno-model`](drivers/gpu/adreno/model/) |
| gpu | [`pure-adreno-gen8`](drivers/gpu/adreno-gen8/) | Qualcomm Adreno 840 (gen8.2.1) GPU behind its GMU: firmware start, power votes, one ring, several that preempt each other, or the firmware's scheduler, per-process address spaces, recovery + [`pure-adreno-gen8-model`](drivers/gpu/adreno-gen8/model/) |
| gpu | [`pure-mali-csf`](drivers/gpu/mali-csf/) | Arm Mali CSF GPU, architecture 11 (tTUx, Mali-G715): reset, firmware, address spaces, queue groups, tiler heap and recovery ([design](docs/gpu-design.md)) + [`pure-mali-csf-model`](drivers/gpu/mali-csf/model/) |
| leds | [`pure-qcom-flash`](drivers/leds/qcom-flash/) | Qualcomm PM6150L three-channel and PMH0101 four-channel MV flash and torch + [`pure-qcom-flash-model`](drivers/leds/qcom-flash/model/) |
| leds | [`pure-qcom-tri-led`](drivers/leds/qcom-tri-led/) | Qualcomm tri-colour LED current sinks and shared PBS control + [`pure-qcom-tri-led-model`](drivers/leds/qcom-tri-led/model/) |

#### DMA, interconnects and IOMMUs (19)

| Class | Crate | Role |
|-------|-------|------|
| dma | [`pure-pl330`](drivers/dma/pl330/) | Arm PL330 DMAengine and Exynos address extension + [`pure-pl330-model`](drivers/dma/pl330/model/) |
| dma | [`pure-qcom-bam`](drivers/dma/qcom-bam/) | Qualcomm BAM system DMA pipes, command lists and scatter-gather queues + [`pure-qcom-bam-model`](drivers/dma/qcom-bam/model/) |
| dma | [`pure-qcom-gpi`](drivers/dma/qcom-gpi/) | Qualcomm GPI paired serial DMA channels, event rings and QUP sequencer commands + [`pure-qcom-gpi-model`](drivers/dma/qcom-gpi/model/) |
| interconnect | [`pure-arm-ci`](drivers/interconnect/arm-ci/) | Family crate for Arm Coherent Interconnect node identity and address layout |
| interconnect | [`pure-exynos-bcm`](drivers/interconnect/exynos-bcm/) | Samsung Exynos bus cycle monitor and programmable performance counters + [`pure-exynos-bcm-model`](drivers/interconnect/exynos-bcm/model/) |
| interconnect | [`pure-exynos-bts`](drivers/interconnect/exynos-bts/) | Exynos Bus Traffic Shaper and memory bandwidth voting + [`pure-exynos-bts-model`](drivers/interconnect/exynos-bts/model/) |
| interconnect | [`pure-exynos-itmon`](drivers/interconnect/exynos-itmon/) | Samsung Exynos ITMON v2 interconnect transaction monitor and AXI trace decoder + [`pure-exynos-itmon-model`](drivers/interconnect/exynos-itmon/model/) |
| interconnect | [`pure-google-booker`](drivers/interconnect/google-booker/) | Google Booker coherent interconnect error records and firmware service + [`pure-google-booker-model`](drivers/interconnect/google-booker/model/) |
| interconnect | [`pure-gs-ppc`](drivers/interconnect/gs-ppc/) | Google system performance counters and alternative DVFS + [`pure-gs-ppc-model`](drivers/interconnect/gs-ppc/model/) |
| interconnect | [`pure-qcom-bwmon`](drivers/interconnect/qcom-bwmon/) | Qualcomm BIMC bandwidth monitor v4 + [`pure-qcom-bwmon-model`](drivers/interconnect/qcom-bwmon/model/) |
| interconnect | [`pure-qcom-icc`](drivers/interconnect/qcom-icc/) | Qualcomm Holi RPM interconnect clocks, bandwidth and QoS + [`pure-qcom-icc-model`](drivers/interconnect/qcom-icc/model/) |
| interconnect | [`pure-qcom-icc-rpmh`](drivers/interconnect/qcom-icc-rpmh/) | Qualcomm RPMh interconnect of SM8850: paths, bus clock manager votes and QoS + [`pure-qcom-icc-rpmh-model`](drivers/interconnect/qcom-icc-rpmh/model/) |
| iommu | [`pure-amd-iommu`](drivers/iommu/amd-iommu/) | AMD-Vi DMA remapping, host (v1) translation: the ACPI IVRS table, EFR and PCI capability decode with Linux's CPU errata, device table entries written in Linux's half order, the command buffer (`COMPLETION_WAIT` store, DTE/pages/IOTLB/all invalidations; sync submit/poll) and event log, AMD v1 page tables in caller pages with every page size (next-level-7 encoding) and all-or-nothing map/unmap returning `Flush` values under Linux's `NpCache` rules (`drivers/iommu/amd/{init,iommu}.c`, `generic_pt/fmt/amdv1.h`) + [`pure-amd-iommu-model`](drivers/iommu/amd-iommu/model/) (IOMMU with DTE cache and IOTLB, v1 walker, command buffer, event log, faults) |
| iommu | [`pure-gs-s2mpu`](drivers/iommu/gs-s2mpu/) | Google v9 stage-2 DMA memory protection unit, protection tables and invalidation barriers + [`pure-gs-s2mpu-model`](drivers/iommu/gs-s2mpu/model/) |
| iommu | [`pure-intel-iommu`](drivers/iommu/intel-iommu/) | Intel VT-d DMA remapping, legacy mode: root/context tables, second-level page tables in caller pages with all-or-nothing map/unmap, register and queued invalidation (sync submit/poll) under Linux's caching-mode rules as returned `Flush` values, fault records, the ACPI DMAR table (`drivers/iommu/intel/{iommu,dmar,cache}.c`) + [`pure-intel-iommu-model`](drivers/iommu/intel-iommu/model/) (unit with context cache and IOTLB, CM, QI, faults) |
| iommu | [`pure-qcom-smmu-proxy`](drivers/iommu/qcom-smmu-proxy/) | Mappings a trusted VM keeps in the Qualcomm SMMU for this one + [`pure-qcom-smmu-proxy-model`](drivers/iommu/qcom-smmu-proxy/model/) |
| iommu | [`pure-smmu-v2`](drivers/iommu/smmu-v2/) | Arm SMMUv2 and Qualcomm Qsmmu v500 stage-1 translation, stream matching, TBU and QTB500 control and context banks switched by the Adreno command processor + [`pure-smmu-v2-model`](drivers/iommu/smmu-v2/model/) |
| iommu | [`pure-smmu-v3`](drivers/iommu/smmu-v3/) | Arm SMMUv3: ID decode with Linux's errata and options, bring-up and disable, command queue (sync submit/poll, `CMD_SYNC`, error skip) and event queue as values, linear and two-level stream tables, hitless STE/CD updates, stage-1 LPAE page tables in caller pages with all-or-nothing map/unmap returning `Flush` values, range TLBI, GERROR (`drivers/iommu/arm/arm-smmu-v3/arm-smmu-v3.c`, `io-pgtable-arm.c`) + [`pure-smmu-v3-model`](drivers/iommu/smmu-v3/model/) (SMMU with STE/CD/TLB/walk caches, stage-1 walker, event queue, faults) |
| iommu | [`pure-sysmmu-v9`](drivers/iommu/sysmmu-v9/) | Samsung SysMMU v9 and PCIe SysMMU DMA translation and fault handling + [`pure-sysmmu-v9-model`](drivers/iommu/sysmmu-v9/model/) |

#### Input, sensors and industrial I/O (17)

| Class | Crate | Role |
|-------|-------|------|
| iio | [`pure-qcom-vadc`](drivers/iio/qcom-vadc/) | Qualcomm SPMI ADC5, ADC7 and ADC5 Gen3/Gen4 voltage, temperature and threshold monitoring + [`pure-qcom-vadc-model`](drivers/iio/qcom-vadc/model/) |
| input | [`pure-cs40l26`](drivers/input/cs40l26/) | Cirrus Logic CS40L26 and CS40L27 haptics with HALO firmware and ASP + [`pure-cs40l26-model`](drivers/input/cs40l26/model/) |
| input | [`pure-qcom-hv-haptics`](drivers/input/qcom-hv-haptics/) | Qualcomm PMIH010x high-voltage haptics over SPMI and SoundWire + [`pure-qcom-hv-haptics-model`](drivers/input/qcom-hv-haptics/model/) |
| input | [`pure-fp-tee`](drivers/input/fp-tee/) | FPC1020 and Goodix trusted fingerprint sideband control + [`pure-fp-tee-model`](drivers/input/fp-tee/model/) |
| input | [`pure-google-tbn`](drivers/input/google-tbn/) | Touch bus ownership arbitration with Google AoC or GPIO + [`pure-google-tbn-model`](drivers/input/google-tbn/model/) |
| input | [`pure-gpio-keys`](drivers/input/gpio-keys/) | GPIO keys, switches and interrupt-only buttons over local or bus-backed pins + [`pure-gpio-keys-model`](drivers/input/gpio-keys/model/) |
| input | [`pure-i2c-hid`](drivers/input/i2c-hid/) | HID over I2C over any `i2c::I2c` adapter: descriptors, reset handshake, reports, power, quirks (`drivers/hid/i2c-hid/i2c-hid-core.c`) + [`pure-i2c-hid-model`](drivers/input/i2c-hid/model/); model-only |
| input | [`pure-i8042`](drivers/input/i8042/) | i8042 controller, PS/2 protocol, AT keyboard, PS/2 mice (`drivers/input/serio/{i8042,libps2}.c`, `keyboard/atkbd.c`, `mouse/psmouse-base.c`) + [`pure-i8042-model`](drivers/input/i8042/model/) |
| input | [`pure-ili7807s`](drivers/input/ili7807s/) | Ilitek ILI7807S SPI touch, IRAM image loading, P5.x reports and gestures + [`pure-ili7807s-model`](drivers/input/ili7807s/model/) |
| input | [`pure-nt36672c`](drivers/input/nt36672c/) | Novatek NT36672C SPI touch, SRAM image loading, CRC, gestures and recovery + [`pure-nt36672c-model`](drivers/input/nt36672c/model/) |
| input | [`pure-qbt`](drivers/input/qbt/) | QBT fingerprint sideband GPIO, touch and low-power wake events + [`pure-qbt-model`](drivers/input/qbt/model/) |
| input | [`pure-syna-tcm`](drivers/input/syna-tcm/) | Synaptics TouchComm over SPI and I²C with reports, diagnostics and flash updates + [`pure-syna-tcm-model`](drivers/input/syna-tcm/model/) |
| input | [`pure-touch-power`](drivers/input/touch-power/) | Touchscreen GPIO, reset, interrupt and supply sequencer + [`pure-touch-power-model`](drivers/input/touch-power/model/) |
| sensors | [`pure-chre`](drivers/sensors/chre/) | Android Context Hub Runtime packet client + [`pure-chre-model`](drivers/sensors/chre/model/) |
| sensors | [`pure-google-usf`](drivers/sensors/google-usf/) | Google USF sensor client over AoC channels + [`pure-google-usf-model`](drivers/sensors/google-usf/model/) |
| sensors | [`pure-oplus-sensors`](drivers/sensors/oplus-sensors/) | Oplus SSC sensor configuration and shared memory feedback + [`pure-oplus-sensors-model`](drivers/sensors/oplus-sensors/model/) |
| sensors | [`pure-qcom-see`](drivers/sensors/qcom-see/) | Qualcomm SEE sensor client over QMI, GLINK and RPMsg + [`pure-qcom-see-model`](drivers/sensors/qcom-see/model/) |

#### Media · cameras, image processing and video (32)

| Class | Crate | Role |
|-------|-------|------|
| media | [`pure-camera-ctrl`](drivers/media/camera-ctrl/) | Camera sensor, actuator, stabilization and calibration transactions over I2C and SPI + [`pure-camera-ctrl-model`](drivers/media/camera-ctrl/model/) |
| media | [`pure-exynos-be`](drivers/media/exynos-be/) | Samsung RGBP, MCFP and YUVP camera back-end processors + [`pure-exynos-be-model`](drivers/media/exynos-be/model/) |
| media | [`pure-exynos-csiphy`](drivers/media/exynos-csiphy/) | Samsung Exynos camera receiver D-PHY and C-PHY + [`pure-exynos-csiphy-model`](drivers/media/exynos-csiphy/model/) |
| media | [`pure-exynos-csis`](drivers/media/exynos-csis/) | Samsung Exynos CSIS camera link and channel interrupts + [`pure-exynos-csis-model`](drivers/media/exynos-csis/model/) |
| media | [`pure-exynos-gdc`](drivers/media/exynos-gdc/) | Samsung geometric distortion correction engine and frame DMA + [`pure-exynos-gdc-model`](drivers/media/exynos-gdc/model/) |
| media | [`pure-exynos-lme`](drivers/media/exynos-lme/) | Samsung LME 2.1 local motion estimation and COREX submission + [`pure-exynos-lme-model`](drivers/media/exynos-lme/model/) |
| media | [`pure-exynos-mcsc`](drivers/media/exynos-mcsc/) | Samsung 11.0 multichannel YUV image scaler and writeback + [`pure-exynos-mcsc-model`](drivers/media/exynos-mcsc/model/) |
| media | [`pure-exynos-mfc`](drivers/media/exynos-mfc/) | Samsung Multi-Format Codec firmware, stateful video sessions and NAL queues + [`pure-exynos-mfc-model`](drivers/media/exynos-mfc/model/) |
| media | [`pure-exynos-smfc`](drivers/media/exynos-smfc/) | Samsung Exynos standalone JPEG encoder and decoder with dual frame and hardware flow control + [`pure-exynos-smfc-model`](drivers/media/exynos-smfc/model/) |
| media | [`pure-google-bigwave`](drivers/media/google-bigwave/) | Google Bigwave and BigOcean AV1 register jobs, priority scheduling and SSMT + [`pure-google-bigwave-model`](drivers/media/google-bigwave/model/) |
| media | [`pure-google-lwis`](drivers/media/google-lwis/) | Google LWIS register I/O, image buffers, interrupts and Zuma capture + [`pure-google-lwis-model`](drivers/media/google-lwis/model/) |
| media | [`pure-ir-spi`](drivers/media/ir-spi/) | Infrared transmitter on an SPI data line, OnePlus 15 consumer IR (`oplus_ir_spi.c`) + [`pure-ir-spi-model`](drivers/media/ir-spi/model/) |
| media | [`pure-lm3644`](drivers/media/lm3644/) | TI LM3644 and LM3644TT dual LED flash and torch driver + [`pure-lm3644-model`](drivers/media/lm3644/model/) |
| media | [`pure-pablo-cmdq`](drivers/media/pablo-cmdq/) | Family crate for Samsung Pablo common camera command queue, C-loader and frame ownership + [`pure-pablo-cmdq-model`](drivers/media/pablo-cmdq/model/) |
| media | [`pure-pablo-votf`](drivers/media/pablo-votf/) | Family crate for Samsung camera and media VOTF ring and service endpoints + [`pure-pablo-votf-model`](drivers/media/pablo-votf/model/) |
| media | [`pure-qcom-cdm`](drivers/media/qcom-cdm/) | Qualcomm camera command dispatcher v2.1 + [`pure-qcom-cdm-model`](drivers/media/qcom-cdm/model/) |
| media | [`pure-qcom-cpas`](drivers/media/qcom-cpas/) | Qualcomm Titan CPAS and camera NoC interconnect + [`pure-qcom-cpas-model`](drivers/media/qcom-cpas/model/) |
| media | [`pure-qcom-csid`](drivers/media/qcom-csid/) | Qualcomm CSID 5.3.0 CSI-2 packet decoder and capture paths + [`pure-qcom-csid-model`](drivers/media/qcom-csid/model/) |
| media | [`pure-qcom-csid1080`](drivers/media/qcom-csid1080/) | Qualcomm CSID 10.8.0 CSI-2 decoder of the full and lite image front ends + [`pure-qcom-csid1080-model`](drivers/media/qcom-csid1080/model/) |
| media | [`pure-qcom-csiphy`](drivers/media/qcom-csiphy/) | Qualcomm CSI PHY 1.2.5 and 2.4.0 D-PHY and C-PHY camera receiver + [`pure-qcom-csiphy-model`](drivers/media/qcom-csiphy/model/) |
| media | [`pure-qcom-icp`](drivers/media/qcom-icp/) | Qualcomm camera ICP v2.1 host interface with IPE and OFE sessions + [`pure-qcom-icp-model`](drivers/media/qcom-icp/model/) |
| media | [`pure-qcom-jpeg`](drivers/media/qcom-jpeg/) | Qualcomm camera JPEG encoder and scaler DMA 780 + [`pure-qcom-jpeg-model`](drivers/media/qcom-jpeg/model/) |
| media | [`pure-qcom-eva`](drivers/media/qcom-eva/) | Qualcomm EVA (canoe) computer vision engine + [`pure-qcom-eva-model`](drivers/media/qcom-eva/model/) |
| media | [`pure-qcom-iris`](drivers/media/qcom-iris/) | Qualcomm Iris VPU 4 (canoe v2) HFI gen 2 video decoder and encoder + [`pure-qcom-iris-model`](drivers/media/qcom-iris/model/) |
| media | [`pure-qcom-ope`](drivers/media/qcom-ope/) | Qualcomm OPE offline image processing engine + [`pure-qcom-ope-model`](drivers/media/qcom-ope/model/) |
| media | [`pure-qcom-ppi`](drivers/media/qcom-ppi/) | Qualcomm PPI 1.0 bridge for CSI-2 camera decoders + [`pure-qcom-ppi-model`](drivers/media/qcom-ppi/model/) |
| media | [`pure-qcom-tfe`](drivers/media/qcom-tfe/) | Qualcomm Titan Front End 530 camera input and DMA bus + [`pure-qcom-tfe-model`](drivers/media/qcom-tfe/model/) |
| media | [`pure-qcom-tfe1080`](drivers/media/qcom-tfe1080/) | Qualcomm TFE 1080 and VFE lite 1080 write masters: raw, statistics and focus outputs to memory + [`pure-qcom-tfe1080-model`](drivers/media/qcom-tfe1080/model/) |
| media | [`pure-qcom-tpg`](drivers/media/qcom-tpg/) | Qualcomm CSI-2 test pattern generator 1.0.1 and 1.0.4 + [`pure-qcom-tpg-model`](drivers/media/qcom-tpg/model/) |
| media | [`pure-qcom-vidc`](drivers/media/qcom-vidc/) | Qualcomm Venus AR50 Lite HFI video encoder and decoder + [`pure-qcom-vidc-model`](drivers/media/qcom-vidc/model/) |
| media | [`pure-tof8806`](drivers/media/tof8806/) | ams OSRAM TOF8806 time-of-flight ranging sensor + [`pure-tof8806-model`](drivers/media/tof8806/model/) |
| media | [`pure-uvc`](drivers/media/uvc/) | USB Video Class 1.0/1.1/1.5 over [`pure-usb`](subsys/usb/): VC/VS descriptor parsing and the chain scan, `uvc_ids` (86 rows) and `uvc_ctrls` (43 rows) tables, probe/commit negotiation with Linux's fix-ups, altsetting selection, isochronous and bulk payload reassembly into caller frame buffers, controls, the status endpoint (`drivers/media/usb/uvc/`) + [`pure-uvc-model`](drivers/media/uvc/model/) (camera with YUYV/NV12/MJPEG/H.264); model-only (QEMU has no UVC device) |

#### Networking · Ethernet and modem data paths (19)

| Class | Crate | Role |
|-------|-------|------|
| net | [`pure-bnxt`](drivers/net/bnxt/) | Broadcom NetXtreme-C/E (BCM573xx/574xx P3/P4, BCM575xx P5, BCM576xx P7): HWRM channel (window or short requests, DMA responses with valid byte, sync submit/poll under async exec, firmware statuses), VER_GET/FUNC_QCAPS/QCFG/RESOURCE_QCAPS/DRV_RGTR bring-up, ring reservation and RING_ALLOC (TX, RX, aggregation, completion, NQ; ring groups before P5; page tables), every doorbell format (legacy keys, P5 64-bit, P7 epoch/toggle), TX short/long BDs, RX with aggregation buffers, completion rings and NQs by valid bit, VNIC + L2 filter + RX mask, link events, firmware health watchdog as an `Escalation` and Linux's reset ladder, P5/P7 backing store (FUNC_BACKING_STORE_QCAPS/CFG and V2, context memory with page tables from a caller arena) (`drivers/net/ethernet/broadcom/bnxt/`) + [`pure-bnxt-model`](drivers/net/bnxt/model/) (minimal HWRM firmware); model-only (QEMU has no NetXtreme) |
| net | [`pure-e1000e`](drivers/net/e1000e/) | Intel 82571/82574/ICH8–PCH gigabit Ethernet, chip behaviour as per-generation info rows (`drivers/net/ethernet/intel/e1000e/`) + [`pure-e1000e-model`](drivers/net/e1000e/model/) (82574L with PHY, EEPROM, frame injection) |
| net | [`pure-exynos-cpif`](drivers/net/exynos-cpif/) | Samsung CPIF shared modem memory, ROM and legacy IPC + [`pure-exynos-cpif-model`](drivers/net/exynos-cpif/model/) |
| net | [`pure-exynos-pktproc`](drivers/net/exynos-pktproc/) | Samsung CPIF shared-memory packet queues + [`pure-exynos-pktproc-model`](drivers/net/exynos-pktproc/model/) |
| net | [`pure-i40e`](drivers/net/i40e/) | Intel X710/XL710/XXV710/X722 40GbE: PF reset and global-reset handling, the Admin Queue (send/receive rings, indirect buffers, sync submit/poll, ARQ events), firmware version/capabilities, NVM through SRCTL or the AQ with the resource lock and checksum, the HMC (direct segment descriptors, packed LAN queue contexts), switch config and main VSI queue map, LAN rings with head write-back, MSI-X/legacy cause lists, link via AQ events, RSS key/LUT (X722 through the AQ, XL710 through `PFQF` registers), MAC/VLAN filter sync with overflow promiscuous, unicast/multicast/broadcast promiscuous modes (`drivers/net/ethernet/intel/i40e/`) + [`pure-i40e-model`](drivers/net/i40e/model/) (XL710/X722 with a minimal firmware); model-only (QEMU has no i40e) |
| net | [`pure-ice`](drivers/net/ice/) | Intel E810/E822/E823/E825/E830 (E800): PF and core/global reset, the admin queue and mailbox (rings, indirect buffers, sync submit/poll + async wrapper, events, retry ladder), capabilities, NVM Shadow RAM, the DDP package (verified parser, signed and unsigned download order under the global config lock), Tx scheduler default topology and the VSI branch, PF VSI and MAC rules, packed Rx/Tx queue contexts, LAN rings, misc/queue MSI-X with `take_irq`, link events, double VLAN mode after DDP download (DVM/SVM fallback, recipes, boost entries, port params), PF VSI RSS key and LUT, PHY configuration at link setup (caps, Set PHY Config with FEC/flow control, restart AN) (`drivers/net/ethernet/intel/ice/`) + [`pure-ice-model`](drivers/net/ice/model/) (E810/E823/E830 with a minimal firmware); model-only (QEMU has no E800) |
| net | [`pure-igb`](drivers/net/igb/) | Intel 82575/82576/82580/I350/I354/I210/I211 gigabit Ethernet (`drivers/net/ethernet/intel/igb/`) + [`pure-igb-model`](drivers/net/igb/model/) (82576 with IGP3 PHY, NVM, MSI-X) |
| net | [`pure-igc`](drivers/net/igc/) | Intel I225/I226 2.5GbE: GPY PHY with MMD access, flash NVM, link-debounce/L1.2/PTM errata, EEE, LTR, RSS, MSI-X (`drivers/net/ethernet/intel/igc/`) + [`pure-igc-model`](drivers/net/igc/model/); model-only (QEMU has no igc) |
| net | [`pure-intel-eth`](drivers/net/intel-eth/) | Family crate for e1000e/igb/igc: MDIC, EERD/EEWR, SW/FW semaphores, advanced descriptors, ITR, RSS, receive filters, statistics |
| net | [`pure-ixgbe`](drivers/net/ixgbe/) | Intel 82599/X540/X550/X550EM 10GbE: per-generation reset and semaphores, EERD and firmware host-interface NVM with the three checksums, SFP+ identification over bit-banged I2C and the 82599 init sequence, `AUTOC` and clause-45 PHY link, RSS (128/512-entry), MSI-X `IVAR` (`drivers/net/ethernet/intel/ixgbe/`) + [`pure-ixgbe-model`](drivers/net/ixgbe/model/); model-only (QEMU has no ixgbe) |
| net | [`pure-libie`](drivers/net/libie/) | Family crate for i40e/ice (Linux `libie`): the admin queue descriptor, return codes and generic opcodes, the send/receive control queue over a register-set value (sync submit/poll/receive + async command), capability records, Request/Release Resource, packed queue-context bit strings |
| net | [`pure-mlx5`](drivers/net/mlx5/) | NVIDIA/Mellanox ConnectX-4+ core and Ethernet host side: big-endian init segment, command queue with mailbox chains (sync submit/poll, async exec), ENABLE_HCA/ISSI/SET_HCA_CAP/INIT_HCA, firmware pages from a caller pool (boot, init, run-time requests, reclaim), async and completion EQs, CQs, SQ/RQ pairs with TIS/TIR, LSO, receive steering (Linux's L2 table and traffic-type classifier as the NIC RX root) and RSS (RQT + Toeplitz TIRs), ACCESS_REG (host endianness, DTOR timeouts, PAOS, PMTU), health poll as an `Escalation` and Linux's firmware-reset recovery, teardown (`drivers/net/ethernet/mellanox/mlx5/core/`) + [`pure-mlx5-model`](drivers/net/mlx5/model/) (minimal firmware); model-only (QEMU has no ConnectX) |
| net | [`pure-qcom-gsi`](drivers/net/qcom-gsi/) | Family crate for Qualcomm GSI 2.11 and 5.x DMA channels and event rings + [`pure-qcom-gsi-model`](drivers/net/qcom-gsi/model/) |
| net | [`pure-qcom-ipa`](drivers/net/qcom-ipa/) | Qualcomm IP Accelerator 4.11 and 5.5 controller, endpoint pipes and modem service + [`pure-qcom-ipa-model`](drivers/net/qcom-ipa/model/) |
| net | [`pure-qcom-wds`](drivers/net/qcom-wds/) | QMI packet data sessions, system availability and service quality + [`pure-qcom-wds-model`](drivers/net/qcom-wds/model/) |
| net | [`pure-r8169`](drivers/net/r8169/) | Realtek RTL8169/8168/8101/8125/8126/8127 Ethernet, chip behaviour as per-version info rows (`drivers/net/ethernet/realtek/r8169*`) + [`pure-r8169-model`](drivers/net/r8169/model/) (RTL8168h/RTL8125B/RTL8169SC); model-only |
| net | [`pure-rmnet`](drivers/net/rmnet/) | Qualcomm MAP data interfaces, aggregation, flow and power control + [`pure-rmnet-model`](drivers/net/rmnet/model/) |
| net | [`pure-tg3`](drivers/net/tg3/) | Broadcom Tigon3 (BCM5700–5704/5705/5714/5780/5906/5750/5755/5761/5784/5785/57780/5717/5719/5720/57765/5762): chip revision and the family flag ladder as per-ASIC info rows, bootcode handshake, chip reset quirks, NVRAM, APE locks and driver state, copper PHY with EEE, TBI and MII SerDes autonegotiation, PCI-X and the 5700–5704 errata, the 5906 VCPU, tagged status block, host send ring, standard + jumbo + return rings, TSO/checksum BD encodings, the 5785/57780 external PHYs (phylib drivers' config_init, clause-22 autoneg), CPU firmware loads (5701 A0 fix, firmware TSO) from caller bytes, statistics (`drivers/net/ethernet/broadcom/tg3.c`) + [`pure-tg3-model`](drivers/net/tg3/model/) (BCM5720/5761/5751/5701/5701 A0/5703S/5704/5704S/5705/5714S/5785/57780/5906); model-only (QEMU has no Tigon3) |
| net | [`pure-usb-ncm`](drivers/net/usb-ncm/) | CDC-NCM over [`pure-usb`](subsys/usb/): NTB16/NTB32 framing, parameter negotiation, allocation-free tx aggregation, zero-copy rx parsing (`drivers/net/usb/cdc_ncm.c`, parts of `cdc_ether.c`/`usbnet.c`); model in [`pure-usb-model`](subsys/usb/model/), model-only |

#### Performance monitoring, tracing and error detection (23)

| Class | Crate | Role |
|-------|-------|------|
| edac | [`pure-arm-ras`](drivers/edac/arm-ras/) | Arm CPU and shared cache error records on Kryo and Exynos + [`pure-arm-ras-model`](drivers/edac/arm-ras/model/) |
| perf | [`pure-arm-cmn`](drivers/perf/arm-cmn/) | Arm CI-700 coherent mesh performance counters + [`pure-arm-cmn-model`](drivers/perf/arm-cmn/model/) |
| perf | [`pure-arm-memlat`](drivers/perf/arm-memlat/) | Arm memory latency monitor and devfreq clock and bandwidth governors + [`pure-arm-memlat-model`](drivers/perf/arm-memlat/model/) |
| perf | [`pure-arm-pmu`](drivers/perf/arm-pmu/) | AArch64 PMUv3, DynamIQ DSU and activity monitor counters + [`pure-arm-pmu-model`](drivers/perf/arm-pmu/model/) |
| perf | [`pure-qcom-gclk`](drivers/perf/qcom-gclk/) | Cycle counter of each Qualcomm CPU cluster + [`pure-qcom-gclk-model`](drivers/perf/qcom-gclk/model/) |
| perf | [`pure-arm-smmu-pmu`](drivers/perf/arm-smmu-pmu/) | Arm SMMUv2 performance counters and Qualcomm walk statistics + [`pure-arm-smmu-pmu-model`](drivers/perf/arm-smmu-pmu/model/) |
| trace | [`pure-coresight`](drivers/trace/coresight/) | Family crate for Arm CoreSight component management and trace identifiers + [`pure-coresight-model`](drivers/trace/coresight/model/) |
| trace | [`pure-coresight-cti`](drivers/trace/coresight-cti/) | Arm CoreSight cross trigger interface and trace fabric channel routing + [`pure-coresight-cti-model`](drivers/trace/coresight-cti/model/) |
| trace | [`pure-coresight-etm`](drivers/trace/coresight-etm/) | Arm ETMv4 and Embedded Trace Extension CPU sources + [`pure-coresight-etm-model`](drivers/trace/coresight-etm/model/) |
| trace | [`pure-coresight-link`](drivers/trace/coresight-link/) | CoreSight static and programmable ATB funnels and replicators + [`pure-coresight-link-model`](drivers/trace/coresight-link/model/) |
| trace | [`pure-coresight-remote-etm`](drivers/trace/coresight-remote-etm/) | Qualcomm remote CoreSight ETM source over QMI + [`pure-coresight-remote-etm-model`](drivers/trace/coresight-remote-etm/model/) |
| trace | [`pure-coresight-stm`](drivers/trace/coresight-stm/) | Arm CoreSight System Trace Macrocell stimulus ports, hardware events and basic STP records + [`pure-coresight-stm-model`](drivers/trace/coresight-stm/model/) |
| trace | [`pure-coresight-tgu`](drivers/trace/coresight-tgu/) | CoreSight application processor trigger generation unit + [`pure-coresight-tgu-model`](drivers/trace/coresight-tgu/model/) |
| trace | [`pure-coresight-tmc`](drivers/trace/coresight-tmc/) | Arm CoreSight trace memory controller for ETB and ETF SRAM, FIFO links and ETR DMA rings + [`pure-coresight-tmc-model`](drivers/trace/coresight-tmc/model/) |
| trace | [`pure-coresight-tpda`](drivers/trace/coresight-tpda/) | Trace, profiling and diagnostics aggregator with 32 independently configured inputs + [`pure-coresight-tpda-model`](drivers/trace/coresight-tpda/model/) |
| trace | [`pure-coresight-tpdm`](drivers/trace/coresight-tpdm/) | CoreSight Trace Profiling and Diagnostics Monitor for counters, discrete and continuous signals + [`pure-coresight-tpdm-model`](drivers/trace/coresight-tpdm/model/) |
| trace | [`pure-coresight-trace-noc`](drivers/trace/coresight-trace-noc/) | Qualcomm trace NoC links of the CoreSight fabric + [`pure-coresight-trace-noc-model`](drivers/trace/coresight-trace-noc/model/) |
| trace | [`pure-coresight-trbe`](drivers/trace/coresight-trbe/) | Arm Trace Buffer Extension per-CPU trace sink + [`pure-coresight-trbe-model`](drivers/trace/coresight-trbe/model/) |
| trace | [`pure-coresight-uetm`](drivers/trace/coresight-uetm/) | Qualcomm micro-architecture trace monitors of CPU cores and clusters + [`pure-coresight-uetm-model`](drivers/trace/coresight-uetm/model/) |
| trace | [`pure-exynos-bdu`](drivers/trace/exynos-bdu/) | Exynos bus debug unit and TREX trace selection + [`pure-exynos-bdu-model`](drivers/trace/exynos-bdu/model/) |
| trace | [`pure-exynos-etr-miu`](drivers/trace/exynos-etr-miu/) | Exynos ETR MIU trace to USB bridge + [`pure-exynos-etr-miu-model`](drivers/trace/exynos-etr-miu/model/) |
| trace | [`pure-qcom-dcc`](drivers/trace/qcom-dcc/) | Qualcomm DCC v2 read-only register snapshots into SRAM + [`pure-qcom-dcc-model`](drivers/trace/qcom-dcc/model/) |
| trace | [`pure-qcom-qdss`](drivers/trace/qcom-qdss/) | Qualcomm QDSS control, event routing, byte counter and timestamp latch + [`pure-qcom-qdss-model`](drivers/trace/qcom-qdss/model/) |

#### Platform controllers, BMCs and miscellaneous devices (63)

| Class | Crate | Role |
|-------|-------|------|
| bmc | [`pure-ipmi`](drivers/bmc/ipmi/) | IPMI KCS and BT system interfaces: state machines stepped by `step(now)`, recovery, Get Device ID / BT capabilities, BCD via [`pure-rtc`](spec/rtc/) (`drivers/char/ipmi/{ipmi_kcs_sm,ipmi_bt_sm,ipmi_si_intf}.c`) + [`pure-ipmi-model`](drivers/bmc/ipmi/model/) |
| misc | [`pure-at24`](drivers/misc/at24/) | AT24 I2C EEPROM driver with banked reads and verified page writes + [`pure-at24-model`](drivers/misc/at24/model/) |
| misc | [`pure-google-eh`](drivers/misc/google-eh/) | Google Emerald Hill DMA page compression and decompression + [`pure-google-eh-model`](drivers/misc/google-eh/model/) |
| misc | [`pure-gs-chipid`](drivers/misc/gs-chipid/) | Google Tensor chip identification, lot decoding and read-only calibration cells + [`pure-gs-chipid-model`](drivers/misc/gs-chipid/model/) |
| misc | [`pure-mei`](drivers/misc/mei/) | Intel MEI (HECI) host transport: ME circular buffers, reset/ready handshake, HBM version/enumeration/connect/flow control, fragmentation, fixed-address clients, D0i3, PCI table and SKU quirks (`drivers/misc/mei/{hw-me,hbm,client,interrupt,init,pci-me}.c`) + [`pure-mei-model`](drivers/misc/mei/model/) |
| misc | [`pure-qcom-qfprom`](drivers/misc/qcom-qfprom/) | Qualcomm corrected QFPROM byte window and Holi NVMEM cells + [`pure-qcom-qfprom-model`](drivers/misc/qcom-qfprom/model/) |
| platform | [`pure-aoc-channel`](drivers/platform/aoc-channel/) | Google AoC numbered channel transport, queue flow control and wake reporting + [`pure-aoc-channel-model`](drivers/platform/aoc-channel/model/) |
| platform | [`pure-exynos-dbgc`](drivers/platform/exynos-dbgc/) | Exynos DBGC firmware channels, watchdog notifications and monitor transport + [`pure-exynos-dbgc-model`](drivers/platform/exynos-dbgc/model/) |
| platform | [`pure-exynos-pinctrl`](drivers/platform/exynos-pinctrl/) | Google Zuma Pro pin banks, external interrupts and GPIO + [`pure-exynos-pinctrl-model`](drivers/platform/exynos-pinctrl/model/) |
| platform | [`pure-exynos-pmu`](drivers/platform/exynos-pmu/) | Google Zuma Pro PMU, PHY isolation, CPU and wake control + [`pure-exynos-pmu-model`](drivers/platform/exynos-pmu/model/) |
| platform | [`pure-exynos-seclog`](drivers/platform/exynos-seclog/) | Exynos monitor per-CPU firmware log buffers + [`pure-exynos-seclog-model`](drivers/platform/exynos-seclog/model/) |
| platform | [`pure-exynos-snapshot`](drivers/platform/exynos-snapshot/) | Exynos debug snapshot retained-memory and firmware interface + [`pure-exynos-snapshot-model`](drivers/platform/exynos-snapshot/model/) |
| platform | [`pure-exynos-usi`](drivers/platform/exynos-usi/) | Exynos USIv2 I²C, SPI, UART and PL330 DMA on Google Tensor + [`pure-exynos-usi-model`](drivers/platform/exynos-usi/model/) |
| platform | [`pure-google-aoc`](drivers/platform/google-aoc/) | Google AoC boot, IPC directory, service queues and rings + [`pure-google-aoc-model`](drivers/platform/google-aoc/model/) |
| platform | [`pure-gs-acpm`](drivers/platform/gs-acpm/) | Google ACPM shared SRAM queues, FlexPMU power state and firmware services + [`pure-gs-acpm-model`](drivers/platform/gs-acpm/model/) |
| platform | [`pure-gs-boot-metrics`](drivers/platform/gs-boot-metrics/) | Google SoC firmware boot, suspend and resume timing SRAM + [`pure-gs-boot-metrics-model`](drivers/platform/gs-boot-metrics/model/) |
| platform | [`pure-gs-mailbox`](drivers/platform/gs-mailbox/) | Family crate for Google Whitechapel dual-bank mailbox register family + [`pure-gs-mailbox-model`](drivers/platform/gs-mailbox/model/) |
| platform | [`pure-gs-slc`](drivers/platform/gs-slc/) | Google Tensor ACPM system cache partition and performance counter service + [`pure-gs-slc-model`](drivers/platform/gs-slc/model/) |
| platform | [`pure-gs-ssmt`](drivers/platform/gs-ssmt/) | Family crate for Tensor SSMT stream identity and system cache routing + [`pure-gs-ssmt-model`](drivers/platform/gs-ssmt/model/) |
| platform | [`pure-intel-lpss`](drivers/platform/intel-lpss/) | Intel LPSS glue for the I2C/UART/SPI functions: identification, reset and remap, the fractional clock divider, LTR, SSP DMA glue, suspend context, the PCI and ACPI tables; hands the host controller window to its own driver (`drivers/mfd/intel-lpss{,-pci,-acpi}.c`) + [`pure-intel-lpss-model`](drivers/platform/intel-lpss/model/); model-only |
| platform | [`pure-lpass-lpi`](drivers/platform/lpass-lpi/) | Qualcomm LPASS low-power island pinmux, GPIO and slew controls + [`pure-lpass-lpi-model`](drivers/platform/lpass-lpi/model/) |
| platform | [`pure-qcom-apr`](drivers/platform/qcom-apr/) | Shared Qualcomm Asynchronous Packet Router service ports + [`pure-qcom-apr-model`](drivers/platform/qcom-apr/model/) |
| platform | [`pure-qcom-gpr`](drivers/platform/qcom-gpr/) | Shared Qualcomm Generic Packet Router channel for AudioReach clients + [`pure-qcom-gpr-model`](drivers/platform/qcom-gpr/model/) |
| platform | [`pure-qcom-dsp-dma`](drivers/platform/qcom-dsp-dma/) | Qualcomm DSP DMA mappings, context tags and page retirement for audio and FastRPC + [`pure-qcom-dsp-dma-model`](drivers/platform/qcom-dsp-dma/model/) |
| platform | [`pure-qcom-dsprm`](drivers/platform/qcom-dsprm/) | Qualcomm ADSP low-power voting and CDSP resource management + [`pure-qcom-dsprm-model`](drivers/platform/qcom-dsprm/model/) |
| platform | [`pure-qcom-fastrpc`](drivers/platform/qcom-fastrpc/) | Qualcomm FastRPC DSP sessions, calls and shared memory + [`pure-qcom-fastrpc-model`](drivers/platform/qcom-fastrpc/model/) |
| platform | [`pure-qcom-geni`](drivers/platform/qcom-geni/) | Qualcomm QUPv3 GENI I²C, SPI and UART engines with GPI DMA + [`pure-qcom-geni-model`](drivers/platform/qcom-geni/model/) |
| platform | [`pure-qcom-glink`](drivers/platform/qcom-glink/) | Qualcomm native GLINK over SMEM and RPM message RAM + [`pure-qcom-glink-model`](drivers/platform/qcom-glink/model/) |
| platform | [`pure-qcom-imem`](drivers/platform/qcom-imem/) | Qualcomm IMEM records shared with boot and crash firmware + [`pure-qcom-imem-model`](drivers/platform/qcom-imem/model/) |
| platform | [`pure-qcom-pmic-glink`](drivers/platform/qcom-pmic-glink/) | Qualcomm PMIC GLINK battery manager, fast charge, UCSI, altmode, ADC and log client + [`pure-qcom-pmic-glink-model`](drivers/platform/qcom-pmic-glink/model/) |
| platform | [`pure-qcom-ipcc`](drivers/platform/qcom-ipcc/) | Family crate for Qualcomm IPCC mailbox, signals and interrupt domain + [`pure-qcom-ipcc-model`](drivers/platform/qcom-ipcc/model/) |
| platform | [`pure-qcom-ipclite`](drivers/platform/qcom-ipclite/) | Qualcomm IPCLite shared memory between fence processors: messages, global locks, crash recovery + [`pure-qcom-ipclite-model`](drivers/platform/qcom-ipclite/model/) |
| platform | [`pure-qcom-synx`](drivers/platform/qcom-synx/) | Qualcomm synx fences in the IPCLite region, their joins and crash handling + [`pure-qcom-synx-model`](drivers/platform/qcom-synx/model/) |
| platform | [`pure-qcom-hw-fence`](drivers/platform/qcom-hw-fence/) | Qualcomm hardware fences: shared fence table, client queues, SoCCP power and crash recovery + [`pure-qcom-hw-fence-model`](drivers/platform/qcom-hw-fence/model/) |
| platform | [`pure-qcom-llcc`](drivers/platform/qcom-llcc/) | Qualcomm last level cache controller v6: slices, ECC errors and read counters + [`pure-qcom-llcc-model`](drivers/platform/qcom-llcc/model/) |
| platform | [`pure-qcom-cpucp`](drivers/platform/qcom-cpucp/) | Qualcomm CPU control processors of the SM8850: mailbox, SCMI performance domains, memory latency governor, logs + [`pure-qcom-cpucp-model`](drivers/platform/qcom-cpucp/model/) |
| platform | [`pure-gunyah`](drivers/platform/gunyah/) | Gunyah hypervisor: doorbells, message queues, resource manager and mem-buf + [`pure-gunyah-model`](drivers/platform/gunyah/model/) |
| platform | [`pure-arm-sdei`](drivers/platform/arm-sdei/) | Arm software delegated exceptions: firmware events that interrupt even masked code + [`pure-arm-sdei-model`](drivers/platform/arm-sdei/model/) |
| platform | [`pure-qcom-memdump`](drivers/platform/qcom-memdump/) | Qualcomm V2 crash table and SMEM minidump registration + [`pure-qcom-memdump-model`](drivers/platform/qcom-memdump/model/) |
| platform | [`pure-qcom-memshare`](drivers/platform/qcom-memshare/) | Qualcomm QMI remote heap sharing with SCM ownership transfers + [`pure-qcom-memshare-model`](drivers/platform/qcom-memshare/model/) |
| platform | [`pure-qcom-pas`](drivers/platform/qcom-pas/) | Qualcomm secure peripheral image loading and remote processor lifecycle + [`pure-qcom-pas-model`](drivers/platform/qcom-pas/model/) |
| platform | [`pure-qcom-pdr`](drivers/platform/qcom-pdr/) | Qualcomm protection-domain discovery and restart notifications + [`pure-qcom-pdr-model`](drivers/platform/qcom-pdr/model/) |
| platform | [`pure-qcom-qrtr`](drivers/platform/qcom-qrtr/) | Qualcomm IPC router and name service + [`pure-qcom-qrtr-model`](drivers/platform/qcom-qrtr/model/) |
| platform | [`pure-qcom-rmtfs`](drivers/platform/qcom-rmtfs/) | Qualcomm RMTFS server and guarded shared-memory transport + [`pure-qcom-rmtfs-model`](drivers/platform/qcom-rmtfs/model/) |
| platform | [`pure-qcom-rpm`](drivers/platform/qcom-rpm/) | Qualcomm Resource Power Manager over the rpm_requests channel + [`pure-qcom-rpm-model`](drivers/platform/qcom-rpm/model/) |
| platform | [`pure-qcom-rpm-stats`](drivers/platform/qcom-rpm-stats/) | Qualcomm RPM sleep, master and boot timing registers + [`pure-qcom-rpm-stats-model`](drivers/platform/qcom-rpm-stats/model/) |
| platform | [`pure-qcom-rpmh-rsc`](drivers/platform/qcom-rpmh-rsc/) | Qualcomm RPMh resource state coordinator and its command sets + [`pure-qcom-rpmh-rsc-model`](drivers/platform/qcom-rpmh-rsc/model/) |
| platform | [`pure-qcom-crm`](drivers/platform/qcom-crm/) | Qualcomm CESTA resource manager for camera, display and PCIe + [`pure-qcom-crm-model`](drivers/platform/qcom-crm/model/) |
| platform | [`pure-qcom-aoss`](drivers/platform/qcom-aoss/) | Qualcomm AOSS message channel and its debug clock + [`pure-qcom-aoss-model`](drivers/platform/qcom-aoss/model/) |
| platform | [`pure-qcom-rpmh-stats`](drivers/platform/qcom-rpmh-stats/) | Qualcomm RPMh system sleep and DDR statistics, and the sleep violators + [`pure-qcom-rpmh-stats-model`](drivers/platform/qcom-rpmh-stats/model/) |
| platform | [`pure-qcom-sleep-stats`](drivers/platform/qcom-sleep-stats/) | Family crate for Qualcomm remote sleep and residency snapshots over SMEM + [`pure-qcom-sleep-stats-model`](drivers/platform/qcom-sleep-stats/model/) |
| platform | [`pure-qcom-smem`](drivers/platform/qcom-smem/) | Family crate for Qualcomm SMEM v11/v12 shared partitions and TCSR hardware lock + [`pure-qcom-smem-model`](drivers/platform/qcom-smem/model/) |
| platform | [`pure-qcom-smem-mailbox`](drivers/platform/qcom-smem-mailbox/) | Qualcomm shared-memory mailbox to the modem with timestamped records + [`pure-qcom-smem-mailbox-model`](drivers/platform/qcom-smem-mailbox/model/) |
| platform | [`pure-qcom-spmi`](drivers/platform/qcom-spmi/) | Qualcomm v5, v7 and v8 SPMI PMIC arbiter and interrupt controller + [`pure-qcom-spmi-model`](drivers/platform/qcom-spmi/model/) |
| platform | [`pure-qcom-smp2p`](drivers/platform/qcom-smp2p/) | Qualcomm SMP2P v1 and v2 signaling, edge events, restart handshakes and SMQ message queues + [`pure-qcom-smp2p-model`](drivers/platform/qcom-smp2p/model/) |
| platform | [`pure-qcom-spcom`](drivers/platform/qcom-spcom/) | Qualcomm secure processor message channels, image choice and measurements + [`pure-qcom-spcom-model`](drivers/platform/qcom-spcom/model/) |
| platform | [`pure-qcom-ssr`](drivers/platform/qcom-ssr/) | Qualcomm remote subsystem restart, SSCTL and GLINK cleanup + [`pure-qcom-ssr-model`](drivers/platform/qcom-ssr/model/) |
| platform | [`pure-qcom-tlmm`](drivers/platform/qcom-tlmm/) | Qualcomm TLMM pin controller (Holi, Canoe), GPIO and interrupts + [`pure-qcom-tlmm-model`](drivers/platform/qcom-tlmm/model/) |
| platform | [`pure-qcom-tzlog`](drivers/platform/qcom-tzlog/) | Qualcomm firmware diagnostic records, public rings and SCM log registration + [`pure-qcom-tzlog-model`](drivers/platform/qcom-tzlog/model/) |
| platform | [`pure-qpnp`](drivers/platform/qpnp/) | Qualcomm SPMI PMIC keys, GPIO, clock, alarm, SDAM and vibrator + [`pure-qpnp-model`](drivers/platform/qpnp/model/) |
| platform | [`pure-ramoops`](drivers/platform/ramoops/) | Persistent RAM console, message, trace and crash records + [`pure-ramoops-model`](drivers/platform/ramoops/model/) |
| platform | [`pure-slim-ngd`](drivers/platform/slim-ngd/) | Qualcomm SLIMbus satellite NGD controller, firmware votes and BAM message queues + [`pure-slim-ngd-model`](drivers/platform/slim-ngd/model/) |
| platform | [`pure-spmi-bitbang`](drivers/platform/spmi-bitbang/) | GPIO-driven SPMI serial controller + [`pure-spmi-bitbang-model`](drivers/platform/spmi-bitbang/model/) |

#### Power, thermal management and PWM (38)

| Class | Crate | Role |
|-------|-------|------|
| power | [`pure-bq25600`](drivers/power/bq25600/) | TI BQ25600, BQ25600D and BQ25601D parallel buck chargers + [`pure-bq25600-model`](drivers/power/bq25600/model/) |
| power | [`pure-cp-pmic`](drivers/power/cp-pmic/) | SPMI modem PMIC revision and warm reset + [`pure-cp-pmic-model`](drivers/power/cp-pmic/model/) |
| power | [`pure-exynos-pd`](drivers/power/exynos-pd/) | Zuma PMUCAL runtime power domains, low-power modes and retention + [`pure-exynos-pd-model`](drivers/power/exynos-pd/model/) |
| power | [`pure-fixed-regulator`](drivers/power/fixed-regulator/) | Fixed-voltage supplies with GPIO enable timing and shared votes + [`pure-fixed-regulator-model`](drivers/power/fixed-regulator/model/) |
| power | [`pure-google-bcl`](drivers/power/google-bcl/) | Google battery current limiter and divider mitigation + [`pure-google-bcl-model`](drivers/power/google-bcl/model/) |
| power | [`pure-google-cpm`](drivers/power/google-cpm/) | Google charge manager for negotiated wired and wireless power paths + [`pure-google-cpm-model`](drivers/power/google-cpm/model/) |
| power | [`pure-hl7603`](drivers/power/hl7603/) | HL7603 and HL7603A bypass boost converters + [`pure-hl7603-model`](drivers/power/hl7603/model/) |
| power | [`pure-ln8411`](drivers/power/ln8411/) | Lion Semiconductor LN8411 direct charging and reverse charge pump + [`pure-ln8411-model`](drivers/power/ln8411/model/) |
| power | [`pure-max77779`](drivers/power/max77779/) | Maxim MAX77779 interface PMIC, GPIO, fuel gauge and charger + [`pure-max77779-model`](drivers/power/max77779/model/) |
| power | [`pure-nu1669`](drivers/power/nu1669/) | NuVolta NU1669 wireless power receiver with direct charging and reverse transmitter + [`pure-nu1669-model`](drivers/power/nu1669/model/) |
| power | [`pure-pm8008`](drivers/power/pm8008/) | Qualcomm PM8008 seven-channel LDO regulator + [`pure-pm8008-model`](drivers/power/pm8008/model/) |
| power | [`pure-psci`](drivers/power/psci/) | Arm PSCI CPU and system power management over SMCCC + [`pure-psci-model`](drivers/power/psci/model/) |
| power | [`pure-qcom-gdsc`](drivers/power/qcom-gdsc/) | Qualcomm global distributed switch controller, with the Holi graphics and the canoe (SM8850) domains + [`pure-qcom-gdsc-model`](drivers/power/qcom-gdsc/model/) |
| power | [`pure-qcom-bcl`](drivers/power/qcom-bcl/) | Qualcomm PMIC5 and revision 5 battery current limit monitor and voltage comparators + [`pure-qcom-bcl-model`](drivers/power/qcom-bcl/model/) |
| power | [`pure-qcom-pmic-telemetry`](drivers/power/qcom-pmic-telemetry/) | Qualcomm PMIC rail power, AMOLED panel current, battery temperature and overcurrent records + [`pure-qcom-pmic-telemetry-model`](drivers/power/qcom-pmic-telemetry/model/) |
| power | [`pure-psci-domain`](drivers/power/psci-domain/) | PSCI idle states of CPUs, clusters and the system + [`pure-psci-domain-model`](drivers/power/psci-domain/model/) |
| power | [`pure-qcom-lcdb`](drivers/power/qcom-lcdb/) | Qualcomm PM6150L LCD bias regulator + [`pure-qcom-lcdb-model`](drivers/power/qcom-lcdb/model/) |
| power | [`pure-qcom-lpm`](drivers/power/qcom-lpm/) | Qualcomm low-power modes, RIMPS timers and RPM system sleep + [`pure-qcom-lpm-model`](drivers/power/qcom-lpm/model/) |
| power | [`pure-qcom-pshold`](drivers/power/qcom-pshold/) | Qualcomm PS_HOLD and IMEM with SPMI PON system reset + [`pure-qcom-pshold-model`](drivers/power/qcom-pshold/model/) |
| power | [`pure-qcom-qg`](drivers/power/qcom-qg/) | Qualcomm PMIC5 QG battery monitor, FIFO, ESR and state retention + [`pure-qcom-qg-model`](drivers/power/qcom-qg/model/) |
| power | [`pure-qcom-refgen`](drivers/power/qcom-refgen/) | Qualcomm reference voltage generator + [`pure-qcom-refgen-model`](drivers/power/qcom-refgen/model/) |
| power | [`pure-qcom-rpm-regulator`](drivers/power/qcom-rpm-regulator/) | Qualcomm RPM voltage regulators and railway corner votes + [`pure-qcom-rpm-regulator-model`](drivers/power/qcom-rpm-regulator/model/) |
| power | [`pure-qcom-rpmh-regulator`](drivers/power/qcom-rpmh-regulator/) | Qualcomm RPMh rails: ARC corners, VRM regulators, XOB and PBS switches + [`pure-qcom-rpmh-regulator-model`](drivers/power/qcom-rpmh-regulator/model/) |
| power | [`pure-qcom-smb5`](drivers/power/qcom-smb5/) | Qualcomm SMB5 charger, USB input and Type-C controls over SPMI + [`pure-qcom-smb5-model`](drivers/power/qcom-smb5/model/) |
| power | [`pure-ra9530`](drivers/power/ra9530/) | Renesas RA9530 wireless power receiver and transmitter + [`pure-ra9530-model`](drivers/power/ra9530/model/) |
| power | [`pure-rt6160`](drivers/power/rt6160/) | Richtek RT6160 buck-boost regulator with two programmable voltage selectors + [`pure-rt6160-model`](drivers/power/rt6160/model/) |
| power | [`pure-s2mpg14`](drivers/power/s2mpg14/) | Samsung S2MPG14 and S2MPG15 PMICs, regulator banks, RTC, GPIO and telemetry + [`pure-s2mpg14-model`](drivers/power/s2mpg14/model/) |
| power | [`pure-s51xx-power`](drivers/power/s51xx-power/) | Samsung external CP GPIO power, reset, PCIe wake and shared-region ownership + [`pure-s51xx-power-model`](drivers/power/s51xx-power/model/) |
| power | [`pure-slg51002`](drivers/power/slg51002/) | SLG51002 camera PMIC, LDO, GPIO and sequencer driver + [`pure-slg51002-model`](drivers/power/slg51002/model/) |
| power | [`pure-smb1396`](drivers/power/smb1396/) | Qualcomm SMB1396 paired charge pumps + [`pure-smb1396-model`](drivers/power/smb1396/model/) |
| pwm | [`pure-qcom-lpg`](drivers/pwm/qcom-lpg/) | Qualcomm light pulse generator PWM up to 15 bits, shared pattern RAM and SDAM patterns + [`pure-qcom-lpg-model`](drivers/pwm/qcom-lpg/model/) |
| thermal | [`pure-cp-thermal`](drivers/thermal/cp-thermal/) | Modem-reported thermal zones and update notifications + [`pure-cp-thermal-model`](drivers/thermal/cp-thermal/model/) |
| thermal | [`pure-gs-cooling`](drivers/thermal/gs-cooling/) | Exynos CPU power, cluster and ISP cooling devices + [`pure-gs-cooling-model`](drivers/thermal/gs-cooling/model/) |
| thermal | [`pure-gs-tmu`](drivers/thermal/gs-tmu/) | Google Tensor thermal management unit v3 and ACPM thermal plugin + [`pure-gs-tmu-model`](drivers/thermal/gs-tmu/model/) |
| thermal | [`pure-qcom-cooling`](drivers/thermal/qcom-cooling/) | Qualcomm RPM temperature bands, regulator cooling and CPU isolation + [`pure-qcom-cooling-model`](drivers/thermal/qcom-cooling/model/) |
| thermal | [`pure-qcom-qmi-thermal`](drivers/thermal/qcom-qmi-thermal/) | Qualcomm QMI remote temperature sensors and cooling devices + [`pure-qcom-qmi-thermal-model`](drivers/thermal/qcom-qmi-thermal/model/) |
| thermal | [`pure-qcom-tsens`](drivers/thermal/qcom-tsens/) | Qualcomm TSENS 2.6 temperature monitor and shared firmware recovery + [`pure-qcom-tsens-model`](drivers/thermal/qcom-tsens/model/) |
| thermal | [`pure-usbc-cooling`](drivers/thermal/usbc-cooling/) | USB Type-C thermal isolation and unplug hysteresis + [`pure-usbc-cooling-model`](drivers/thermal/usbc-cooling/model/) |

#### Security (15)

| Class | Crate | Role |
|-------|-------|------|
| security | [`pure-google-gsa`](drivers/security/google-gsa/) | Google security processor mailbox, authenticated image load and GSC + [`pure-google-gsa-model`](drivers/security/google-gsa/model/) |
| security | [`pure-google-tzprot`](drivers/security/google-tzprot/) | Google Trusty media protection service and histogram requests + [`pure-google-tzprot-model`](drivers/security/google-tzprot/model/) |
| security | [`pure-gs-secure-buffer`](drivers/security/gs-secure-buffer/) | Samsung protected DMA buffers, secure IOVA reservations and Trusty memory lending + [`pure-gs-secure-buffer-model`](drivers/security/gs-secure-buffer/model/) |
| security | [`pure-qcom-ce-power`](drivers/security/qcom-ce-power/) | Qualcomm crypto engine resource votes, interconnect ordering and idle release + [`pure-qcom-ce-power-model`](drivers/security/qcom-ce-power/model/) |
| security | [`pure-qcom-hwkm`](drivers/security/qcom-hwkm/) | Qualcomm HWKM transport and wrapped storage key provisioning for ICE + [`pure-qcom-hwkm-model`](drivers/security/qcom-hwkm/model/) |
| security | [`pure-qcom-qce`](drivers/security/qcom-qce/) | Qualcomm Crypto Engine v5 and v6 with BAM command and data transport + [`pure-qcom-qce-model`](drivers/security/qcom-qce/model/) |
| security | [`pure-qcom-qseecom`](drivers/security/qcom-qseecom/) | Qualcomm QSEE kernel application manager, commands and listener continuations + [`pure-qcom-qseecom-model`](drivers/security/qcom-qseecom/model/) |
| security | [`pure-qcom-rng`](drivers/security/qcom-rng/) | Qualcomm MSM hardware RNG with firmware-owned and programmable modes + [`pure-qcom-rng-model`](drivers/security/qcom-rng/model/) |
| security | [`pure-qcom-tme`](drivers/security/qcom-tme/) | Qualcomm Trust Management Engine channel over a QMP mailbox + [`pure-qcom-tme-model`](drivers/security/qcom-tme/model/) |
| security | [`pure-qcom-scm`](drivers/security/qcom-scm/) | Qualcomm secure firmware services over SMCCC, extended arguments and retry handling + [`pure-qcom-scm-model`](drivers/security/qcom-scm/model/) |
| security | [`pure-qcom-secure-buffer`](drivers/security/qcom-secure-buffer/) | Qualcomm batched physical memory assignment and VM access tracking over SCM + [`pure-qcom-secure-buffer-model`](drivers/security/qcom-secure-buffer/model/) |
| security | [`pure-qcom-smcinvoke`](drivers/security/qcom-smcinvoke/) | Qualcomm trusted object transport, kernel client environments and callbacks + [`pure-qcom-smcinvoke-model`](drivers/security/qcom-smcinvoke/model/) |
| security | [`pure-qtee-shmbridge`](drivers/security/qtee-shmbridge/) | Qualcomm QTEE shared-memory bridge registry and contiguous communication pool + [`pure-qtee-shmbridge-model`](drivers/security/qtee-shmbridge/model/) |
| security | [`pure-tpm`](drivers/security/tpm/) | TPM 2.0 over TIS (FIFO) and CRB: localities, burst-count transfers, cancel/idle, startup, self test, PCRs, GetRandom (`drivers/char/tpm/{tpm_tis_core,tpm_crb,tpm2-cmd,tpm-interface}.c`) + [`pure-tpm-model`](drivers/security/tpm/model/) |
| security | [`pure-trusty-smc`](drivers/security/trusty-smc/) | Trusty SMCCC calls, FF-A memory transactions and shared services + [`pure-trusty-smc-model`](drivers/security/trusty-smc/model/) |

#### Storage (10)

| Class | Crate | Role |
|-------|-------|------|
| storage | [`pure-ahci`](drivers/storage/ahci/) | SATA AHCI host driver (`drivers/ata/{ahci,libahci,libata-core,libata-eh}.c`) + [`pure-ahci-model`](drivers/storage/ahci/model/) (HBA with a disk, NCQ, fault injection) |
| storage | [`pure-megaraid-sas`](drivers/storage/megaraid-sas/) | LSI/Broadcom MegaRAID SAS, one `Controller<X: Transport>` over both interfaces: MFI (xscale, ppc, gen2, skinny as chip-table rows; INIT and the reply queue, LD I/O and SCSI pass-through frames with 32/64-bit and IEEE SGLs) and Fusion (Thunderbolt, Invader, Ventura, Aero as generation rows; IOC INIT with RDPQ or contiguous reply queues, request descriptors (64-bit or Aero atomic), one reply queue per MSI-X vector, RAID context v1/v2, IEEE SGLs with chain frames, PD fast path, DCMDs by MFI pass-through); firmware state machine and doorbells, polled DCMDs with Linux's fallbacks, diagnostic resets, both OCR ladders as `Recovery` + `Escalation` (`drivers/scsi/megaraid/megaraid_sas_base.c`, `megaraid_sas_fusion.c`) + [`pure-megaraid-sas-model`](drivers/storage/megaraid-sas/model/) (gen2 MFI and Fusion firmware with boot states, diagnostic resets, QEMU-compatible mode, [`pure-scsi-model`](spec/scsi/model/) logical drives and system PDs) |
| storage | [`pure-mpt3sas`](drivers/storage/mpt3sas/) | LSI/Broadcom MPT Fusion SAS 2.0/3.0 HBAs (SAS2004..SAS3916, MPI 2.0/2.5/2.6; `mpt3sas_pci_table` with per-id flags): IOC state machine, doorbell handshake (IOC Facts, Port Facts, IOC Init), message unit and diagnostic resets, request/reply descriptor queues over up to 32 MSI-X vectors (combined reply queue registers), SCSI IO with MPI or IEEE chained SGLs via [`pure-scsi`](spec/scsi/), config pages (IOC 8, SAS IO Unit 0, SAS Device 0), events and SAS topology discovery with acks, task management and the abort → LUN → target → host reset ladder as `Recovery` + `Escalation` (`drivers/scsi/mpt3sas/`) + [`pure-mpt3sas-model`](drivers/storage/mpt3sas/model/) (MPI 2.x IOC with a word-by-word handshake, diagnostic reset, reply queues, config pages, discovery and hot-plug events, [`pure-scsi-model`](spec/scsi/model/) end devices) |
| storage | [`pure-nvme`](drivers/storage/nvme/) | NVMe PCIe host driver with sync admin submit/poll under the async wrapper (`drivers/nvme/host/{pci,core}.c`) + [`pure-nvme-model`](drivers/storage/nvme/model/) |
| storage | [`pure-nvme-tcp`](drivers/storage/nvme-tcp/) | NVMe/TCP host over a caller-provided non-blocking byte stream: PDU codecs and CRC32C digests, ICReq/ICResp, Connect, the property bring-up, in-capsule and R2T-driven writes, C2H reassembly into caller buffers, keep-alive, the reconnect `Escalation` (`drivers/nvme/host/{tcp,fabrics}.c`) + [`pure-nvme-tcp-model`](drivers/storage/nvme-tcp/model/) (an NVMe/TCP target over in-memory streams, independent PDU framing); model-only |
| storage | [`pure-qcom-ice`](drivers/storage/qcom-ice/) | Family crate for Qualcomm inline crypto engine, UFSHCI and CQHCI capability discovery and keyslot metadata + [`pure-qcom-ice-model`](drivers/storage/qcom-ice/model/) |
| storage | [`pure-sdhci`](drivers/storage/sdhci/) | SD Host Controller (SDMA/ADMA2, Auto CMD12/23, Linux's recovery) with SD and eMMC card bring-up and block I/O, Qualcomm SDCC v5, CQHCI, ICE and RPMB (`drivers/mmc/host/sdhci{,-pci-core}.c`, `drivers/mmc/core/{core,sd,sd_ops,mmc,mmc_ops}.c`) + [`pure-sdhci-model`](drivers/storage/sdhci/model/) (SD/SDHC/eMMC cards) |
| storage | [`pure-smartpqi`](drivers/storage/smartpqi/) | Microchip/Adaptec SmartRAID and SmartHBA over PQI (`pqi_pci_id_table`, 275 subsystems + wildcard): the SIS handshake into PQI mode (mailbox commands, base struct, driver scratch, revert to SIS), the admin queue pair, operational queue creation and deletion, a control queue group for BMIC/CISS discovery (REPORT LUNS formats 2 and 4, IDENTIFY CONTROLLER / PHYSICAL DEVICE), the configuration table with firmware feature negotiation, one queue group per MSI-X vector with RAID and AIO path IUs (spanned and chained SG lists) via [`pure-scsi`](spec/scsi/), the error buffer, the event queue with acknowledgements, heartbeat lockup detection and LUN reset / abort as `Recovery` + `Escalation` (`drivers/scsi/smartpqi/`) + [`pure-smartpqi-model`](drivers/storage/smartpqi/model/) (SIS and PQI firmware, admin and operational queues, config table and heartbeat, events, [`pure-scsi-model`](spec/scsi/model/) volumes and AIO drives); model-only |
| storage | [`pure-ufs`](drivers/storage/ufs/) | UFS host controller (UFSHCI 3.1/4.x): HCE, UIC/DME, legacy doorbell list and MCQ, UPIU codecs, query/descriptors/`fDeviceInit`, SCSI via [`pure-scsi`](spec/scsi/), RPMB, Qualcomm QUniPro and QMP, Exynos GS PCS and PMA, inline encryption, task management, `ufshcd_err_handler` as an `Escalation` (`drivers/ufs/core/{ufshcd,ufs-mcq}.c`, `ufshcd-pci.c`) + [`pure-ufs-model`](drivers/storage/ufs/model/) (UFSHCI + device with a LU0 RAM disk, MCQ) |
| storage | [`pure-usb-uas`](drivers/storage/usb-uas/) | USB Attached SCSI over [`pure-usb`](subsys/usb/): IU codecs, detection and quirks with the Bulk-Only fallback, streams at SuperSpeed, Read/Write Ready at high speed, task management (`drivers/usb/storage/{uas.c,uas-detect.h,unusual_uas.h}`); model in [`pure-usb-model`](subsys/usb/model/) |

#### Wireless · Wi-Fi, Bluetooth, GNSS, NFC and UWB (21)

| Class | Crate | Role |
|-------|-------|------|
| bluetooth | [`pure-btfm-slim`](drivers/bluetooth/btfm-slim/) | Qualcomm WCN Bluetooth voice, A2DP and FM ports over SLIMbus + [`pure-btfm-slim-model`](drivers/bluetooth/btfm-slim/model/) |
| bluetooth | [`pure-btfm-swr`](drivers/bluetooth/btfm-swr/) | Qualcomm WCN Bluetooth and FM audio ports over SoundWire + [`pure-btfm-swr-model`](drivers/bluetooth/btfm-swr/model/) |
| bluetooth | [`pure-btusb`](drivers/bluetooth/btusb/) | Bluetooth USB transport over [`pure-usb`](subsys/usb/) and [`pure-bt-hci`](subsys/bt-hci/): `btusb_table`/`quirks_table` (408 rows), endpoint and SCO altsetting policy, event/ACL reassembly, CSR-clone and BCM92035 setup (`drivers/bluetooth/btusb_main.c`) + [`pure-btusb-model`](drivers/bluetooth/btusb/model/); model-only |
| bluetooth | [`pure-hci-uart`](drivers/bluetooth/hci-uart/) | Bluetooth H:4 transport, Broadcom PatchRAM and Qualcomm WCN3990 bring-up + [`pure-hci-uart-model`](drivers/bluetooth/hci-uart/model/) |
| gnss | [`pure-exynos-gnss`](drivers/gnss/exynos-gnss/) | Samsung Kepler GNSS SPI and GPIO transport + [`pure-exynos-gnss-model`](drivers/gnss/exynos-gnss/model/) |
| gnss | [`pure-qcom-loc`](drivers/gnss/qcom-loc/) | Qualcomm LOC v2 GNSS, assistance, tracking and raw measurements + [`pure-qcom-loc-model`](drivers/gnss/qcom-loc/model/) |
| nfc | [`pure-sn-nci`](drivers/nfc/sn-nci/) | NXP SN-series NFC controller and embedded secure element control over I2C + [`pure-sn-nci-model`](drivers/nfc/sn-nci/model/) |
| nfc | [`pure-st21nfc`](drivers/nfc/st21nfc/) | ST21 NFC I2C transport and NCI controller + [`pure-st21nfc-model`](drivers/nfc/st21nfc/model/) |
| nfc | [`pure-st54spi`](drivers/nfc/st54spi/) | ST54 secure-element SPI transport, pin ownership and timed resets + [`pure-st54spi-model`](drivers/nfc/st54spi/model/) |
| uwb | [`pure-qm35`](drivers/uwb/qm35/) | Qorvo QM35 UWB over high-speed SPI + [`pure-qm35-model`](drivers/uwb/qm35/model/) |
| wireless | [`pure-ath10k`](drivers/wireless/ath10k/) | Qualcomm WCN3990 SNOC WLAN copy engines, HTC, HTT and WMI-TLV + [`pure-ath10k-model`](drivers/wireless/ath10k/model/) |
| wireless | [`pure-ath11k`](drivers/wireless/ath11k/) | Qualcomm ath11k/ath12k PCIe transport (QCA6390, WCN6855, QCA2066, QCA6698AQ, QCN9074; WCN7850, QCN9274, WCN786x (Peach), QCC2072 as rows): per-chip table, BAR window, PCIe software reset, firmware boot over [`pure-mhi`](subsys/mhi/), the QRTR/QMI firmware boot (host caps, firmware memory from a caller pool, board-2.bin selection, regdb/caldata, M3, CE layout; WCN7850 shadow layout), Copy Engines over HAL SRNGs, HTC credits and handshake, WMI framing, crash → RDDM dump → restart (`drivers/net/wireless/ath/ath11k/{pci,pcic,mhi,ce,hal,htc,wmi,qmi,hw,core}.c`, `ath12k/{qmi,core}.c`, `ath12k/wifi7/{pci,hw,ce,mhi,hal_wcn7850}.c`) + [`pure-ath11k-model`](drivers/wireless/ath11k/model/) (window, MHI engine, WLFW QMI firmware that requires the boot exchange, CE engine, HTC/WMI target, faults) |
| wireless | [`pure-brcmfmac`](drivers/wireless/brcmfmac/) | Broadcom fullmac PCIe transport, NCI, firmware IPC, flow rings and Ethernet + [`pure-brcmfmac-model`](drivers/wireless/brcmfmac/model/) |
| wireless | [`pure-iwlwifi`](drivers/wireless/iwlwifi/) | Intel Wi-Fi PCIe transport (7000 to Bz/Sc as family rows; 7000, 8000, 9000, 22000, AX210 and Bz boot): PCI table, NIC ownership and power-up, firmware TLV parsing, section load through the FH service channel (8000/9000 secure-boot handshake, 9000 paging), context-info v1/v2 + IML self-load, alive, host command queue (sync submit/poll, sequence matching), single- and multi-queue RX rings, gen1 TX queues on the host-driven scheduler and gen2 TX queues and allocation, MSI-X/ICT cause decode, error tables → restart escalation (`drivers/net/wireless/intel/iwlwifi/{pcie/*,iwl-trans,iwl-drv,fw/{dump,paging}}.c`) + [`pure-iwlwifi-model`](drivers/wireless/iwlwifi/model/) (CSR/FH/periphery/SRAM, section-loading and self-loading ROMs, scheduler, minimal firmware, rx/tx echo, faults, refusal of out-of-order hosts) |
| wireless | [`pure-mt76`](drivers/wireless/mt76/) | MediaTek mt76 PCIe WiFi transport (connac2 MT7921/7922/7920/7902, connac3 MT7925/7927/7928, MT7915/7916 with two WFDMAs, WA firmware, second PCIe function, DBDC band 1 and SER): WFDMA descriptor rings, chip address remap (L1/L2), power ownership, subsystem and WPDMA resets, MCU command channel (sync submit/poll, sequence matching, connac2/connac3 framing), ROM patch and RAM (WM + WA; MT7928 CBMCU patch + PHY RAM) firmware download, interrupts, core dump and recovery ladder (`drivers/net/wireless/mediatek/mt76/{dma,mcu,mt76_connac_mcu,mt792x_dma,mt792x_core}.c`, `mt7921/pci*.c`, `mt7925/{pci,pci_mcu,pci_mac}.c`, `mt7915/{pci,mmio,dma,mcu,init,mac}.c`) + [`pure-mt76-model`](drivers/wireless/mt76/model/) (all three families incl. MT7927/MT7928 and band 1 traffic: WFDMA engines, remap windows, minimal MCU firmware rejecting wrong sequences, SER, rx/tx echo, faults) |
| wireless | [`pure-qcom-icnss`](drivers/wireless/qcom-icnss/) | Qualcomm integrated WLAN subsystem controller over WLFW and DMS + [`pure-qcom-icnss-model`](drivers/wireless/qcom-icnss/model/) |
| wireless | [`pure-qcom-modem`](drivers/wireless/qcom-modem/) | Qualcomm modem management, UIM, network access, messaging and telephony + [`pure-qcom-modem-model`](drivers/wireless/qcom-modem/model/) |
| wireless | [`pure-qcom-wcn-power`](drivers/wireless/qcom-wcn-power/) | WLAN and Bluetooth power sequencing of Qualcomm WCN786x combo chips + [`pure-qcom-wcn-power-model`](drivers/wireless/qcom-wcn-power/model/) |
| wireless | [`pure-realtek`](drivers/wireless/realtek/) | Family crate for rtw88/rtw89: the buffer-descriptor index register and its `wp`/`rp` ring arithmetic (`BdIndex`, Kani against both drivers' Linux expressions) |
| wireless | [`pure-rtw88`](drivers/wireless/rtw88/) | Realtek rtw88 PCIe WiFi transport (RTL8822BE, RTL8822CE, RTL8821CE, RTL8723DE, RTL8814AE): chip rows, power sequences as Linux's tables (extracted, PCIe rows), e-fuse dump and logical-map replay, firmware header (3081 and 8051) and download (reserved page through the beacon queue + DDMA with checksum; the 8051 register window), TX FIFO layout, queue mapping, priority queues and H2C queue, H2C mailboxes and packets, C2H events with a sync/async query, PCIe PHY (MDIO/DBI) and link power, TX/RX buffer-descriptor rings (Kani index math), interrupts, firmware-crash `Escalation`, LPS deep handshake (`drivers/net/wireless/realtek/rtw88/{pci,mac,fw,efuse,main,ps,tx,rx}.c`, `rtw8822b/c.c`, `rtw8821c.c`, `rtw8723d.c`, `rtw8814a*.c`) + [`pure-rtw88-model`](drivers/wireless/rtw88/model/) (power state machine, e-fuse, beacon queue, DDMA, 3081/8051 CPUs, mailboxes and minimal firmware, DMA echo, MDIO/DBI, faults) |
| wireless | [`pure-rtw89`](drivers/wireless/rtw89/) | Realtek rtw89 PCIe WiFi transport (RTL8852BE, RTL8852AE, RTL8851BE, RTL8852CE, RTL8922AE): chip rows, power-on/off as `Op` tables (Linux's `pwr_on_seq` and `pwr_on_func` forms, BE `reset_pwr_state`), download-mode DLE/HFC (AX and BE), PCIe pre/post-init (`pci.c` and `pci_be.c`), TX/RX buffer-descriptor rings with WD pages, release reports and the FWCMD multi-tag window (Kani `wp`/`rp` math), firmware file (container, header v0/v1, sections, security trailers) and download, H2C/C2H channel (sync submit + done-ack matching), register mailbox, interrupts, SER as a state machine with `Escalation` (`drivers/net/wireless/realtek/rtw89/{pci,mac,fw,ser,core}.c`, `rtw8852a/b/c.c`, `rtw8851b.c`, `rtw8922a.c`, `mac_be.c`, `pci_be.c`) + [`pure-rtw89-model`](drivers/wireless/rtw89/model/) (power/XTAL/MDIO with per-chip sequence checks, DLE, WCPU download (AX and BE handshakes), DMA engine with rx/tx echo and RPQ reports, minimal firmware: acks, echo, mailbox, SER handshake; faults) |

### Shared crates and harnesses

#### Base · hardware traits, observation and simulation (3)

| Crate | Role |
|-------|------|
| [`pure-hw`](base/hw/) | The boundary: `Mmio`, `PortIo`, `DmaBuffer`, `Clock`/`Sleep`/`Barrier`/`Diag` (`Hal` is their blanket alias), `PciConfig` with capability walks, `PciKey` and `ConfigMmio`, AMBA ids, typed registers and `regs!` maps, verified ring math, `DescRing` and `TagSet`, labelled waits (`wait::{bit, field, until, backoff, Paced}` with `Bound`), `errors!`, `Event`s and lifecycle stages, `exec::Task`, `Segment`, `ByteSource`, `flags!`, `NopHal` and `testing::{ZeroMmio, ZeroConfig}`. `no_std`, no deps, no unsafe |
| [`pure-probe`](base/probe/) | Observation without driver code: `Traced`/`TracedConfig`/`TracedDma`/`TracedHal` adapters into a `Sink` (`CellRing`, `LogSink`), fence and sync auditors, `regs!`-map decoding, metrics, `query` scans, fault injection (`Faulty`/`FaultyConfig` with `Removal`, `GoneAfter`, `Stuck`, `DropWrites`, `Flip`; `FaultyHal`). `no_std`, no alloc, no unsafe |
| [`pure-sim`](base/sim/) | Deterministic simulator: virtual clock, bus memory, the `Device` trait over a `Ctx` (interrupt line and MSI-X vectors), dword register files, PCI configuration bytes, `run`/`run_within`; every access, fence, DMA access and sync recorded as `probe` records |

#### Specifications · protocol and wire formats (56)

| Crate | Role |
|-------|------|
| [`pure-afbc`](spec/afbc/) | Packed AFBC superblock grids and header and payload extents |
| [`pure-aoc-command`](spec/aoc-command/) | AoC command and container headers |
| [`pure-apr`](spec/apr/) | Qualcomm Asynchronous Packet Router v2 headers, replies and routing |
| [`pure-gpr`](spec/gpr/) | Qualcomm Generic Packet Router headers, replies and port addresses |
| [`pure-audioreach`](spec/audioreach/) | Qualcomm AudioReach graph, media, shared memory and resource messages |
| [`pure-arm-mpidr`](spec/arm-mpidr/) | Arm affinity fields shared by CPU and interrupt controllers |
| [`pure-binary32`](spec/binary32/) | Integer conversion of IEEE 754 binary32 protocol fields |
| [`pure-binary64`](spec/binary64/) | Integer conversion of IEEE 754 binary64 fields |
| [`pure-cdm`](spec/cdm/) | Qualcomm camera command dispatcher instruction format |
| [`pure-cpif`](spec/cpif/) | Samsung CPIF shared-memory modem transport formats |
| [`pure-dp`](spec/dp/) | DisplayPort 8b/10b links, DPCD, AUX and Alt Mode codecs |
| [`pure-dsc`](spec/dsc/) | VESA DSC picture parameter sets and RGB rate control |
| [`pure-ect`](spec/ect/) | Samsung Exynos characteristic table reader + [`pure-ect-model`](spec/ect/model/) |
| [`pure-eth`](spec/eth/) | IEEE 802.3 for every NIC: MAC addresses, Ethernet CRC, speed/duplex, pause resolution (Annex 28B), clause-22/45 MII registers, Ethernet/VLAN/ARP/IPv4/UDP/TCP framing and checksums, the Toeplitz RSS hash |
| [`pure-exynos-color`](spec/exynos-color/) | Samsung CAL scaler taps, polyphase selection and HDR transfer data |
| [`pure-fastrpc`](spec/fastrpc/) | Qualcomm FastRPC scalar, message, shared memory and process service formats |
| [`pure-fb`](spec/fb/) | Framebuffer primitives for display drivers: DRM fourccs and format info, Linux's pixel conversions, clip rects and damage, fill/copy/glyph/damage blits, EDID decoding (`drm_fourcc.c`, `drm_format_helper.c`, `drm_rect.c`, `drm_edid.c`, fbdev `cfb*.c`) |
| [`pure-flatbuffers`](spec/flatbuffers/) | Checked, allocation-free FlatBuffers tables and vectors for firmware protocols |
| [`pure-gcip`](spec/gcip/) | Google common accelerator firmware image and mailbox protocols |
| [`pure-hda-spec`](spec/hda/) | Intel HD Audio codecs every host shares: the BDL entry and the stream format word with `rate_bits[]` (`sound/hda/core/{stream,device}.c`, `include/sound/hda_verbs.h`), lifted from [`pure-hda`](drivers/sound/hda/) and [`pure-sof`](drivers/sound/sof/) |
| [`pure-hid`](spec/hid/) | HID 1.11 class codecs for every HID transport: report-descriptor items and report sizes, report types, class requests, the HID descriptor, usage pages, boot keyboard/mouse reports (`hid-core.c` sizing, `usbkbd.c`/`usbmouse.c`) |
| [`pure-ipa`](spec/ipa/) | Qualcomm IPA 4.11 commands, status, routing and packet processing tables |
| [`pure-iso7816`](spec/iso7816/) | ISO 7816 APDU and T=1 block codecs with answer-to-reset parsing |
| [`pure-jpeg`](spec/jpeg/) | Baseline JPEG frames, Huffman coding, markers and quantization tables |
| [`pure-mdt`](spec/mdt/) | Qualcomm ELF metadata, relocation and segment plans for PAS firmware |
| [`pure-mipi`](spec/mipi/) | Shared MIPI CSI-2 and DSI header correction and packet checksums |
| [`pure-mpi2`](spec/mpi2/) | LSI/Broadcom MPI 2.x codecs every MPI host shares: request descriptor words and the typed MPI descriptors, reply descriptors with the unused rule, `MPI2_IOC_INIT_REQUEST`, MPI and IEEE scatter/gather elements, the SCSI IO header offsets (`drivers/scsi/mpt3sas/mpi/mpi2*.h`), lifted from [`pure-mpt3sas`](drivers/storage/mpt3sas/) and [`pure-megaraid-sas`](drivers/storage/megaraid-sas/) (Fusion) |
| [`pure-nci`](spec/nci/) | NFC Controller Interface packets, capabilities, reassembly and flow control |
| [`pure-nvme-spec`](spec/nvme/) | NVMe codecs every host shares: SQE/CQE, status (with the fabrics codes), Identify, features, admin and NVM commands, SGLs with fabrics subtypes, the `CAP`/`VS`/`CC`/`CSTS`/`CRTO` property layouts, fabrics Connect/Property Get/Set and NQNs (`include/linux/nvme.h`, `drivers/nvme/host/fabrics.c`), lifted from [`pure-nvme`](drivers/storage/nvme/) for the PCIe and TCP hosts |
| [`pure-protobuf`](spec/protobuf/) | Checked Protocol Buffers wire codec for firmware protocols |
| [`pure-q6`](spec/q6/) | Qualcomm AVS core, AFE, ADM, ASM and voice service payloads |
| [`pure-qca-fw`](spec/qca-fw/) | Qualcomm WLAN firmware board container and HTC and WMI-TLV framing |
| [`pure-qmap`](spec/qmap/) | Qualcomm MAP multiplexing, checksum, coalescing and in-band flow control |
| [`pure-qmi`](spec/qmi/) | Qualcomm QMI transaction format, TLVs and service codecs for modem and remote processors |
| [`pure-qrtr`](spec/qrtr/) | Qualcomm IPC router datagrams and service announcements |
| [`pure-qtee`](spec/qtee/) | Qualcomm QTEE object invocation, callback and asynchronous release transport formats |
| [`pure-raw-ip`](spec/raw-ip/) | Raw IPv4 and IPv6 offload headers, scatter checksums and TCP or UDP segmentation |
| [`pure-sms`](spec/sms/) | Short messages of 3GPP TS 23.040: delivered, submitted and reported ones, and their alphabets |
| [`pure-rpmb`](spec/rpmb/) | Legacy JEDEC replay protected memory block frames, routing and response validation + [`pure-rpmb-model`](spec/rpmb/model/) |
| [`pure-rpmh-stats`](spec/rpmh-stats/) | Qualcomm RPMh subsystem sleep statistics records |
| [`pure-cmd-db`](spec/cmd-db/) | Qualcomm RPMh command database |
| [`pure-rtc`](spec/rtc/) | Real-time-clock vocabulary: `RtcTime`, seconds ↔ date over the proleptic Gregorian calendar, leap years, weekday, BCD (`drivers/rtc/lib.c`, `include/linux/bcd.h`) |
| [`pure-s10b`](spec/s10b/) | Samsung split 8+2 ten-bit image storage and plane arithmetic |
| [`pure-sbwc`](spec/sbwc/) | Samsung block compression pitch, planes and allocation geometry |
| [`pure-scmi`](spec/scmi/) | Arm SCMI message headers, shared memory layout, base and performance protocols |
| [`pure-gunyah-rm`](spec/gunyah-rm/) | Messages of the Gunyah resource manager and of mem-buf |
| [`pure-scsi`](spec/scsi/) | SCSI CDB, sense, INQUIRY and VPD, REPORT LUNS, UNMAP, READ CAPACITY, MODE SENSE codecs (`scsi_common.c`, `sd.c`) for virtio-scsi, USB BOT, UAS and UFS + [`pure-scsi-model`](spec/scsi/model/) (a SCSI disk target with unit attentions, sense and fault injection, used by the transport models) |
| [`pure-serial-audio`](spec/serial-audio/) | I²S and TDM frame geometry, clock and slot validation and signed sample packing |
| [`pure-sff`](spec/sff/) | SFP module management (SFF-8472 / SFF-8079): the `0xA0` serial ID and `0xA2` diagnostics pages, identifier and compliance codes, vendor OUI, the ethtool module-info decision and dump layout (`ixgbe_get_module_info()`, `igb_get_module_info()`) for ixgbe and igb |
| [`pure-spi-nor`](spec/spi-nor/) | SPI NOR flash vocabulary: JESD216 SFDP (header, Basic Flash Parameter Table, 4-byte Address Instruction Table, Sector Map), the opcode set, read/program command selection and the erase planner (`drivers/mtd/spi-nor/{sfdp,core}.c`) + [`pure-spi-nor-model`](spec/spi-nor/model/) (a flash with NOR program semantics, status register, busy times and an SFDP image) |
| [`pure-trusty-ipc`](spec/trusty-ipc/) | Trusty IPC channel, control message and shared object wire formats |
| [`pure-uci`](spec/uci/) | UWB Controller Interface packets, sessions, ranging and data |
| [`pure-usb-pd`](spec/usb-pd/) | USB Power Delivery 2.0 and 3.0 messages, extended chunks and source contracts |
| [`pure-venus`](spec/venus/) | Qualcomm Venus linear, tiled and UBWC surface memory layouts |
| [`pure-vidc-hfi`](spec/vidc-hfi/) | Qualcomm VIDC Host Firmware Interface packets, rings and codec metadata |
| [`pure-wlan`](spec/wlan/) | IEEE 802.11 channel, management element and data frame codecs |

#### Subsystems · shared interfaces and bus cores (48)

| Crate | Role |
|-------|------|
| [`pure-adc`](subsys/adc/) | Unipolar ADC channels, voltage bounds and resistive dividers + [`pure-adc-model`](subsys/adc/model/) |
| [`pure-arm-sysreg`](subsys/arm-sysreg/) | AArch64 system register access and instruction ordering + [`pure-arm-sysreg-model`](subsys/arm-sysreg/model/) |
| [`pure-blit`](subsys/blit/) | Checked image storage, concurrent DMA readers and exclusive writeback leases + [`pure-blit-model`](subsys/blit/model/) |
| [`pure-bt-hci`](subsys/bt-hci/) | Bluetooth HCI host core: command/event/ACL/SCO/ISO codecs, command and buffer credits, `Control`/`Data` split fed by a sync `Demux`, the `hci_init1..4_sync` bring-up with `HCI_QUIRK_*`, inquiry, LE scan, (LE) connections over a `Transport` trait (`net/bluetooth/hci_{core,sync,event}.c`) + [`pure-bt-hci-model`](subsys/bt-hci/model/) (software controller with peers and fault injection) |
| [`pure-charger`](subsys/charger/) | Charger paths, USB Power Delivery and programmable source contracts + [`pure-charger-model`](subsys/charger/model/) |
| [`pure-clock`](subsys/clock/) | Shared clock demand aggregation and provider interface + [`pure-clock-model`](subsys/clock/model/) |
| [`pure-cpuidle`](subsys/cpuidle/) | CPU and cluster voting, domain deadlines and power-state timing |
| [`pure-csi2`](subsys/csi2/) | MIPI CSI-2 channels, lane maps, timing bounds and packed camera samples |
| [`pure-dma`](subsys/dma/) | DMAengine transfers, cyclic buffer geometry and asynchronous channel interface + [`pure-dma-model`](subsys/dma/model/) |
| [`pure-dp-aux`](subsys/dp-aux/) | Native DisplayPort AUX transfers and DPCD windows + [`pure-dp-aux-model`](subsys/dp-aux/model/) |
| [`pure-dsi`](subsys/dsi/) | MIPI DSI link, packet, display timing and DCS operations + [`pure-dsi-model`](subsys/dsi/model/) |
| [`pure-gcip-runtime`](subsys/gcip-runtime/) | Google accelerator resources and DMA domains + [`pure-gcip-runtime-model`](subsys/gcip-runtime/model/) |
| [`pure-gpio`](subsys/gpio/) | Polarity, IRQ sense, reset pulses and GPIO key debounce + [`pure-gpio-model`](subsys/gpio/model/) |
| [`pure-gpu`](subsys/gpu/) | GPU completion timelines, fault causes and reset scopes ([design](docs/gpu-design.md)) |
| [`pure-gsa`](subsys/gsa/) | Google GSA firmware loader and hardware-manager protocol |
| [`pure-i2c`](subsys/i2c/) | I2C/SMBus core: messages, `I2C_FUNC_*`, SMBus protocols and data, the `I2c`/`Smbus` adapter traits, `i2c_smbus_*` client helpers, masked byte writes, PEC, SMBus-over-I2C emulation (`include/linux/i2c.h`, `i2c-core-smbus.c`) + [`pure-i2c-model`](subsys/i2c/model/) (event-level targets, SMBus EEPROM, ideal adapter) |
| [`pure-iif`](subsys/iif/) | Google direct inter-IP DMA fence tables and completion ownership |
| [`pure-interconnect`](subsys/interconnect/) | Interconnect bandwidth requests and devfreq operating points + [`pure-interconnect-model`](subsys/interconnect/model/) |
| [`pure-iommu`](subsys/iommu/) | IOMMU core: the contracts a DMA layer programs against, with Arm stage-1 tables and shared TLB invalidation for SMMUv2 and SMMUv3: `Domain` (map/unmap returning the flush they owe, `flushed`, `iova_to_phys`, `PageSizes`), `Invalidate`/`InvalidationQueue` (async, and sync submit/poll), `Attach` (device → domain, blocking), `Fault` as plain data, `Prot` (`include/linux/iommu.h`, `iommu_pgsize()`) + [`pure-iommu-model`](subsys/iommu/model/) |
| [`pure-ipc`](subsys/ipc/) | Nonblocking coprocessor packet and byte-stream endpoints + [`pure-ipc-model`](subsys/ipc/model/) |
| [`pure-lpass-clock`](subsys/lpass-clock/) | Shared LPASS hardware, core and NPL clock voting + [`pure-lpass-clock-model`](subsys/lpass-clock/model/) |
| [`pure-lwis`](subsys/lwis/) | Lightweight Imaging Subsystem event fan-out and transaction scheduling |
| [`pure-mhi`](subsys/mhi/) | Qualcomm MHI host bus core: BHI/BHIe firmware download (BHI, BHIe, FBC), the MHI/PM state machine and transition table, context arrays, command/transfer/event rings, wake vote, SYS_ERR recovery and RDDM dumps, with `Escalation` (`drivers/bus/mhi/host/{boot,init,main,pm}.c`) + [`pure-mhi-model`](subsys/mhi/model/) (embeddable `MhiEngine` with a `Firmware` hook; model-only) |
| [`pure-nfc`](subsys/nfc/) | NFC controller and secure element ownership on a shared package |
| [`pure-nvmem`](subsys/nvmem/) | Byte provider interfaces and little-endian NVMEM bit cells |
| [`pure-pci`](subsys/pci/) | PCI/PCIe core: ECAM, enumeration and bus numbering, BAR and bridge-window sizing, resource assignment, capabilities, MSI/MSI-X, PM, FLR, AER, native hotplug, ASPM/L1SS, DPC, PTM/ACS/ARI, SR-IOV (`drivers/pci/{probe,setup-bus,setup-res,pci,access,iov,quirks}.c`, `msi/msi.c`, `pcie/{aer,aspm,dpc,ptm}.c`, `hotplug/pciehp_*.c`) + [`pure-pci-model`](subsys/pci/model/) (routed PCIe hierarchy behind ECAM with slots, AER, DPC) |
| [`pure-perf`](subsys/perf/) | Pinned performance events and shared counter groups |
| [`pure-pwm`](subsys/pwm/) | Pulse width modulation provider and pattern requests |
| [`pure-regulator`](subsys/regulator/) | Voltage selector ranges, ramp times and common regulator status |
| [`pure-rpm`](subsys/rpm/) | Qualcomm Resource Power Manager vote interface + [`pure-rpm-model`](subsys/rpm/model/) |
| [`pure-rpmh`](subsys/rpmh/) | Qualcomm RPMh requests, bus and CRM votes and AOSS messages + [`pure-rpmh-model`](subsys/rpmh/model/) |
| [`pure-scanout`](subsys/scanout/) | Display planes, DMA extents, crop, rotation and blending |
| [`pure-scm`](subsys/scm/) | Qualcomm secure channel requests, VM ownership transfers and the GPU SMMU aperture + [`pure-scm-model`](subsys/scm/model/) |
| [`pure-slimbus`](subsys/slimbus/) | MIPI SLIMbus element access, channel scheduling and grouped stream control + [`pure-slimbus-model`](subsys/slimbus/model/) |
| [`pure-smccc`](subsys/smccc/) | Arm SMCCC register interface, function IDs and architectural discovery + [`pure-smccc-model`](subsys/smccc/model/) |
| [`pure-soundwire`](subsys/soundwire/) | MIPI SoundWire manager, peripheral register access and stream scheduling + [`pure-soundwire-model`](subsys/soundwire/model/) |
| [`pure-spi`](subsys/spi/) | SPI transactions and full-duplex FIFO cursors + [`pure-spi-model`](subsys/spi/model/) |
| [`pure-spmi`](subsys/spmi/) | SPMI extended register transactions and peripheral addressing + [`pure-spmi-model`](subsys/spmi/model/) |
| [`pure-syscon`](subsys/syscon/) | Checked access to shared system controller register banks |
| [`pure-thermal`](subsys/thermal/) | Cooling devices, thermal zones and calibrated thermistor trip conversion |
| [`pure-touch`](subsys/touch/) | Type B touch contacts, gestures, settings replay and suspend coordination |
| [`pure-trusty`](subsys/trusty/) | Trusty service requests and shared memory ownership |
| [`pure-uart`](subsys/uart/) | 8N1 UART ports, line discipline and resumable byte transfers + [`pure-uart-model`](subsys/uart/model/) |
| [`pure-ucsi`](subsys/ucsi/) | USB Type-C Connector System Software Interface policy manager + [`pure-ucsi-model`](subsys/ucsi/model/) |
| [`pure-usb`](subsys/usb/) | USB core over a `HostController` trait: Linux's tolerant descriptor parser, hub driver and `PortMachine`, enumeration, quirks, LPM, streams and isochronous transfers, delegated audio rings with `IsochOffload`, lossless `Backpressure` polling; features `hid` (boot keyboard/mouse over [`pure-hid`](spec/hid/)) and `storage` (Bulk-Only over [`pure-scsi`](spec/scsi/)) (`drivers/usb/core/{hub,message,config,quirks,generic}.c`, `hid/usbhid/usb{kbd,mouse}.c`, `usb/storage/transport.c`) + [`pure-usb-model`](subsys/usb/model/) (HCD-level bus with hubs, keyboards, disks, UAS, NCM and audio devices) |
| [`pure-video`](subsys/video/) | Shared video codec session types, DMA frame queues and reference retention |
| [`pure-watchdog`](subsys/watchdog/) | Watchdog refresh and liveness checks |
| [`pure-wondertap`](subsys/wondertap/) | Google Wonder virtual soft-MAC and Wondertap provider interface + [`pure-wondertap-model`](subsys/wondertap/model/) |

#### Harnesses · bare-metal support and QEMU scenarios (4)

| Crate | Role |
|-------|------|
| [`boot-qemu`](harness/boot-qemu/) | Bare-metal aarch64 (`virt`) image running the drivers against QEMU's devices |
| [`boot-qemu-x86`](harness/boot-qemu-x86/) | Bare-metal x86_64 (`q35`) image running the drivers against QEMU's devices |
| [`hal-baremetal`](harness/hal-baremetal/) | Caller-side reference: volatile MMIO, coherent DMA, a busy-wait and a polling (`Deadline`) Hal, with their `Send`/`Sync` arguments. Where the `unsafe` lives |
| [`qemu-scenarios`](harness/scenarios/) | The QEMU scenarios (one file per driver, behind features), their runner, PCI bring-up through [`pure-pci`](subsys/pci/), the consoles, the executor-free `concurrent_bring_up`; shared by both boot crates |

## Getting started

```sh
direnv allow                 # or: nix-shell -A shell
scripts/check.sh --fast -p nvme   # one crate and its model: fmt, deps, clippy, tests, targets
scripts/check.sh             # full gate: + docs and Kani for every no_std crate
scripts/qemu-run.sh          # aarch64 scenarios; scripts/qemu-run-x86.sh for x86_64
scripts/asm-check.sh         # proves a doorbell write is one store
```

Kani proofs: `scripts/kani-setup.sh` once, then `scripts/kani.sh -p <crate>`.

## Verification

Every pure function has a property test against an executable model and,
where its inputs are bounded, a Kani proof that is actually run. Every driver
is exercised end to end against a device model derived from the spec with
fault injection, its traces are audited for missing fences and cache
maintenance, and its bring-up is swept for surprise removal at every
register access; it also runs against QEMU's device models on bare metal
where QEMU has one. The tiers are defined in `ARCHITECTURE.md`; each
driver's README says which tier each component reaches.

## What "fast" means here

The abstractions are generic parameters, so after monomorphisation a driver's
MMIO write *is* the caller's volatile store, and observation compiles to
nothing unless the caller asks for it. `scripts/asm-check.sh` asserts it:

```text
probes::doorbell_write:          ; Window<VolatileMmio> + Reg::at(queue, 8)
    mov  rax, [rdi]
    add  rax, [rdi + 16]
    mov  dword ptr [rax + 8*rsi + 4096], edx
    ret
```
