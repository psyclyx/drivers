# halos-fp-tee

Hardware control around trusted fingerprint devices. References are the
[FPC1020 TEE driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/oplus_fp_drivers/fpc/fpc1020_tee.c),
[Goodix optical driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/oplus_fp_drivers/goodix_optical_fp)
(`gf_platform.c`, `gf_spi.c`, `gf_spi.h`, `gf_netlink.c`) and
[common strap handler](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/oplus_fp_drivers/oplus_fp_common).
The trusted environment retains exclusive access to SPI and biometric data.

## Integration

- Sample optional logical ID straps in low-bit-first order. Supply your
  own chip selection and resource configuration. FPC1020 takes a list
  of supplies with no reset output. Goodix also takes reset and optional
  clocks. Each regulator index is a distinct, preconfigured vote.
  For an RPM LDO use `qcom_rpm_regulator::Controller::preset` with
  the applicable voltage and load. The first table entry has level one.
- On push-pull reset and enable outputs with reliable immediate
  readback, use `gpio::output::Checked(&mut bank)` for both `Power`
  and `reset`. A dropped write then keeps the device unarmed. Confirm
  the supplies and outputs by completing `shutdown` before retrying.
- Configure the IRQ input, inactive enables and asserted reset. Call
  `start` to apply up to four ordered regulator, GPIO or automatic
  steps. For Goodix this combines power-up and the initial reset
  release. To separate the steps use `power_up`, optionally establish
  clocks while reset remains asserted, then call `reset`. A short reset
  pulse while running preserves the existing IRQ gate. `cycle` holds reset across
  a complete power removal and restart.
- Route a one-shot IRQ with the configured polarity. Apply `armed` to
  the IRQ mask and wake controller. The two Linux drivers request a
  rising edge. Configure the logical polarity from the actual interrupt
  signal. Forward threaded interrupts,
  trusted optical contacts, display power and UI readiness. Goodix
  payloads are 32 bytes, with zero padding and optional touch detail.
  FPC clients use the IRQ notification and logical pin sample directly.
  The host owns event queues, timers, IRQ acknowledgment and suspend.
- If needed, select a core rate the provider can satisfy exactly up to
  1 MHz. `Clocks::select` takes a provider rate table and picks the
  highest eligible frequency. Supply a dedicated clock port. Quiesce the trusted client and
  release the clock pair before power removal. After cancellation or
  failure, recover the underlying providers, call `clocks(false)` if
  `voted()`, then retry `shutdown` with the same resources. In-flight
  votes count as active until release succeeds.
- Quiesce the transport before retrying. Keep the same monotonic clock.
  An interrupted enable retains its per-rail delay. An uncertain write
  starts the full delay at recovery. Goodix also waits after the rail
  sequence, after both reset edges and during the extra off interval
  of a power cycle. Shutdown finishes an interrupted hold before the
  next change. If an off request fails, the off interval begins when
  the last release succeeds.

This crate excludes trusted commands, image access, identity matching,
Linux character devices, netlink sockets, synthetic key injection and
board-specific rail voltage selection. Hardware validation is pending.

## OnePlus 15

The phone binds `oplus,fp_spi` to the unified driver in
`oplus/secure/biometrics/fingerprints/bsp/uff` (`fp_driver.c`,
`fp_platform.c`, `fingerprint_event.c`). It serves the ultrasonic sensor
exactly as its Goodix ancestor does, so use `Chip::Goodix` with
`Timeouts::UFF`. The device tree gives one 3.2 V regulator at 150 mA with
no delay, reset on GPIO 82 (active low) and a rising interrupt on GPIO 99.
It has no `uff,gpio_intr3`, so that contact strobe is left out. `Notice`
encodes the 272-byte record its reader receives. The driver's second
variant `ree_spi` gives the host the SPI bus and is not selected here.
The sensor protocol itself is not in the sources: it runs in the trusted
environment.

## Verification

| [T1 properties](tests/controller.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Wake holds and event detail | Sensor power and interrupt sequencing | Wake expiration and pin assignment |

27 tests passed natively, the first 25 also under Miri with four property cases.
Tests cover both families, supply timing, clock
ordering, event payloads, wake management and recovery after failed or
cancelled writes and dropped transitions. The IRQ integration test
uses the TLMM controller with checked reset and enable outputs,
DMA and fence audits, and removal at each of 86 MMIO accesses. A
second test powers the same sensor interface from a real RPM LDO driver
through GLINK and IPCC alongside TLMM, with all 169 transport accesses
covered by removal injection. Seven Kani harnesses check wake expiry,
contact visibility, record bounds, rate selection, resource aliases and interrupt gating. The WASI example powers a sensor, services an IRQ
and shuts down. The payload benchmark compiled without a timing run.

Debug x86-64 futures with NopHal and the synthetic providers are Send.
Sizes in bytes are 464 for start, 456 for power_up, cycle and shutdown, 344 for
reset and 264 for clock voting.
