# halos-ir-spi

Consumer infrared transmitter on an SPI data output, as on the OnePlus 15
(`oplus,kookong_ir_core` and `oplus,kookong_ir_spi`). Behavior follows
`oplus/sensor/kernel/oplus_consumer_ir/oplus_ir_spi.c` and `oplus_ir_core.c`
in the OnePlus SM8850 modules. The LED follows the data line, so the
message contains the carrier itself. Model-only: no hardware run.

## Integration

- Create a `Modulator` from the SPI clock, the carrier (20 to 60 kHz) and
  the duty divisor (`DUTY`, one third, when the device tree gives none).
  Patterns are alternating mark and space times in microseconds.
- `size` gives the image size, at most 4194303 bytes. Encode into a buffer
  the adapter can send in one message without gaps. Marks hold whole
  carrier periods, and the remainder moves into the next space.
- Pass the clock the adapter really generates. Linux assumes the requested
  5 MHz. A serial engine that divides 24 or 19.2 MHz yields 4.8 MHz, and
  every carrier would then be 4 % low.
- After a failed or dropped send recover the adapter, then call `quiet`.
  It clocks one dark byte, because the line may rest at the last bit sent.
  Linux has no such step.

On this phone the serial engine at `198c000` runs mode 0 at 5 MHz. The core
node selects supply type 2, which the driver leaves alone, so no regulator
is switched here. Types 0 (regulator) and 3 (GPIO) belong to the caller.

Left out: the UART and PWM forms of the converter, which have no sender in
the sources, the character device and its ioctls.

## Verification

| [T1 properties](tests/blaster.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Mark start, cycles and duty over random patterns | NEC key through a receiver, limits, interrupted bursts, GENI audit and removal | Carrier fit, bit runs, image bounds |

Six tests and three Kani harnesses. The receiver model measures light over
time and shares no arithmetic with the encoder. The audit test sends a
burst through the GENI controller and removes it at each of 295 register
accesses. The WASI demo sends and decodes an NEC key. The encoder
benchmark is compiled but not timed here. Debug x86-64 futures over an
empty bus are Send and take 184 to 200 bytes.
