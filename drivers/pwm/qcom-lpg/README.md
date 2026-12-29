# halos-qcom-lpg

Fixed PWM and hardware LUT support from
[pwm-qti-lpg.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/pwm/pwm-qti-lpg.c).
The provider owns one bank of up to eight channels. Supply channel
pages in physical order, LUT origins, an optional LUT page, and the
synchronization mask. The bank gates inherited enables at startup.
The driver selects the closest period across 192 tuples using whole-cycle
arithmetic. It favors nine-bit resolution on ties.

The high-resolution channels of PMK8850 and the SDAM patterns of PMH0101
follow `drivers/leds/rgb/leds-qcom-lpg.c` of the SM8850 vendor kernel.
They are part of this crate because the channel page is the same. `start`
reads the subtype and picks the clock layout: 8 to 15 bits and a fourth
source for high resolution. With `Memory::Sdam` the PMIC firmware plays up
to 122 entries of eight bits on the first three channels. It only runs
forward, on a 1 ms carrier, in steps of 7.8 ms that all live patterns
share. Channels start one after the other, so an RGB pattern can be some
register writes out of phase.

Set fixed duty cycles or pass a borrowed pattern using `pwm::Pwm`.
Keeping the clock unchanged lets the PWM shadow latch update a fixed
duty without disconnecting the output. Live patterns can share slots
with identical encoded values. A conflicting update fails before gating
or writing any channel. Releasing all users makes the slots available
again. When a ramp starts, running group peers restart in phase.

T1 compares the divider search to exhaustive enumeration and checks
pattern bounds. T2 covers register sequencing, latch behavior, shared
memory, simulated fades, interrupted writes and removal through the
SPMI arbiter. T3 checks register fields and LUT duty limits. There is
a WASI waveform example. x86-64 debug futures over the arbiter measure
848 bytes for start, 1024 for apply and 816 for stop. The clock search
bench is compile-only. The OnePlus 15 banks are model-only: nothing ran
on the phone. Pin muxing, the DTEST lines, single-SDAM patterns through a
PBS client and physical waveform measurements are outside this driver.
