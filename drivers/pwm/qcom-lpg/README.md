# pure-qcom-lpg

Fixed PWM and hardware LUT support from
[pwm-qti-lpg.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/pwm/pwm-qti-lpg.c).
The provider owns one bank of up to eight channels. Supply channel
pages in physical order, LUT origins, an optional LUT page, and the
synchronization mask. The bank gates inherited enables at startup.
The driver selects the closest period across 192 tuples using whole-cycle
arithmetic. It favors nine-bit resolution on ties.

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
bench is compile-only. The scope is six- and nine-bit PWM and PM6150L
hardware pattern RAM. SDAM pattern firmware, high-resolution PWM,
pin muxing and physical waveform measurements are outside this driver.
