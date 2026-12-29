# halos-arm-sysreg

Processor-local register access for the Arm [timer](../../drivers/timer/arm-timer/),
[PMU](../../drivers/perf/arm-pmu/), [RAS](../../drivers/edac/arm-ras/)
and trace drivers. Encodings follow Linux `arch/arm64/include/asm/sysreg.h`
and processor identification follows `cputype.h`.

## Integration

The host implements `Access` for one CPU, runs the sequence on that CPU
and translates traps or an unavailable bank to a transport error. A read
of all ones may be a valid counter or syndrome. Use `Register::s2` or
`s3` to validate the fields before mapping a requested register to the
host's instruction sequence.

Use `ErrorSync` for error record collection and `TraceSync` for local
trace completion. The host handles any required repetition of the
synchronization instruction on the selected CPU. The `trace` module
shares filter fields between trace sources and sinks.

## Verification

[T1 encoding tests](tests/encoding.rs) and [two T3 proofs](src/proofs.rs)
check register fields and filter encoding. The [model](model/) supplies
a register transport for the consuming drivers. Actual privilege levels,
CPU placement and trap handling remain platform responsibilities.
