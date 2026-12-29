# halos-coresight-trace-noc

Trace NoCs of newer Qualcomm processors. Each merges the trace of
several sources into one stream, like a funnel but with one enable bit
for all inputs. The reference is
`drivers/hwtracing/coresight/coresight-trace-noc.c` in the
[SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850).

The SM8850 has eight. Seven, for the audio, SoC control, video, computer
vision, display, GPU and memory subsystems, are `qcom,interconnect-trace-noc`
and only pass trace on: `Variant::Interconnect`. The one at 0x111b8000 joins
them, has `qcom,trace-noc-v2` and adds packets of its own:
`Variant::Aggregator` with `Layout::V2`.

## Integration

1. Map the registers and create a `Controller` with the mask of the ports in
   `in-ports`. The identity is in the device tree, `identify` checks it.
2. Reserve a trace ID for the aggregator from the pool of
   [halos-coresight](../coresight/) while it is in use.
3. Call `acquire` with the input port when a path through the link is enabled,
   after the sink, and `release` once its source has stopped.
4. Before closing the aggregator, `flush` it and look at `flushed`.
5. Call `recover` after power loss or a failed access.

The driver reads back only the control register, because Linux reads no other.

## Verification

| Tier | Evidence |
| --- | --- |
| T1 | Any sequence of users leaves the link open exactly while there are some |
| T2 | Seven tests in all: both variants, both field layouts, flush and frequency requests, identity, stuck register, power loss, loss of the component at each of 21 accesses, fence audit |
| T3 | Two Kani harnesses for the control register: other bits survive, no request is repeated, fields are distinct |

Every operation is synchronous. The WASI demo opens the aggregator for two
sources. Benchmarks compile only. Nothing ran on hardware.

## Known gaps

The vendor code does not say how soon after a request the flush status
drops, or whether request bits clear themselves. The driver therefore does not wait
for a flush and never writes a request back that it read.
There is no claim against an external debugger, as in Linux.
