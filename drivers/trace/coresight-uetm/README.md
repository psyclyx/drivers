# halos-coresight-uetm

Micro-architecture trace monitors (UETM) of the SM8850. Each CPU core,
the shared part of each cluster and its matrix unit have one, twelve in all. The
reference is `drivers/hwtracing/coresight/coresight-uetm.c` in the
[SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850).

The power firmware owns the monitors. It says where their registers are,
takes a written configuration over and starts and stops the trace.
`Firmware` is the port to it, the vendor protocol of SCMI with the algorithm
in `wire::ALGORITHM`. The trait is in [halos-scmi](../../../spec/scmi/), and
[qcom-cpucp](../../platform/qcom-cpucp/) provides it with
`Vendor::port(hal, Algorithm(wire::ALGORITHM))`. Its `tests/uetm.rs` runs this
driver over that channel.

## Integration

1. Call `find` for each node with its `cluster` and `core`, map the window it returns
   and create a `Controller`. A core record must also have the type
   of a core. Linux compares only the numbers.
2. Reserve a trace ID, enable the links and the sink, and keep the CPU or
   cluster powered.
3. `load` writes the image from a `Program`. Its fields are opaque and come
   from the vendor's trace tools.
4. Admit the trace ID with [qcom-qdss](../qcom-qdss/), then `start`.
5. After `stop` drain the sink, withdraw the trace ID and release it.

A start that failed or was dropped may have run, so the monitor counts as
running until a stop succeeds. Linux ignores a failed stop. The registers are only written, like in Linux,
so a lost device shows up as an error of the firmware and not before.

## Verification

| Tier | Evidence |
| --- | --- |
| T1 | Any record decodes and encodes to the same bytes |
| T2 | Eight tests in all, with a model of the monitors and their firmware: all twelve nodes, bad records, register order of the three kinds, refused, lost and dropped requests, 52 register writes with fence audit, loss of the firmware at every call |
| T3 | Two Kani harnesses for register bounds and the match of records to nodes |

Send futures take 208 bytes to find a monitor, 136 to start and 128 to stop.
The WASI demo runs the monitor of one core. Benchmarks compile only.
Nothing ran on hardware.
