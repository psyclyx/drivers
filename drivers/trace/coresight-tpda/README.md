# halos-coresight-tpda

Trace, Profiling and Diagnostics Aggregator for up to 32 monitor
inputs. The [LineageOS TPDA driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-tpda.c)
defines the ID, authorization test, port formats and the order of
shared control, input activation and synchronization.

Allocate one trace ID for the output. Connect each populated input with
its basic count, tenure count, discrete single-bit and continuous
multi-bit widths. An unspecified counter or single-bit width preserves
the hardware setting. CMB defaults to 8 bits. Serialize operations.
Start the downstream path, claim the aggregator, acquire a reference
for each input and then start the corresponding monitors. Stop them
in reverse order. `flush` submits a per-port or global request and
`flush_status` returns the raw progress and error words. The integration
defines when a flush completes. Suspend saves the counts and releases
the hardware. Resume restores every open port and its shared settings.

`Part::Second` is the aggregator of the SM8850 (peripheral ID 0xf0f00). It
has no authorization test, claim tags or basic and tenure count sizes, and
discrete data is either 32 or 64 bits wide. `Config::check` refuses settings
it lacks. The reference is `drivers/hwtracing/coresight/coresight-tpda.c` in the
[SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850).

Ten tests cover T1 field packing and T2 shared inputs, loss of power,
denied access, an occupied input, incomplete configuration, flushes and
removal audits of 179 accesses, 149 for the second part. The tests passed under Miri before the SM8850 additions.
Five T3 Kani harnesses check control, element widths, authorization
and the parts. Compiling the Linux programming
functions and comparing their output matched 20,736 input combinations
and 56,832 shared control words. The WASI example delivers one 64-bit
CMB value after a second path closes. The model checks logical element
widths and trace IDs. It does not encode the physical trace stream.
No control futures. The benchmark compiles without running.

## Known gaps

The legacy timestamp mode of the second part (`qcom,legacy-timestamp-en`) is
left out. The phone's device tree does not ask for it.
