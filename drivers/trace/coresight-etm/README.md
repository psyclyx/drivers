# halos-coresight-etm

Arm ETMv4 and ETE instruction trace sources. The host chooses the permitted
non-secure EL0/EL1 scope, buffers, trace path and processor. Each instance
uses a CoreSight register page (`Memory`) or CPU-local trace registers
(`System`). Use the same pinned, authorized CPU for control and trace
synchronization. The host owns OS context locks, access permissions, clock
and power votes. See [the lifecycle](src/lib.rs).

- Reserve each ATB ID in the fabric's `coresight::Ids`. Start the sink
  and enable the link route before calling `start`. ETE sources exposing
  no programmable ID use `None` for local capture.
- `Config::new` selects a scope. `Config::exynos` adds the auxiliary and
  configuration words, context tags and physical timestamp clock from
  the Exynos driver. It requires host approval for both context fields.
  Both configurations explicitly exclude all implemented secure levels
  and non-secure EL2. Enable the optional power request only on MMIO
  integrations that implement it.
- Supply a table of include/exclude ranges or start/stop points, including
  optional masked context and VMID selectors. Use hardware-implemented
  comparator widths and untagged instruction addresses. The driver verifies
  scope, qualifiers and values while disabled. Configuration rejects
  unsupported options before programming. The host sets policy for
  implementation-dependent event encodings and stall behavior.
- The optional timestamp interval reserves the next available counter
  and selector. Caller tables start at counter 0 and selector 2.
  `suspend` saves live values, start/stop state, sequencer position and
  single-shot status. Static settings are replayed on `resume`.
- `stop` disables tracing, synchronizes, drains the source, restores power
  and filtering, then releases ownership. Retry it on cancellation or
  failure while the host still controls the component. Release the link
  and sink after source shutdown. When the component disappears, reset
  its power domain before reusing resources.

## Verification

| [T1 properties](tests/properties.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Architecture fields and start masks | Programming faults and trace control | Register selection and address ranges |

The model tests logical instruction selection, timing counters and register
behavior with synthetic events. It does not compress instruction packets.
Tests include both access modes, injected partial writes, cancelled futures,
traps, power loss, contended claims and a funnel. The GKI cross-check
covered 1,024 register encodings, 48 scope masks, 384 address pairs and
3,145,728 start/stop masks. Clang independently assembled 50 named registers.

## References

- [Android common ETM core](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/hwtracing/coresight/coresight-etm4x-core.c),
  [registers](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/hwtracing/coresight/coresight-etm4x.h)
- [LineageOS ETMv4](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-etm4x.c)
  and [optional event controls](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-etm4x-sysfs.c)
- [LineageOS Exynos ETM](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/exynos-coresight-etm-zuma.c)

Run `scripts/check.sh -p coresight-etm` and the model's
`coresight_etm_wasm_demo` example.
