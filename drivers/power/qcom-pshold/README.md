# halos-qcom-pshold

Qualcomm reset and shutdown over PS_HOLD, IMEM and SPMI. The caller
supplies separate mappings for PS_HOLD and the retained reason word,
the PON pages, per-input routing, storage and the power policy. The
first PMIC owns the primary route. Secondary devices may use distinct
PS_HOLD and RESIN overrides.

| Reference | Behavior |
| --- | --- |
| [msm-poweroff.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/power/reset/msm-poweroff.c) | warm and hard restart, shutdown, retained IMEM reason, SCM then direct deassertion |
| [qpnp-power-on.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/misc/qpnp-power-on.c) | Gen2/Gen3 control locations, enable sequencing, secondary PMIC actions, persistent spare layout, Gen2 boot causes, power triggers and watchdog routing |
| [qcom_scm-smc.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/firmware/qcom_scm-smc.c) | atomic deassert call with one zero argument |

Reserve all routes during `start`, which snapshots the prior settings.
Use `Request::reboot` to account for reason retention or supply the
transition explicitly. `prepare` verifies all modified fields without
issuing the reset. After a bus interruption recover the adapter and
repeat the same request or call `cancel`. Retry a failed rollback
before allowing another user to take the page.

`issue` starts the terminal operation. Firmware errors are reported
through diagnostics before using the direct register, except when
the conduit is gone. An ambiguous issue is never retried. Success
means the write was submitted. Call `wait` to allow time for power
loss and hand off to an alternate mechanism if execution continues.
The driver never enters a debug or download mode.

## Verification

[T1 properties](tests/prop.rs) cover reset selection.
[T2 model tests](tests/) cover PMIC and SCM handoff.
[T3 Kani proofs](src/proofs.rs) cover reason words and warm reset.

| Component | Verification |
| --- | --- |
| IMEM words, power selection and SCM arguments | Kani, byte reference and randomized route/record round trips |
| PMIC, storage and rollback | lost writes, failed acknowledgements, cancellation during settling and rollback, Gen3 secondary, external SDAM and protected neighboring bits |
| Complete path | actual SPMI arbiter and SCM drivers over models, fence and sync audits and a shared removal sweep over 169 accesses |
| Nonterminal path | prepare and cancel WASI demo |

Send futures with a single PMIC, NopHal, the v5 SPMI adapter over
ZeroMmio, spare byte and scripted SCM on x86-64 are 752 bytes for
start, 984 for prepare or cancel, 208 for issue and 112 for wait.
Benchmark builds only. No timings or hardware runs.

The kernel owns boot policy, command parsing, handoff to another
reset provider and orderly quiescence. No legacy Gen1 PMIC sequencing.
The model observes an issued command and cannot prove actual power loss.

SM8850 has no PS_HOLD register. It resets through PSCI, and
[qcom-reboot-reason.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/power/reset/qcom-reboot-reason.c)
writes the reason to bits 1 to 7 of byte 0x48 in `sdam@7100`. The codes of
`Reason::stored` are the same there. The controller does not fit that phone.
Use `restart` of [qpnp](../../platform/qpnp), which has the vendor codes too,
and [psci](../psci).
