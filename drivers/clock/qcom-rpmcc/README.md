# halos-qcom-rpmcc

## Scope

Qualcomm Holi RPM clock controller. All 33 bindings from
[clk-smd-rpm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/clk-smd-rpm.c)
with the sparse numeric ABI from
[qcom,rpmcc.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/include/dt-bindings/clock/qcom%2Crpmcc.h).
Includes branch, rate, clock buffer and frequency logging requests.

## Layout

`clocks` translates bindings into resource, key and paired votes.
`ctrl` implements `clock::Provider` over `rpm::Rpm`. Give it sole ownership of
the 17 clock resources on one endpoint and use `clock::Manager` for
multiple users. Use `start` for the BIMC bootstrap, scaling enable and
optional clock handoff. Install consumers, then `sync` to drop boot
levels. The four active keepalives can be selected independently of
handoff. Rates round up to kHz. The normal peer votes in both contexts.
The active peer can raise the active level without affecting sleep.

## Verification

| [T1 properties](tests/clocks.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Rate conversion | Shared RPM votes over GLINK | Binding indices and rate bounds |

Eight tests cover the binding space, handoff, shared requests,
rounding, partial failure and recovery, and 601 removal points over
GLINK with IPCC. Debug x86-64 futures over the model measure 352 bytes
for start and restore, 264 for set, 296 for sync and 272 for stop.
Also includes Kani proofs, a WASI demo and a Criterion benchmark.

## Known gaps

After a failed or cancelled request, recover the RPM channel before
calling `restore` to reapply committed levels. The platform handles
suspend flushing and consumers that must remain clocked at shutdown.
No physical validation.
