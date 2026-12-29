# halos-qcom-dsprm

Compute DSP resource management, audio DSP wake holds and SMEM
power residency. The Linux sources are
[cdsprm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/cdsprm.c),
[cdsprm_cxlimit.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/include/linux/soc/qcom/cdsprm_cxlimit.h),
[adsp_vote_qmi.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/adsp_vote_qmi.c),
[adsp_lpm_voting_v01.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/adsp_lpm_voting_v01.c) and
[sysmon_subsystem_stats.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/sysmon_subsystem_stats.c).

## Ownership and behavior

The host binds the CDSPRM channel on GLINK. Supply a `Profile` for
settings to restore after the version announcement and a `Resources`
adapter for latency, L3 and NPU corner constraints. The host selects
the CPU group, clock devices and power policy. Use `Controller::start`
and `execute`, or drive `open`, `begin` and `step` from a dispatcher.
Run the dispatcher on incoming data and when the shared architectural
counter reaches `deadline`. The driver clamps internal polling to active
latency deadlines. It rejects expired and excessive hold intervals.

Version one carries priority, corner, NPU and camera activity, and
thermal levels for CDSP and HVX. Version two adds VTCM partitioning
and partition tests. A table has up to 16 dense partition identifiers
and 32 distinct application identifiers. The host supplies sizes,
flags and assignments. Provide GLINK transmit staging when a 276-byte
VTCM command exceeds one link fragment. The protocol has no transaction
ID. Keep one controller per channel, with a single aggregate NPU
activity vote. The firmware acknowledges rising and off transitions
for the NPU corner, activity enable and partition operations. Host
limit responses have priority over new commands. A cancelled or
timed-out wait resumes through `finish`. Preserve the transport and
host provider until a clean stop or recovery via `reset`. A boot identity
change fails the channel before a stale limit acknowledgement can be
sent. Reset clears the old host constraints. Reopen to negotiate the
firmware version and restore only acknowledged settings.

ADSP holds are independent. Bind the PGS service on QRTR and use
`Votes::adjust` for each acquire and release. Only the first acquire
and last release change the remote vote. A rejection preserves the
previous count. `adjust` verifies the transport boot even for a purely
local count change. Callers using `begin` directly must guard the
transport lifetime separately. After a service reset, reset the vote tracker and
reacquire active client votes. For residency pass the remote
partition's SMEM item 634 to `stats::read`. It scans complete feature
blocks and checks two observations for equality.

## SM8850

The board has the same channel, the same quality of service limits (70 us
for 20 ms at most) and no power corner coordination, so `Config` covers
it. Its driver adds one setting, `Command::Kill`. It allows the resource
manager on the DSP to end processes and needs firmware version three. The
board leaves it off. The DCVS client dump of version five is a debug
aid and left out. The reference is `drivers/soc/qcom/cdsprm.c` in the
[SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850).

## Verification

[T1 properties](tests/power.rs) cover timestamp and message parsing.
[T2 model tests](tests/) cover resource votes and statistics.
[T3 Kani proofs](src/proofs.rs) cover counter widths and feature extents.

| Component | Coverage |
| --- | --- |
| Compute | Modelled negotiation, retained settings, timing, command failure and cancellation. Surprise removal on 22 endpoint accesses and 67 GLINK, SMEM and IPCC register accesses. |
| ADSP | Modelled count transitions, delayed data, stale replies and explicit rejection. A removal sweep covers 66 QRTR over GLINK register accesses. |
| SMEM | Byte vectors, malformed lengths and stable reads through the SMEM driver. Removal at ten register accesses. |
| Invariants | Six Kani harnesses for hold intervals, vote counts, feature extents, corner acknowledgements, thermal levels and partition identifiers. |

24 tests include property checks and DMA synchronization audits.
With `NopHal`, host DMA and a packet queue on x86-64, the future sizes
in bytes are 280 for compute startup, 320 for execution, 240 for
continuation, 368 for vote adjustment, 328 for vote completion and 408
for a power read. The [WASI example](model/examples/qcom_dsprm_wasm_demo.rs)
exercises both endpoints. Criterion targets cover frame construction,
a thermal change and power feature parsing. Timings were not measured.

The firmware model accepts synthetic profiles. No physical DSP or
clock provider was used. Residency values remain in firmware units.
This driver delegates host power management and partition policy to
the caller.
