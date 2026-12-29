# halos-qcom-qce

Qualcomm QCE v5.3 to 6.x engines, following
[qce50.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/crypto/msm/qce50.c),
[qcryptohw_50.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/crypto/msm/qcryptohw_50.h)
and the CCM formatting in
[qcrypto.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/crypto/msm/qcrypto.c).
The caller chooses the authorized engine and pair. Shared cores use
BAM command descriptors with matching LOCK and UNLOCK. Direct
programming requires exclusive hardware ownership.

## Operations

- AES ECB, CBC, CTR, XTS, CMAC and CCM, DES and triple DES ECB/CBC
- SHA-1 and SHA-256, HMAC and intermediate hash state
- Encrypt-then-MAC with detached tags and CCM with appended tags
- KASUMI and SNOW 3G packet ciphering and integrity

Input keys are borrowed. A pipe key selects material provisioned by
firmware. The separate hardware key port is opt-in. Enforce algorithm,
key and tag-strength policy outside this hardware interface.

## Integration

Use [qcom-ce-power](../qcom-ce-power) with the host profile to acquire
the clocks and data path before register access. A source shared with
the core or bus can use the same clock ID. Keep this vote through
cancelled or delayed DMA completion until the pair is quiescent.

Use [halos-qcom-bam](../../dma/qcom-bam) or an equivalent paired
`dma::bam::Engine`. Select consumer 2n, producer 2n+1, and lock group n.
Reserve a private workspace sized with `wire::workspace` and descriptor
scratch from `Job::requirements`. Each submission accepts a synchronized
scatter list, split at 32 KiB minus one burst. An in-place transfer
must preserve logical byte offsets. Payload memory must stay disjoint
from the DMA rings and private workspace.

The API serializes transfers per pair. Poll again after a timeout, or stop
the pair. Keep all DMA mappings live until the engine has returned them.
Reset the core and pair before reuse if the controller enters
`NeedsReset`. Synchronize and erase private output on authentication
failure. The controller scrubs its workspace after completion or stop.
Never trace production traffic.

## SM8850

Use `Config::SM8850` for `qcom,qcedev@1de0000` (pair 2, version 6). It
follows `crypto-qti/qce50.c` of `securemsm-kernel` in the
[SM8850 modules](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850-modules).
Command elements carry 18 address bits, the core gates its own clocks
from version 5.9, and each request selects slot 0 of the pipe key table.
The clocks belong to the firmware, so `qcom-ce-power` is only needed for
the interconnect vote.

Known gaps: the content protection pipes and their key slots, the
status registers 3 to 6 that explain key table errors, and the first
SM8850 silicon (`TCSR_SOC_HW_VERSION` 0xa01b0100), whose descriptor FIFO
needs padded lists. Do not use the driver on that revision.

## Verification

T1 checks [RFC 3610 packet vector 1](https://www.rfc-editor.org/rfc/rfc3610#section-8)
block formatting, geometry, truncation and scatter bounds. T2 exercises
direct and command modes with the BAM model, including the QCE 5.3.0
CCM status workaround, errors, timeout, cancellation, in-place DMA and
removal at each of 104 and 124 register accesses. A separate test checks
the CE power claim at every BAM and QCE access through an interrupted
completion, retry and stop. T3 covers configuration
and workspace arithmetic. A WASI example drives both crates. In x86-64
debug builds start, complete, execute and stop futures occupy 568, 240,
408 and 584 bytes. The formatting benchmark is compile-only.

The model checks programming, scheduling and result transport using
scripted cryptographic outputs. It cannot validate the hardware cipher,
tag integrity or timing. The driver provides no software fallback,
key provisioning service, userspace ABI or policy for legacy algorithms.
