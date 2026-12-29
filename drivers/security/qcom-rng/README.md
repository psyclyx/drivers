# halos-qcom-rng

MSM random source from
[msm_rng.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/char/hw_random/msm_rng.c).
The caller owns clock and interconnect votes and the kernel RNG
interface. Choose the restricted mode on implementations with
`qcom,no-qrng-config`. It accesses only the status and FIFO registers.
On full mappings the controller initializes a disabled source and
restores the old settings on stop.

`try_read` drains up to sixteen words. `read` can return a short
whole-word count if the deadline expires after progress. `fill` waits
for all requested bytes and consumes a whole final word even for a
partial tail. One bound covers the whole operation. Discard the output
after cancellation or error.

T1 checks field masks and arbitrary byte lengths. T2 covers a scripted
FIFO, removal, register ordering, failed setup, restricted reads and
WASI. T3 verifies masks and word alignment. On x86-64 debug, read
and fill futures are both 320 bytes. The empty probe benchmark is
compile-only. The model supplies deterministic words. It provides no
entropy and cannot establish the physical source's quality.
