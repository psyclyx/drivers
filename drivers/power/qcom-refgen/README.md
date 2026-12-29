# halos-qcom-refgen

Reference regulator for the split bandgap and bias layout and the
Kona power control bit. [Linux refgen.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/regulator/refgen.c)
supplies the masks and power order. Each write is verified before
proceeding. Only owned bits are changed, including during handoff.
Keep the mapping exclusive during each read-modify-write and supply
the aggregate demand via `set_enabled` or `regulator::Level`.

T1 properties and T3 Kani cover both enable encodings. T2 simulates
a partial write lock, boot restoration, shared bits and register order.
The audit sweeps removal on the split sequence. Both layouts use
synchronous register operations. The ready future for `Level` is 32
bytes on x86-64 debug. The WASI example restores a firmware snapshot.
No physical measurements, settling delays or benchmark numbers.
