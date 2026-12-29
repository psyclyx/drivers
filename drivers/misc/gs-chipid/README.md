# halos-gs-chipid

Tensor CHIPID reader derived from [gs-chipid.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/gs-chipid.c).
GS101, GS201, Zuma and Zuma Pro use distinct revision layouts and
calibration lengths. The product word selects the layout. A caller can
also request an exact product match, pass a restricted aperture or read
individual cells through `nvmem`.

Public identity includes the product, revision, package and DVFS version.
The unique ID, lot code, binary calibration record and AP tuning bytes
require separate requests. The caller controls the lifetime of those
bytes and access to the mapping. The raw record has the byte order of
the Linux hex dump before text formatting. Reserved fab codes have no
printable lot code. The driver has no write or fuse programming path.

T1 exercises lot conversion and aperture arithmetic. T2 covers all four
products, restricted mappings, cell reads, the WASI example, register
audit and removal at 126 access points under the model and Miri. T3
proves product masks, readable ranges and the lot alphabet. Direct
reads are synchronous. The NVMEM read future takes 32 bytes on x86-64
in debug. The benchmark compiles with the test targets. No physical
fuses were read.
