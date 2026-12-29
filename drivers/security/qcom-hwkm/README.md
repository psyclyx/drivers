# halos-qcom-hwkm

Storage subset of the Qualcomm hardware key manager, following
[hwkm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/hwkm.c)
and [crypto-qti-hwkm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/crypto-qti-hwkm.c).
Uses the host profile from [halos-qcom-ice](../../storage/qcom-ice).
The caller supplies the master, storage slave and ICE windows. One master
serializes transport broadcasts. Keep clocks and power on until commands
are drained. Reserve logical slots for the duration of all dependent I/O.

The driver imports a wrapped storage key and derives either a managed
XTS pair or the separately authorized software child. Managed data keys
cannot be read through this API. Host ownership grants only the advertised
pairs and the service slots, and assumes an exclusive bank. Firmware
ownership skips the grants. Use synthetic data for all tracing. Erase
caller-owned inputs and outputs after use.

The controller implements `qcom_ice::keys::Manager`. Pass the same host
profile to `Controller::new` and the storage host. `update_ice` on the
legacy [QUniPro list](../../storage/ufs) or [CQHCI queue](../../storage/sdhci)
accepts `Wrapped::parse` results through this interface. It blocks changes
with active I/O and checks acknowledged slot sizes on submission. The
UFS and eMMC WASI examples use the live HWKM command model.

After cancellation, drain a submitted command before issuing another.
Call `stop` after a failed start. Use `recover` or `stop` to invalidate an
interrupted replacement and clear staging slots. If a port never completes,
reset the affected hardware, call `after_reset`, then reinitialize and
reprovision before issuing storage I/O.

## Verification

T1 covers command layout, key formats, grants and host bindings.
T2 checks the two FIFOs, W1C, stale results, boot errors, backpressure,
aborts at all five provisioning and seven derivation steps, eviction,
power loss and a removal sweep over 536 register accesses. A WASI
example discovers the host profile from the ICE model. T3 checks
header round trips, pair bounds and permissions. At x86-64 debug
settings, the start and stop futures use 1008 bytes, program uses 1104
and software derivation uses 1120. The header benchmark is compile-only.

The model validates the commands and tracks occupied slots using a
scripted software result. It does no cryptography. Hardware timing,
firmware permissions and cryptographic interoperability need device
testing.
