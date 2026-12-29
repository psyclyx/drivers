# halos-smccc

Arm Secure Monitor Call Calling Convention v1.0 and v1.1. The call
fields match `ARM_SMCCC_CALL_VAL` in Linux `include/linux/arm-smccc.h`.
The shared interface is used by [PSCI](../../drivers/power/psci/),
[Qualcomm SCM](../../drivers/security/qcom-scm/),
[Trusty](../../drivers/security/trusty-smc/) and the Exynos monitor
clients.

## Integration

Implement `Monitor` using the platform's SMC or HVC conduit. Return all
eight registers, including the state needed to continue a call. Keep
firmware status in the register frame and use a transport error for a
trap or an unavailable conduit. The host owns exception level, CPU
affinity and access to the conduit.

Query `version` on a working conduit before requesting architectural
features. Use `psci` for power-state arguments and `exynos` for the
Samsung register and media formats. Keep the selected service serialized
through retries and continuation handling. Retain every address supplied
to a firmware service until that service releases it.

## Verification

[T1 tests](tests/) exercise discovery, PSCI, protected register fields
and media handoff. The [model](model/) provides monitor endpoints for
T2 integration in the drivers. [Seven T3 proofs](src/proofs.rs) cover
function encoding, narrow calls, idle states and media ownership.
