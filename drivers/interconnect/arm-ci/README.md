# halos-arm-ci

Arm CI-700 node identities shared between the mesh PMU and Booker
error records. Decodes the fields in `arm_cmn_init_node_info` in
[arm-cmn.c](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/perf/arm-cmn.c) including combined nodes, the
error summary classes in `bookerci.c`, and aligned 32-bit firmware
addresses. The caller supplies the aperture and the access method.

T1 runs every node class and property tests for raw identities and
addresses. T3 proves the identity and address bounds. Access ordering,
device removal and MMIO models live in the two drivers. No waits or
control futures. No routing policy or complete system topology here.
