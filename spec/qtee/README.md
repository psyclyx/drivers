# halos-qtee

## Scope

Qualcomm TEE object transport headers, four argument classes, kernel
memory-map records, callback results, asynchronous release lists and
feature version fields. The application module provides the kernel
command geometry, service result and listener handoff shared with
[QSEECom](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/misc/qseecom.c). The [downstream transport](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/smcinvoke.c)
defines the server and object namespaces. The [upstream message
definitions](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/tee/qcomtee/qcomtee_msg.h),
[callback implementation](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/tee/qcomtee/core.c)
and [asynchronous record reader](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/tee/qcomtee/async.c)
provide the shared object format.

## Layout and ownership

`Message::plan` reserves aligned payloads for at most 15 input buffers,
output buffers, input references and output references each. The
controller writes `words()` and the actual input data into registered
memory. `Message::read` accepts a byte slice or `hw::bytes::DmaBytes`
and snapshots only metadata. The caller retains the private original
request and checks the answer with `read_reply`. This verifies the
operation, target, counts, input references and every original buffer
offset before allowing shorter output lengths.

`Releases` walks the unused outbound tail after a callback or from byte
zero after final completion. Its object identifiers require live handle
checks in the driver. The codec allocates no storage and grants no access.

`app::Layout` checks the 64-byte boundary between contiguous request and
response areas. Applications may use the Linux kernel's padded wire
lengths or exact lengths. `app::Response` distinguishes absent
applications, service rejection, listener requests and object callbacks.
`app::Width` checks the exclusive end of the physical allocation against
the applicable OS or client ABI.

## Verification

Twenty-one native tests cover direct and callback vectors, signed results,
all 60 argument slots, truncation and growth, shared DMA reads, reserved
bits, asynchronous records and application command layouts. Property tests generate aligned layouts
and malformed input. Eight Kani proofs cover namespace, count, index,
payload and release bounds, application buffers and reply roles. Scoped Miri ran with four property cases.

## Limits

The parser expects the aligned canonical request layout and major
version 1 release records. Service payloads, credentials, page mapping,
cache management and continuation sequencing belong to clients.
