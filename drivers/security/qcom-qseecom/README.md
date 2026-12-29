# halos-qcom-qseecom

## Scope

Kernel client for the Qualcomm QSEE application and listener services.
It probes the OS and allowlist features, acquires applications by name,
submits authorized commands, services listener requests, and shuts down
owned applications after the last close. SMCINVOKE can hand a listener
transaction to the same controller.

The [vendor driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/misc/qseecom.c)
defines the application, listener and reentrant paths. The
[kernel interface](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/misc/qseecom_kernel.h),
[service identifiers](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/include/soc/qcom/qseecom_scm.h)
and [upstream SCM implementation](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/firmware/qcom/qcom_scm.c)
define buffer alignment, argument kinds and result registers.

## Layout and authority

- `qtee::app` checks name length, command and response spans, OS address
  width, grant-table support, result roles and listener contexts.
- Each `Application` holds a trusted kernel `Profile`. Its methods define
  the leading little-endian opcode and exact unpadded lengths. `send`
  supplies that opcode and copies the payload. Both buffers occupy one
  contiguous allocation with 64-byte alignment. Select `Format::Padded`
  for the vendor kernel convention. `Format::Exact` reports the caller's
  exact lengths and preserves the aligned start of the response.
- `Ownership::Resident` borrows a preloaded application.
  `Ownership::Managed` closes an existing application the kernel owns.
  `Ownership::Authenticate` borrows an existing instance or requests normal
  firmware authentication of one caller-approved signed descriptor after
  a confirmed lookup miss. Before exposing a newly authenticated handle
  the controller verifies the name and returned ID with a second lookup.
- The kernel owns profile selection, payload checks, authorization and
  every signed package. Keep each approved package immutable, physically
  contiguous and published for the lifetime of its profile. The image
  length includes the metadata prefix. The driver never parses, assembles
  or supplies a signed application. Firmware owns authentication.
- `Handle` is local to one controller. Each successful open takes a
  reference. Copying the handle leaves that count unchanged. Reuse the
  original slot array across clean restarts for stale-generation checks.

## Integrating

1. Enable the secure monitor and any required power, clock and bandwidth
   votes. The secure profile in [qcom-ce-power](../qcom-ce-power)
   combines aliased gates. Its scaled profile adds fabric bandwidth
   and delayed idle release. Hold the claim through blocked calls
   and listener continuations. Supply a registered physical workspace
   such as a QTEE bridge lease. Reserve the largest command pair or 64-byte name, whichever
   is larger, two 64-byte cache lines for grant tables and a separate
   aligned region for each `Server`. Only empty grant tables are used by
   the ordinary kernel command and listener ABI. The driver clears all
   32 table bytes before every extended call.
2. Construct `Controller` with caller-owned tables and `Config::kernel`.
   Choose a maximum listener round count, busy deadline and poll interval.
   Call `start` to query features 10 and 15. Firmware with grant-table
   support always gets the extended ABI. `require_tables` rejects older
   firmware. With authorized listeners, the default configuration queries
   the session registration service. The caller can fix the listener ABI
   when firmware discovery is unavailable.
3. Register the required listeners, then `open` an approved name and
   `send` its commands. On `Event::Response`, copy the result using
   `response` before starting the next operation. Inspect each terminal
   event for rejection and validate the application-specific reply.
4. On `Event::Listener`, copy the full registered buffer using `listener`.
   Validate it in the authorized kernel worker. Use `answer` to return
   data or reject with `None`. An unknown listener can only be rejected.
   On `Event::Blocked`, resume after the listener's previous owner
   releases it. The legacy protocol uses the application ID, while the
   session protocol preserves the returned context. Route a real object
   service handoff to `from_object` and return `Event::Object` to that
   client's `listener_done`.
5. Balance opens with `close`, then `deregister` listeners and `stop`.
   Keep the workspace and votes live until the last acknowledgement.

Serialize all firmware operations. A pre-acceptance monitor or QSEE busy
rejection is retried within the configured deadline. Timeout after only
busy rejections leaves the operation `Prepared`. Resume with `drive`.
Cancellation is limited to requests that have no outstanding firmware
continuation. A dropped monitor future or a transport failure leaves
`Pending`. Use `resolve` only with the original result or trusted evidence
of non-delivery. Invalid identity, malformed replies and exhausted
handoff budgets quarantine the controller. Use `after_reset` only after a
confirmed secure-domain reset and revocation of all registrations.

## Verification

| Tier | Evidence |
| --- | --- |
| T1 | 26 native tests including signed descriptor approval and rejection, identity checks, malformed service replies, busy and lost acknowledgements, property checks, clock ownership across listener handoffs and a WASI listener exchange |
| T2 | Production bridge, SCM, SMCCC and SMCINVOKE integration with an object callback after listener handoff, seven-argument application send, DMA and fence audits and removal at all 46 monitor accesses |
| T3 | Six Kani harnesses for descriptor and listener disjointness, grant table arguments, stale handles, reference overflow and application identity. Scoped Miri uses four property cases |

Debug x86-64 futures over the service model are Send. Measured sizes
are 560 bytes for start, 592 for open, 584 for send, 576 for answer,
568 for close and 528 for drive. Criterion compiles the command layout
and response parsing benchmarks. No timing measurements were taken.

## Known gaps

The caller provides a running secure OS, any common libraries and the
protected application memory region. Each controller serializes one
operation and its continuations. Service-specific data, user interfaces,
shared file descriptors and extra scatter/gather grants are outside this
kernel client. Simulated image authorization tests check descriptors
and returned identity. Device validation is required for authentication,
cache attributes and application behavior.
