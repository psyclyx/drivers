# halos-qcom-smcinvoke

## Scope

Qualcomm QTEE object invocation for authorized kernel clients. This
driver implements the direct call, callback response and legacy direct
ABIs. It creates a kernel client environment, opens named service
classes by UID and tracks the lifetime of every object exposed to the
caller. The default profile enables only the feature-version query.

The [vendor transport](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/smcinvoke.c)
defines the server and handle namespaces and listener handoff. The
[upstream core](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/tee/qcomtee/core.c),
[call marshalling](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/tee/qcomtee/call.c),
[kernel callbacks](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/tee/qcomtee/primordial_obj.c)
and [release handler](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/tee/qcomtee/async.c)
supply the environment, service and reference protocols.

## Controller and authority

- `qtee` checks object classes, descriptor offsets, lengths and callback
  release records. A returned buffer can shrink within its original
  allocation. A reply cannot move it or modify the method.
- `Config::kernel(rounds)` sets a maximum number of callback and listener
  handoffs. A trusted kernel may declare more `Service` and `Server`
  entries. Each method fixes its operation, four argument counts and
  the classes of received references. The kernel must validate
  service-specific argument contents and authorize its clients.
- `Slot` storage stays with the caller. A `Handle` belongs to the issuing
  controller only. Reuse the same slot array across clean restarts if
  stale handles may remain. A slot retires at generation exhaustion.
  Copying a handle does not retain a remote object.
- `bind_region` accepts an already registered physical mapping. The
  caller owns authorization, pinning, bridge registration and cache
  maintenance. Only whole pages with read or write permissions may be
  exported. The mapping cannot overlap another export or the command
  buffer. Keep it registered until `unbind` succeeds.

## Integrating

1. Start the monitor transport and register a contiguous, page-aligned
   workspace through a QTEE bridge. Pass an exclusive view, empty slots
   and the policy to `Controller::new`. Reserve at least one page each for
   direct messages and callbacks. Adjust `split` for larger requests.
2. Serialize the controller and call `start`. Wait for
   `Event::Complete(Status::OK)`, then call `open`. Retrieve the service
   with `object(0)`. The root and client environment stay private.
3. Use `feature` followed by `version`, or call a configured method with
   `invoke`. Inputs are copied into DMA before submission. Read outputs
   and returned handles before the next submission.
4. Route `Callback` to the configured kernel handler. Read the inputs and
   reply with `answer` or `reject`. Yield to the scheduler on `Yield` and
   resume with `drive`. A `Listener` suspends the call for a QSEE listener
   transaction. Return its final monitor registers to `listener_done`.
   Region mapping, bounded sleep and local reference operations are
   handled internally. Sleep callbacks are disabled by default.
5. Balance `retain` and every received remote reference with `release`.
   Wait for local releases and unbind exports, then call `stop`. Return
   the workspace to the bridge only after quiescence.

An explicit monitor busy rejection can be retried within the configured
deadline. On exhaustion `Prepared` permits `drive`, or `cancel` for a
direct request that never reached firmware. A lost reply or a dropped
monitor future leaves `Pending`. Keep buffers pinned and use `resolve`
only with the original result or confirmation of non-delivery. A
firmware operation result, including a busy result, is a completion.
Malformed replies or exhausted callback budgets quarantine the
controller. Use `after_reset` only after trusted reset of the remote
environment and revocation of all exports.

## Verification

| Tier | Evidence |
| --- | --- |
| T1 | 24 native tests with an independent firmware peer, property checks of output lengths, callbacks, leases, reply faults, cancellation and a WASI feature query |
| T2 | Production QTEE bridge, SCM and SMCCC integration with mapped payloads, busy and interrupted calls, DMA and fence audits and removal at all 24 monitor accesses |
| T3 | Five Kani harnesses cover page separation, policy scope, method classes, generation exhaustion and reference accounting. Scoped Miri tests use four property cases |

Send futures over the service model on debug x86-64 measured 560 bytes
for start, open and stop, 616 for invoke, 648 for answer and 528 for
drive. Criterion compiles the message planning and reply validation
benchmarks. No timing measurements were taken.

## Known gaps

The driver supports one active invocation and one callback at a time.
It has no userspace invocation interface, descriptor translation, key
management or application policy. Physical cache attributes, secure
firmware behavior and authorization require device validation.
