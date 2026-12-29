# halos-qcom-hdcp

HDCP 2.2 for the DisplayPort output of Qualcomm SoCs, as on the SM8850.
The trusted application `hdcp2p2` holds the keys, checks the sink and turns
the link cipher on. This crate opens that application and carries its
messages to the sink over the AUX channel. It contains no cryptography and
no key provisioning.

It is a crate of its own because the programming model differs from
[`halos-exynos-hdcp`](../exynos-hdcp/). There the driver sequences single
verification steps of a Trusty service. Here the application decides which
message comes next. The crate does not extend
[`halos-qcom-dp`](../qcom-dp/) since it touches no register.

The crate is model-only. It has not run on a phone.

## Scope and Linux files

Vendor display and security modules for the SM8850:

| Part | File |
| --- | --- |
| Methods and argument order of the application object | `hdcp2p2.h` |
| Open, session, transmitter, 300 ms ahead of the cipher | `hdcp_smcinvoke.c`, `hdcp_main.h` |
| Message table, order, deadlines, repeaters | `sde_hdcp_2x.c` |
| AUX transfers, receiver status, rest after a failure | `dp_hdcp2p2.c` |

The device tree of the phone selects the object interface
(`qcom,use-smcinvoke = <1>`), so only that one is described.

`Controller` does `provisioned`, `start`, `authenticate`, `check` and `stop`.
Any failure closes the application, as in Linux, and a new attempt begins
with `start`. The application object comes in through the `Application`
trait. A test implements it with
[`halos-qcom-smcinvoke`](../../security/qcom-smcinvoke/).

Differences from Linux:

* The receiver status is polled every 10 ms while a message is due. Linux
  waits for the CP_IRQ interrupt with the same deadlines.
* `check` reads the receiver status without looking at CP_IRQ first.
* A message that does not fit the step ends the exchange. Linux would write
  it to the address of the expected one.
* A stream list is written up to its last entry. Linux writes 131 bytes from
  a buffer of 129.
* Repetitions of the locality check and the stream list are limited to 1024,
  the delay ahead of the stream answer to one second. Linux trusts the
  application with both.
* An application with another minor version is closed again.

## Integrating

1. Load `hdcp2p2` and `hdcpsrm` and keep both objects until the end.
   Implement `Application` for the first one.
2. Ask `provisioned` once, then `capable` for each sink.
3. When video runs, call `start` and `authenticate`. Show protected content
   only while `session` returns one.
4. On a DisplayPort attention message with CP_IRQ blank protected content and
   call `check`. After `Revoked` begin again with `start`.
5. Call `stop` before the link goes down, on unplug and after a dropped
   future. If it keeps failing, unload the application.

## Verification

| Tier | Evidence |
| --- | --- |
| T1 | A property test of message lengths |
| T2 | 14 tests of the message order, stored pairings, repeaters, changed receiver lists, refusals of every method, wrong and short answers, deadlines |
| T2 | 4 tests of three failures at each of 69 AUX commands, cancellation at every wait, lost replies to a release and random sinks |
| T2 | 3 tests with real neighbors: the AUX channel of `halos-qcom-dp` with ordering audits and removal at each of 2706 register accesses, and `halos-qcom-smcinvoke` with every argument compared |
| T3 | 4 Kani harnesses: identifiers, windows, lengths, no overlap |

A `Send` test covers all futures. Sizes in bytes
on x86-64 debug: provisioned 680, start 680, authenticate 960, check 752 and
stop 528.
The wasm demo `qcom_hdcp_wasm_demo` authenticates a repeater twice.

## Known gaps

* HDCP 1.x. Linux falls back to it for sinks without 2.2. It needs the
  cipher registers of the controller and another application.
* Multi-stream and its stream registration, HDMI, the older `qseecom`
  interface.
* A change of the content type during a session. Linux has it only with the
  `qseecom` interface.
* Loading and unloading the applications. If a reply with a new session or
  context is lost, only unloading releases it.
* Interrupts of the cipher in the DisplayPort controller. Linux only logs them.
* Forced encryption, which is a debug switch.
* The model uses synthetic patterns. Interoperability needs real sinks.
