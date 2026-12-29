# halos-qcom-ce-power

## Scope and sources

Clock and interconnect votes for the Qualcomm crypto engine shared by
[QCE](../qcom-qce) and [QSEEcom](../qcom-qseecom). The request and
release sequences follow [qce50.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/crypto/msm/qce50.c),
[qcedev.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/crypto/msm/qcedev.c),
[qce.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/crypto/msm/qce.h) and
[qseecom.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/misc/qseecom.c).

SM8850 uses `Config::SM8850`. Firmware owns the clocks of `qcedev@1de0000`,
and [qce.h](https://github.com/LineageOS/android_kernel_oneplus_sm8850-modules/blob/68e2422e0ef71e3938f5b545256b53e4807093de/qcom/opensource/securemsm-kernel/crypto-qti/qce.h)
asks for 384 kB/s on the data path where the older kernel asked for 393600.

## Use

1. Give each engine role its own controller and provider slots. Use
   [clock::Manager](../../../subsys/clock) for independent requests
   on a shared [RPM clock](../../clock/qcom-rpmcc). Bind one
   [fabric path](../../interconnect/qcom-icc) per traffic source.
   Start the underlying providers first. Supply authorized resource
   IDs and frequencies. A branch without a rate request must have
   an appropriate upstream rate.
2. Select `Config::host` for the host core source, core, interface,
   bus and data path. If bandwidth must precede clocks set
   `Order::BusFirst`. The default host fabric request is 393600
   decimal kB/s for both average and peak. The host release order
   reverses its startup order. `Clocks::source` accepts an instance
   with only the source exposed.
3. Select `Config::secure` for core, interface and bus with immediate
   release. Set the operating rate on the core if it controls its
   parent. Otherwise supply that rate externally. When the secure
   engine uses bus scaling choose `Config::scaled` with the platform
   request and delay. `Timeouts::LINUX` holds resources for two seconds
   after the last client releases. The secure path withdraws interface,
   core and bus in that order, then releases its bandwidth. When
   several gates are aliases, the first enable acquires the maximum
   request and the last disable releases it.
4. Call `acquire` before engine access, including startup. Each
   independent user gets a distinct `Client`. Repeating a claim by
   the same user renews it. Poll `pending` after each operation. For
   `Vote::Clock` call `clock` and for `Vote::Path` call `path`. The two
   calls can reborrow the same RPM transport or clock manager. Each
   transition requires at most five successful requests. Check
   `ready(client)` before starting work. Keep ownership through
   completions, firmware continuations and draining the DMA pipes.
5. When quiescent call `release`. Drive any pending withdrawals. If
   `deadline` returns a time, dispatch `tick` at that time and service
   the new requests. Reacquiring while idle cancels the deadline.
   `stop` bypasses the timer when there are no active clients.

A failed or cancelled provider operation leaves its logical lines
uncertain. Recover the transport, underlying controllers and their
shared request managers first. Preserve the same bindings. Call
`recover` with `Apply` to finish the transition or `Restore` to return
to the prior client set. Complete the remaining requests, including
any uncertain votes, before touching the engine. Reconstruct this
controller after complete provider reset and loss of all votes.

## Verification

| [T1 properties](tests/controller.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Client bounds and identities | Resource votes and failed transitions | Ordering and shared rate release |

14 tests passed natively and under Miri with four property cases.
Two property tests check client capacity and
aliased rates. The model covers ordering, idle deadlines, removal on
ten requests and cancellation, rejection or lost acknowledgment at
every grant and withdrawal. The stack test shares a CE rate between
the two roles and recovers each of 52 RPM votes in both host orders.
The secure clock test uses GLINK, RPM and IPCC, with fence and sync
audits and removal at all 295 MMIO boundaries. Five Kani harnesses
cover slots, ordering, aliasing and progress. With NopHal and the
model both Send control futures occupy 256 bytes in x86-64 debug
builds. The WASI demo exercises two clients. The benchmark covers
vote planning and is compile-only.

The model checks resource state. Physical frequency changes, fabric
latency and secure firmware behavior require device validation.
The embedding chooses when the engine can safely release each vote.
