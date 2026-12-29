# halos-qcom-tme

The request channel to the Trust Management Engine of the SM8850. It checks
firmware, keys and debug policy, and other drivers send it messages. The
references are `drivers/mailbox/msm_qmp.c` in the
[kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850) and the
`tmecom` directory of `securemsm-kernel` in the
[modules](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850-modules).

The node `qcom,qmp-tme` uses SMEM item 629 of host 14 and signal 0 of client 16
in the IPCC protocol. The driver follows the engine through link and channel
set-up, sends one request at a time and waits until its reply is in. `log` asks for
the engine's own log, which [qcom-tzlog](../../platform/qcom-tzlog/) shows on a phone.

## Integration

1. Look up the item with [qcom-smem](../../platform/qcom-smem/) and bind the
   doorbell with [qcom-ipcc](../../platform/qcom-ipcc/).
2. `start` brings up the link and opens the channel. The engine is up long
   before Linux, so it does not depend on an interrupt.
3. `request` takes a message in whole words and returns the bytes of the reply.
   A log buffer must be below 4 GiB, and its owner syncs it afterwards.
4. After a timeout or a dropped future the reply is owed. The next request
   is refused until `service` saw it or `stop` closed the channel. Linux
   would hand the late reply to the next caller.

The contents of other messages belong to their senders. A log of the
engine may need the caller to give it access to the buffer first.

## Verification

| Tier | Evidence |
| --- | --- |
| T1 | Any mailbox geometry is checked, a wild descriptor never panics |
| T2 | Seventeen tests with a model of the engine: late start, half-open channel, late and lost replies, hang-up, log, removal at each of 14 accesses, fence and sync audits |
| T3 | Three Kani harnesses for mailbox bounds, separation of the two directions and the log request |

Send futures take 280 bytes to start, 296 for a request, 360 for the log and 264 to stop.
The WASI demo opens the channel and exchanges a message. Benchmarks compile only.
Nothing ran on hardware.
