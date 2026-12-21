# Trusty SMC

The controller implements Trusty APIs 0 through 5 over a caller-supplied
SMCCC conduit. It negotiates and maps FF-A 1.0 mailboxes, transfers whole
pages, handles calls and interrupt enumeration, and registers optional log
and scheduler buffers. Clients use `trusty::Trusty` to retain and reclaim
memory IDs. Legacy callers use `Id::compat` only where the service requires
an untagged address.

The reference is [LineageOS trusty/drivers/trusty](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/trusty/drivers/trusty).
The ABI follows `trusty.c`, `trusty-mem.c`, `trusty-irq.c`, `trusty-log.c`,
`trusty-sched-share.c`, and the `arm_ffa.h`, `smcall.h` and `sm_err.h` headers.

## Integration

Supply physical addresses and pin each calling context to its CPU. The host
masks local interrupts around the fast restart sequence through `Events`,
handles GIC EOI and line masking, selects priorities and schedules the NOP
workers. A caller that uses the callback-free trait polls `take_nop` and
takes responsibility for the pinned interval. Finish pending calls with
the same request. Service status is returned separately from monitor
errors. Reclaim every memory object before shutdown. A malformed fragment
reply can leave firmware retaining memory. In that case `uncertain()`
blocks further use and the host keeps pages pinned through reset.

## Verification

[T1 properties](tests/wire.rs) cover fragment layouts and notifications.
[T2 model tests](tests/) cover monitor calls, logging and interrupts.
[T3 Kani proofs](src/proofs.rs) cover transfer extents and page boundaries.

| Component | Checks |
| --- | --- |
| Call IDs, PTEs, FF-A descriptor bounds, log cursor and priorities | Property tests and seven Kani harnesses |
| Mailboxes and lifecycle | DMA model with high addresses and handles, multi-page fragmentation, loans, refusal, panic, busy, cancellation and recovery |
| Interrupts, log and scheduler | CPU-local callbacks, wrap, log loss, secure service refusal and release retry |
| Complete sequence | Fence and cache maintenance audits, 44 removal boundaries, WASI log example |

On the x86-64 host with `NopHal`, the call future is 472 bytes, registration
544 bytes and removal 536 bytes. Criterion benchmarks compile for the kick
frame and log cursor. No timing measurements were taken.

The code targets a single recipient and uses coherent contiguous buffers for
the shared services. FF-A grants accept scatterlists. Firmware and CPU
scheduling are simulated. Hardware validation remains outstanding.
