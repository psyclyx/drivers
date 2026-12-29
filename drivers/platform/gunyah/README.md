# halos-gunyah

A virtual machine under the Gunyah hypervisor, as Android is on the Qualcomm
SM8850. It talks to the other machines through doorbells and message queues,
and lends them memory and interrupts through the resource manager.

- `Bell`, `Sender` and `Receiver` are one end of a doorbell or a queue.
- `Rm` calls the resource manager and gets its events. It lends, shares,
  accepts and reclaims memory and interrupts, and starts and stops machines.
- `Membuf` takes the memory requests of a trusted machine. The caller finds
  the memory and gives it away with `Rm::give`.

This is a new crate, as nothing here has hypervisor calls or this protocol.
The message formats are in `halos-gunyah-rm`.

## Sources

| Part | File |
| --- | --- |
| Calls, error codes | vendor `arch/arm64/include/asm/gunyah/hcall.h`, `drivers/virt/gunyah/hcall_*.h`, `include/linux/gunyah/gh_errno.h` |
| Doorbells, queues | vendor `drivers/virt/gunyah/gh_dbl.c`, `gh_msgq.c` |
| Requests | vendor `drivers/virt/gunyah/gh_rm_iface.c` |
| Split messages, replies | `drivers/virt/haven/hh_rm_core.c` of the 5.4 kernel for the SM4350 |
| Memory for other machines | vendor `drivers/soc/qcom/mem_buf/mem-buf-msgq.c` |

The vendor kernel is that of OnePlus for the SM8850 (6.12). It leaves the
transport of the resource manager to a module without source there. The 5.4
kernel, in which Gunyah is called Haven, has the same header.

## Layout

| File | Contents |
| --- | --- |
| `src/hyp.rs` | port to the hypervisor, error codes |
| `src/bell.rs`, `src/queue.rs` | doorbells, message queues |
| `src/rm.rs` | client of the resource manager |
| `src/membuf.rs` | memory requests |

## The phone

Android is machine 3. The trusted machine is 0x2d. To let it use some pins,
share the registers of those pins with it as I/O memory, readable for it and
read-write for machine 3, and notify it with `mem::TAG_PINS` once it runs.
The panic notifier is a plain doorbell.

## Verification

Model-only. No SM8850 has run this driver.

| T1 | T2 | T3 |
| --- | --- | --- |
| 1 property: noise in the queue | 17 [model tests](tests/) with all capabilities revoked at each of 75 calls | 5 [Kani proofs](src/proofs.rs): error codes, lengths, any number of arbitrary messages and events |

Futures: `Rm::give` 880 bytes, `Rm::accept` 928, `Rm::status` 736. A WASI
demo is in `model/examples` and a benchmark in `benches`.

## Differences from Linux

- Linux waits for room and for replies without a limit. The driver gives up
  after 1 and 10 seconds. These numbers are its own.
- When memory in several parts can neither be given nor taken back, the
  driver says so with `Fault::Lost`. Linux drops the second error.
- An accept that returns no ranges but promises more is an error.

## Known gaps

- After a timeout or a dropped future of `Rm::give` the memory may be given
  away without a known handle. The caller must not use it again.
- The error numbers of the resource manager are not in the sources, so
  `Fault::Refused` only has the number.
- Queues and doorbells are bound by the resource manager. The bind calls are
  left out.
- Left out: the requesting side of mem-buf, the console of machines, virtual
  CPUs and their scheduling, virtio, the watchdog of guests, minidump, and
  the boosting policy (`gh_rm_booster.c`).
