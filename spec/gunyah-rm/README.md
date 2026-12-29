# halos-gunyah-rm

Messages of the resource manager of the Gunyah hypervisor, and of the
mem-buf service. Virtual machines use the first to lend each other memory
and interrupts and to start and stop, the second to ask for memory. No I/O
and no state. `halos-gunyah` has the queues and the calls.

A request goes through a `Writer` into a buffer of the caller. A decoder
checks the length of a message against its counters, and returns `None` on
a mismatch.

## Sources

| Part | File, OnePlus kernel for the SM8850 (6.12) |
| --- | --- |
| Header, call and reply layouts | `drivers/virt/gunyah/gh_rm_drv_private.h` |
| Requests with lists | `drivers/virt/gunyah/gh_rm_iface.c` |
| Events, machine states | `include/linux/gunyah/gh_rm_drv.h`, `gh_rm_core.c` |
| mem-buf | `drivers/soc/qcom/mem_buf/mem-buf-msgq.h`, `mem-buf-msgq.c` |

How a long message is split comes from `hh_rm_core.c` of the 5.4 kernel for
the SM4350, in which Gunyah is called Haven. The 6.12 tree has the same
header, but leaves this part to a kernel module without source there.

## Verification

Ten native tests, one of them a property over arbitrary messages. Seven Kani
harnesses: header packing, the number of parts, bounds of events, replies
and foreign requests, and short buffers.

## Known gaps

- Left out: console, heap, minidump, device lending, address reservation,
  time base and debug calls, and lookups of machines by name.
- Only the answering side of mem-buf. The phone is the supplier of memory.
- The meaning of a memory attribute is not in the sources.
