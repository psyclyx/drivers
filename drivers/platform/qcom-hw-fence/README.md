# halos-qcom-hw-fence

Qualcomm hardware fences (`qcom,msm-hw-fence`): a table of fences and a pair
of queues per client in shared memory, through which the GPU, the display,
video and the camera wait for each other without the application processors.
A small processor, the SoCCP, passes the signals on. Written for the SM8850
(canoe). Model-only: it has never run on the phone.

A crate of its own. It shares the interrupt controller with
[`halos-qcom-ipcc`](../qcom-ipcc), in frames which that driver does not touch,
and nothing with [`halos-qcom-ipclite`](../qcom-ipclite): that is the memory of
synx, another family of fences.

## Scope

| Covered | Source (`mm-drivers/hw_fence/src`) |
| --- | --- |
| Memory layout, table and queue headers | `hw_fence_drv_utils.c`: `hw_fence_utils_parse_dt_props()`, `hw_fence_utils_reserve_mem()`; `hw_fence_drv_priv.c`: `init_hw_fences_queues()` |
| Fence table: create, references, wait, signal, joins | `hw_fence_drv_priv.c`: `hw_fence_create()`, `_hw_fence_register_wait_with_hash()`, `_signal_fence_if_unsignaled()`, `hw_fence_process_fence_array()` |
| Queues, both directions, and errors for a stopped client | `hw_fence_update_queue_helper()`, `hw_fence_read_queue_helper()`, `hw_fence_update_existing_txq_payload()` |
| Locks shared with the SoCCP | `hw_fence_drv_utils.c`: `_lock()`, `_unlock_soccp()` |
| Interrupts | `hw_fence_drv_ipc.c`, the canoe table |
| SoCCP power votes (version 2, by message) | `_set_soccp_fw_state_v2()`, `_process_power_state_soccp_payload()` |
| SoCCP start, crash and restart | `_send_bootup_ctrl_txq_msg()`, `hw_fence_notify_ssr()`, `hw_fence_ssr_cleanup_table()` |
| Reset of a client | `msm_hw_fence_reset_client()` |
| The points where synx joins in | `hw_fence_drv_interop.c`: `hw_fence_update_hsynx()`, `hw_fence_interop_signal_synx_fence()` |

Left out: the debug interface with its validation clients and the ioctls, the
kernel fences the vendor driver creates on a client's behalf (the caller has
its own), virtual machines (`hw_fence_drv_virtio.c`, other driver ids), and the
older ways without a SoCCP or with version 1 of its power interface, which the
canoe configuration does not select.

## What the embedder does

1. Allocate `Config::bytes()` of pages (2.2 MiB on this phone) and map them for
   the SoCCP at `shbuf_soccp_va` (`0xd4e23000`), readable, writable and cached,
   in the domain of the node's stream (`0x562`). The device is coherent, so no
   cache maintenance. Implement `Shared` with an atomic instruction.
2. Map the interrupt controller (`qcom,ipcc-reg`: `0x1100000`, 4 MiB).
3. Implement `Platform`: the system counter and `SEV`.
4. `start`, before the SoCCP is released from reset. After it is up: `started`.
   Its interrupt is SPI `0x46`: `take_irq`, then `poll` until it returns `None`.
   `poll` also at `deadline`.
5. `register` each client's driver and pass it the `Region`. The GPU's firmware
   gets it as its fence memory, the display's hardware as addresses.
6. For each job: `create`, `attach_native` if the kernel's fence stands behind
   it, and give the hardware `Fence::handle`. When the kernel's fence is
   signalled, `native_signalled`. `release` when nobody on this side needs it.
7. For each dependency: `wait` or `join`, and `release` once the hardware has the
   handle and will not look at it again.
8. `vote` while any client's hardware may signal or wait.
9. When a client is reset: `reset`. When the SoCCP crashes: `stopping` at once,
   `stopped` when it is in reset, start it, `started`. After `Event::Stuck` too.

All calls want one lock with interrupts off, except `take_irq`.

## Differences from Linux

| Difference | Why |
| --- | --- |
| One owner, and a lock is tried only so often. If the SoCCP keeps it, the driver takes it and reports `Event::Stuck` | Linux spins for ever with preemption off and relies on another CPU to notice the crash and break the lock |
| A `Fence` carries its context and number, checked at every use | Linux takes a bare index, and an old one hits whatever is there now |
| Lookup of kernel fences by address is gone (`hlos_key`) | the caller keeps the `Fence` |
| `valid` is written last | Linux writes it first |
| Client headers are written before the SoCCP starts | Linux writes them when the client registers |
| A join checks everything before it changes anything | Linux undoes a half-made one, and leaves a reference behind |
| A finished join is not signalled again | Linux wakes its waiter once more when the SoCCP crashes |
| A reset first ends the client's waits, then signals its fences | Linux does both entry by entry, and a join can put a message in the queue it has just emptied |
| A failed late wait also ends the wait | Linux gives the reference back twice if the client is reset later |
| Full receive queues are reported (`Notice::Lost`) | Linux logs it, and the client hangs |
| Queue indices from the other side are checked | Linux uses them as offsets |

## Verification

| Check | Evidence |
| --- | --- |
| T2 | 23 scenarios and one random test (400 cases) in which every client is told of every fence exactly once and the table ends empty. The SoCCP works one step at every fence and every failed try of a lock, holds locks across steps, and sees unordered writes early or not at all. The kernel sees the SoCCP's writes late until a fence. The model reports writes without the lock, and stores that pass a read they depend on |
| T3 Kani | 5 harnesses: queue arithmetic, handles, references, and that nothing in the memory overlaps for any device tree |
| T5 | the phone's offsets, computed by hand from the vendor's macros, and the register trace of start and registration |

No call is a future.

Mutations, each made alone. All of these fail a test:

| Taken out | Caught by |
| --- | --- |
| Each of the four barriers in the queues, and the one after an error is put in | `everybody_is_told_once`, `a_message_in_the_middle`, `a_posted_fence_fails` |
| The barrier before a doorbell: the kernel's, a client's | `everybody_is_told_once`, `signalled_by_hand` |
| The barrier or the event when a lock is given back | `everybody_is_told_once`, `locks_send_events` |
| The barrier before an entry becomes valid | `a_full_table` |
| The entry's lock, in each of the six places that take it | `everybody_is_told_once`, `joins`, `a_late_waiter` |
| The lock of a receive queue, for a message or a reset | `a_late_waiter`, `a_client_is_reset` |
| The check of indices, handles, parents or the state | `queues_that_do_not_work`, `a_full_table`, `refused_joins`, `it_crashes` |
| Breaking the dead SoCCP's locks, or `Event::Stuck` | `it_crashes`, `a_lock_that_never_comes_back` |
| Votes again after a restart, telling it that it is one, or emptying either control queue | `a_crash_empties_the_control_queues`, `it_crashes` |
| Leaving synx's fences alone in a crash | `it_crashes` |
| Forgetting a vote that was refused | `power` |
| Ending the client's waits at a reset or after a full queue | `a_client_is_reset`, `queues_that_do_not_work` |
| Taking back the display's second index | `a_reset_display_has_room` |
| Leaving the SoCCP its reference to the display's fences | `signalled_by_hand` |
| Counting a join as signalled when no child is left | `everybody_is_told_once` |

Two lines fail none when they are taken out: the signalled flag of a join that
the kernel ends (the count says the same), and clearing the count of parents of
a signalled fence (nobody looks at it after the flag). Linux writes the second,
and both are what the SoCCP may look at.

`cargo run -p halos-qcom-hw-fence-model --example qcom_hw_fence_wasm_demo` lets
the display wait for the GPU, then crashes the SoCCP.

## Known gaps

* The SoCCP's firmware is not in the sources. That it does with a transmit
  queue what the vendor driver does when it signals by itself is an
  assumption; so is that it gives its references back after a crash when it is
  told of the restart (message type 4). If it does not, entries stay in the table.
* If the SoCCP crashes after it has marked a fence and before it has told all who
  wait, those are not told, as in Linux. Reset clients that stop.
* Reusable fences (`MSM_HW_FENCE_REUSABLE`): who clears the signalled flag is
  not in the sources.
* Queues with padding or other index units (`qcom,hw-fence-client-type-*-extra`):
  this phone's device tree has none.
* What the SoCCP writes into the log at the end of the memory is not read.
