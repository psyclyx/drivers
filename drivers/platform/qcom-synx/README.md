# halos-qcom-synx

Qualcomm synx: the table of fences that the application processors, the
camera, vision, video and compute processors, the GPU and the fence processor
(SoCCP) signal for each other. Whoever ends a fence marks it in shared memory,
sends a message to each processor that waits, and does the same for the joins
it is part of. Written for the SM8850. Model-only: it has never run on the
phone.

A crate of its own, and above two others without depending on them: the table
lies in the region that [`halos-qcom-ipclite`](../qcom-ipclite) lends its
clients, and uses its locks and messages. It is not the table of
[`halos-qcom-hw-fence`](../qcom-hw-fence), which has other entries, locks and
owners; the two only point at each other.

## Scope

| Covered | Source (`synx-kernel/msm/synx`) |
| --- | --- |
| The region: bitmap, entries, their size | `synx_global.c`: `synx_global_mem_init()`, `synx_gmem_init()`, `synx_global_alloc_index()`, `synx_global.h` |
| Fences: make, take a reference, give it back | `synx_alloc_global_handle()`, `synx_global_init_coredata()`, `synx_global_get_ref()`, `synx_util_destroy_coredata()` |
| Waiting and signalling, messages | `synx_global_test_status_set_wait()`, `synx_global_update_status_core()`, `synx.c`: `synx_ipc_callback()` |
| Joins | `synx_global_merge()` |
| A processor's crash | `synx_global_recover_interop()` |
| Hardware fences | `synx_global_test_status_update_coredata()`, `synx_global_recover_index()`, `mm-drivers/hw_fence`: `hw_fence_drv_interop.c` |

Left out: fences only this side knows (local handles), callbacks, timers,
sessions, the ioctls and `dma_fence`s, which are the kernel's own policy;
debugfs and the test nodes; the single hardware lock around the table for
IPCLite firmware without global locks, which the IPCLite crate refuses too;
`synx_global_test_status_set_parent_child_wait()`, which saves a message.

## What the embedder does

1. Bring up IPCLite. Implement `Link` over its controller: `read`, `write` and
   `compare_exchange` at `region().offset`, `try_lock` as a bounded loop
   around the controller's, `tell` as `send`. `tests/ipclite.rs` has all of it.
   One lock with interrupts off around both, since the other processors spin.
2. `Table::new(link, region().custom)`, then `start`, before any of the other
   processors leaves reset.
3. For each message that IPCLite receives, `parse` it, and look the fence up
   among those you wait for. `tell` for `Core::Apps` is the same news without
   a message. It can come while `signal`, `stand_in` or `recover` runs: note
   it down, act on it afterwards.
4. Take a reference with `import` once for each fence of somebody else's, and
   `release` it once. A number says nothing about which fence it was: an entry
   that is free is used again under the same number.
5. When a processor crashes: hold it in reset, `recover` in IPCLite, then
   `recover` here, then let it boot. Again if it fails.
6. For a hardware fence that a fence of synx waits for or the other way round,
   call `link_hardware` here and `link_synx` there. `Notice::Synx` from there
   is `stand_in(Core::Soccp, ..)` here, with
   `status::from_hardware` for its error; what `recover(Core::Soccp, ..)`
   hands out is to be signalled there, with `status::to_hardware`.

## Differences from Linux

| Difference | Why |
| --- | --- |
| A handle is compared with its entry at each use | Linux uses the entry alone, so an old handle ends or releases somebody else's fence |
| A crash ends a fence before its last reference goes | Linux clears such an entry without a word, and joins it is part of never end |
| A join ends with its own status for the joins it is in | Linux passes on the status of the part that ended last, so a failure can be lost |
| Parts that are over are not linked | Linux links them, which fills the four places of a fence |
| Merging the same fence twice is refused | Linux removes duplicates above this layer |
| A merge that fails takes each part off once | Linux takes a part off twice that is over and has no place left |
| News that a lock kept from a join are kept | Linux ignores the error, and the join never ends |
| No recursion | the kernel's stack is small, and the depth is up to the other processors |
| `tell` for this side too, always | Linux sends itself a message after a crash and otherwise leaves it to the caller |

## Verification

| Check | Evidence |
| --- | --- |
| Scenarios | 30 tests of single fences, joins, crashes and locks that do not come back, most of them over 39 orders of memory |
| Races | a part ends at each lock a merge takes; two processors look for a free entry |
| Memory | writes show late and out of order, reads are stale until a lock is taken. An entry written without its lock, a second lock, or a message under a lock fails the test |
| Random | two firmwares and this side make, import, wait, signal, merge, release and crash; each step is compared with a plain account of who holds what and who has to be told |
| Rubbish | the region is overwritten at random: nothing panics, loops or breaks the lock rules |
| Real IPCLite | region, locks, messages and a crash over `halos-qcom-ipclite` and its model |
| Kani | 5 harnesses: entries of the usual sizes lie apart and in the region (a test counts through all other sizes), a handle names one entry, a join keeps its failure in any order, messages and errors survive the round trip |

Each of these was taken out once, and at least one test failed:

| Taken out | Caught by |
| --- | --- |
| `start` clears the region; entry 0 is never handed out | `a_region_of_rubbish`, `over_ipclite` |
| An entry's own lock around each change | `over_ipclite`, both random tests |
| The handle and the references are checked at each use | `numbers_that_are_no_fences`, `half_an_entry` |
| A bit goes back when the lock cannot be had; a dirty entry is not used | `no_lock_for_a_new_fence`, `an_entry_that_is_not_clear` |
| The number of a hardware fence starts at zero | `half_an_entry` |
| The bitmap changes by exchange, again if another was first | `two_look_for_an_entry` |
| An entry is cleared, then its bit | `a_new_fence_as_the_others_see_it`, `over_ipclite` |
| This side notes that it waits; whoever is told is taken off | `over_ipclite`, `this_side_signals`, `a_join_ends_with_its_last_part` |
| Only a fence without parts can be signalled, only one with parts is told of them | `a_join_ends_with_its_last_part`, `joins_that_are_none` |
| News: the old ones first, kept when a lock is stuck, in Linux's order, only to entries that exist | `news_wait_for_a_lock`, `the_order_of_news`, `joins_that_are_none` |
| A join passes on its own status and gives up the reference of its parts | `a_join_ends_with_its_last_part` |
| A failure stays with a join | `a_join_of_joins_gets_what_the_join_ended_with` |
| A merge counts itself as a part until it is done | `a_part_ends_during_the_merge` |
| A merge without a place, or with the same fence twice, changes nothing | `joins_that_cannot_be` |
| A merge that fails later takes its parts off once | `a_part_that_fills_up_during_the_merge` |
| Crash: the bitmap is read afresh | `anything_in_any_order` |
| Crash: the dead one is not told, what it had to signal ends | `a_crash_ends_what_the_processor_had`, `over_ipclite` |
| Crash: only a wait that is still on is handed out | `half_an_entry` |
| Crash: the news are passed on entry by entry | `a_crash_with_many_joins` |
| A waiter is noted when a hardware fence stands behind a fence | `hardware_fences` |


`cargo run -p halos-qcom-synx-model --example qcom_synx_wasm_demo` joins a
camera and a video fence and survives a crash.

## Known gaps

* The other processors' code is not public. The model does what Linux does
  with the same table; whether the camera's firmware notes itself as a
  subscriber when it takes a reference is not known. If it does not, neither
  Linux nor this finds its references after a crash.
* A processor that crashes while it writes an entry leaves it half written.
  Linux does not look for that, and here only a free entry is checked.
* If the lock of a new join cannot be had at the very end of `merge`, the join
  stays in the table for good. That takes a processor that holds a lock and
  does not crash.
* Joins nested so deep that more than 32 wait to be told are not finished
  (`Fault::Depth`).
