# halos-qcom-ipclite

Qualcomm IPCLite 1.0: shared memory through which the processors that signal
fences for each other (SoCCP, GPU, CDSP, vision, camera) exchange 64-bit
messages and take each other's locks. Linux needs it for synx, whose fence
table lives in the region all of them share. Written for the SM8850.
Model-only: it has never run on the phone.

A crate of its own: SMP2P, GLINK and SMEM use the same kind of interrupt but
none of this layout. The memory is not part of SMEM.

## Scope

| Covered | Source (`synx-kernel/msm/synx`) |
| --- | --- |
| Table of contents, partitions, checksum | `ipclite.c`: `ipcmem_init()`, `insert_magic_number()`, `ipclite.h` |
| Queues | `ipclite_tx()`, `ipclite_intr()`, `ipcmem_tx_write()`, `ipcmem_rx_advance()` |
| Global locks | `ipclite_global_spin_lock_timeout()`, `ipclite_global_spin_unlock()`, `ipclite_global_spin_bust()` |
| A processor's crash | `ipclite_recover_v0()` |
| Deep sleep, hibernation | `ipclite_driver_resume()`, `ipclite_driver_restore()` |

Left out: the test client and its signal, the log in the last 64 KiB with its
sysfs files (the space stays zero, which switches it off), and the hardware
mutex around atomics for firmware without the atomic feature. `Config` with
such a feature mask is refused.

## What the embedder does

1. Map the region (`global_sync_region`, `0xd7a00000`, 2 MiB on this phone)
   not cached or write-combining, and implement `Shared` for it with real
   atomic instructions: the other processors use theirs on the same words.
2. Route the interrupts. They belong to the interrupt controller that the
   nodes under `/soc/ipclite` name; client ids there differ from `Host`:

   | `Host` | client | | `Host` | client |
   | --- | --- | --- | --- | --- |
   | `Apps` | `0x03` | | `Cvp` | `0x08` |
   | `Soccp` | `0x10` | | `Cam` | `0x09` |
   | `Cdsp` | `0x02` | | `Cam1` | `0x0a` |
   | `Gpu` | `0x04` | | | |

   `To::All` is client `0xf000`. The signal number is that of `Signal`.
   Implement `Bell` with a [`halos-qcom-ipcc`](../qcom-ipcc) doorbell per route.
3. `start`, before any of the processors is released from reset.
4. Pass each interrupt to `on_signal`, and after `Event::Messages` call
   `receive` until it returns `None`.
5. When a processor crashes: hold it in reset, `recover`, release the hardware
   lock (number 11) if `Recovered` says so, then let it boot.

One lock of the kernel's around the controller serves senders and the
interrupt handler. `try_lock` spins against other processors: hold such a lock
with interrupts off, for a few accesses.

## Differences from Linux

| Difference | Why |
| --- | --- |
| Channel states are written before the memory is declared ready | Linux writes them after, over the word of a processor that was quicker |
| Indices from the other side are checked before use | Linux warns, and may then read outside the queue |
| A message is read after a fence | Linux relies on the interrupt; the loop that drains the queue has none |
| `recover` frees the crashed processor's locks itself | Linux leaves it to synx, which then does it for all of them |
| The state is read from memory for each message | Linux keeps a copy, and goes on sending to a processor that has withdrawn |

## Verification

| Check | Evidence |
| --- | --- |
| T1 | the queue arithmetic against a list |
| T2 | 13 scenarios. The other processor finds everything through the table of contents. It looks at every fence and may see any write that is not ordered yet, ahead of the others: a table half written is never taken for a whole one, a message is never read before it is there, and random traffic with crashes arrives once, whole and in order |
| T3 Kani | 4 harnesses: a message fits and is taken once, partitions do not overlap for any set of processors, lock words name one owner |
| Future | `lock`: `Send`, under 512 bytes in a debug build |

Taken out once each, these failed a test: the fence before the head index, the
bell and the ready mark, the order of channel states and ready mark, the index
check, and each step of `recover`. The fence between reading a message and
giving its space back did not: the model does not reorder reads.

`cargo run -p halos-qcom-ipclite-model --example qcom_ipclite_wasm_demo`
exchanges a message each way and survives a crash.

## Known gaps

* synx, whose table is in the region (`Controller::region`) and whose messages
  these are, is a crate of its own: `halos-qcom-synx`.
* That a processor adds one to the status and empties its own halves of the
  queues when it comes back is what `ipclite_recover_v0()` leaves for it to do;
  its firmware is not in the sources.
* A message in flight when either side crashes is lost, as in Linux.
