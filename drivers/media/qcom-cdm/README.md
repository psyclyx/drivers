# halos-qcom-cdm

Four-context Qualcomm camera command dispatcher v2.1 and v2.2.

## Scope and Linux files covered

`cam_cdm_hw_reg_2_1.h` and `cam_cdm.h` define register banks, packed
pending counts, tags and interrupt bits. `cam_cdm_hw_core.c` supplies
core pause and reset, IRQ masks, FIFO setup, list publication,
arbitration and completion. `cam_cdm_soc.c` supplies default depths.
Instruction formats live in `halos-cdm`.

`cam_cdm_hw_reg_2_2.h` is the same register file with a pause
acknowledgment at 0x28 (`CAM_CDM_CAP_PAUSE_CORE`). The driver selects it
from the version register. The five real-time dispatchers of SM8850 use
this revision with `depths = [64, 0, 0, 0]` and, being
`single-context-cdm`, no implicit wait. A core that never acknowledges a
pause is reset anyway, as `cam_hw_cdm_pause_core` only warns.

## Layout and ownership

`wire` checks the 20-bit byte length, 32-bit DMA aperture, four FIFO
depths and scheduling parameters. `queue` owns arena partitions and
inline completion tags. Hardware sees list base, length and store
registers. Each context has its own in-order `hw::Ring` with one vacant
slot. There is no hardware tail register. A ticket distinguishes tag
reuse by sequence number and becomes invalid after reset.

`ctrl` pauses, flushes, configures and polls. `irq` acknowledges all
signaled contexts with a single global clear and retires each completed
prefix. It accepts coalesced inline IRQs and repeated snapshots of the
most recent completion. A hardware fault pauses all contexts. The IRQ
handle owns a cloned mapping. The serialized controller owns every
queue and arena transition.

## Integrating

1. Power and clock the dispatcher, set up the camera address domain and
   choose round-robin or priority arbitration. Configure the FIFO depths,
   priority group and implicit waits for the hardware instance.
2. Allocate `Config::bytes()` of contiguous device-visible memory in the
   32-bit DMA aperture. Each slot includes eight bytes of generated
   completion data. Align slots and the arena to the cache line on
   noncoherent systems. Call `Controller::new` and `start`.
3. Form a program with `cdm::Builder`. Use `submit` for an inline list.
   For one-level indirect programs or DMI tables prepare `Upload` values,
   reference their exact `span()` and pass them to `submit_with`. Keep
   all referenced buffers mapped and immutable until retirement or a
   successful reset. The driver validates references, writes little-endian
   dwords, synchronizes DMA and fences before the FIFO store.
4. Serialize `irq_handle().take_irq()` and deliver snapshots in order to
   `on_irq`. Alternatively use `poll`, `wait`, `wait_space` and `drain` with
   exclusive access to interrupt status. A timed-out wait leaves tickets
   and DMA ownership intact. Check `diagnosis` and use `recover` to abort
   and restart. Drain IRQ handlers and discard old snapshots before reset.
5. Use `drain` first to finish outstanding work, then `stop`. A successful
   stop flushes pending work. Retry a cancelled reset. Return memory
   through `into_buffers` only after quiescence or external isolation.

The client owns all target register permissions and downstream buffer
lifetimes. Completion of a dispatcher list means it reached its final
inline interrupt. A camera write master may still be using its buffers.

The [paired TFE integration](../qcom-tfe/tests/sensor/dual.rs) runs
two CDMs through read-only v500 mappings. One dispatches register
writes to both TFEs. The other issues OPE work and retires only
after composite completion. The model turns denied command and
upload reads into AHB faults with the requested address captured.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Fields and retirement | T3 | Three properties and four Kani harnesses cover descriptors, contexts, arena sizing, tag wrap and coalescing |
| Control and dispatch | T2 | Eleven scenarios exercise the pause of 2.2, all contexts, queue pressure, delayed waits, composite events, indirect DMA, DMI, translation denial, bus faults, cancellation and invalid tickets |
| Integration | T2 | Three tests check `Send`, fence and sync audits and surprise removal across 178 accesses |

On x86-64 debug with `NopHal`, `ZeroMmio` and `HostDma`, start, ticket
wait, space wait, drain, recover and stop futures use 312, 344, 296,
280, 312 and 312 B. `qcom_cdm_wasm_demo` runs all four contexts. The
Criterion target compiles a publish and retire cycle. No timings.

## Known gaps

The owner appends the completion command in the submitted list. The
Linux driver also supports a separate IRQ list. Caller-generated IRQs
and nested indirect uploads are rejected. The independent register
model uses `cdm` to parse fetched commands, records camera-relative
writes and tables and simulates latched event waits. Arbitration timing,
priority-group weighting, implicit hardware waits, performance counts,
cache coherency and bus errors require silicon validation. The caller
coordinates clocks, protection domains, external events and client policy.
