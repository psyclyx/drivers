# halos-coresight-trbe

Arm Trace Buffer Extension sink for the local ETE source. One controller
owns one pinned virtual mapping and the right to use a CPU's buffer
registers. The host keeps it on that CPU and controls access, interrupt
masking, power management and mapping lifetime. Use ordinary cacheable
CPU memory with the required access and dirty bits. The hardware consumes
virtual addresses. It never receives the backing buffer's bus address.

## Operation

1. Supply the mapped region via `Controller::new`. Use the CPU page
   granule. `identify` checks the CPU feature and owner fields, alignment
   and known errata. `workarounds` can add platform restrictions.
2. Call `start` with a free contiguous interval. For a ring, present
   each consecutive free segment separately. Keep neighboring pages in
   the same allocation mapped. Start the ETE source after the sink.
3. An `IrqHandle` tests the PPI. Mask local delivery and call `on_irq`
   on the same CPU. The owner pauses the source, drains trace, disables
   the buffer and acknowledges the interrupt. An unrelated IRQ resumes
   the current interval. An abort leaves trace disabled and returns the
   full syndrome. Call `stop` on errors before releasing memory.
4. A filled interval remains frozen until its consumer calls `rearm` or
   `stop`. Use `read` to copy the logical stream. Position zero includes
   any ETE ignore bytes. Position `capture.padding` skips them. Record
   gaps between captures for the decoder. The host decides retention,
   snapshot policy and whether to install another window.
5. For a final partial capture or CPU suspend, stop or suspend the source,
   `freeze`, drain the stream, and `stop` the sink. Synchronize IRQ delivery
   before moving the buffer. `into_parts` returns ownership only on
   successful shutdown or before first use. Restart the sink before
   resuming the source after CPU power loss.

## CPU workarounds and verification

| [T1 properties](tests/window.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Capture alignment | Pointer updates and capture faults | Guard regions and fault actions |

The driver recognizes Cortex-A510, Cortex-A710, Cortex-X2, Neoverse N2
and related CPU revisions from the Android arm64 errata table. It rejects
broken revisions, applies required extra barriers, reserves the fill-mode
overwrite prefix and withholds an overrun page where required. Affected
bytes are never returned to the trace consumer. The CPU transport supplies
TSB CSYNC with any required repeat. Full fences must issue DSB SY.

The composite ETE model tests shared filtering, spurious delivery, late
wrap during shutdown, faults, failed writes and lost CPU context. It
writes synthetic packets to an explicitly mapped simulation allocation.
The comparison against Android common matched 262,144 status actions and
1,048,576 control words. Clang verified ten system register encodings.

Run `scripts/check.sh -p coresight-trbe` and the model example
`coresight_trbe_wasm_demo`.

## References

- [Android buffer control](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/hwtracing/coresight/coresight-trbe.c) and
  [status helpers](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/hwtracing/coresight/coresight-trbe.h)
- [CPU workarounds](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/arch/arm64/kernel/cpu_errata.c),
  [system registers](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/arch/arm64/include/asm/sysreg.h) and
  [self-hosted filtering](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/hwtracing/coresight/coresight-self-hosted-trace.h)
