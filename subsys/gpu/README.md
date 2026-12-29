# halos-gpu

The vocabulary GPU drivers share. The rules they follow, and why so little is
here, are in [`docs/gpu-design.md`](../../docs/gpu-design.md).

## Scope

| Type | What it settles |
|------|-----------------|
| `Timeline<W>`, `Point` | When work is done, from a 32 or 64-bit value in memory that wraps, arrives late or was forged by the work itself |
| `Fault { cause, scope, code }` | What went wrong and how much is lost with it, without naming a GPU |

There is no device trait, scheduler, address space manager or memory
allocator. The design document lists what would justify each.

Linux: `msm_fence.c`, `dma-fence.h` (`__dma_fence_is_later`),
`panthor_sched.c` (`struct panthor_syncobj_64b`).

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `timeline` | T3 | Kani over every state and every raw value of both widths: never goes back, never passes what was issued, recognises the true value exactly, rejects stale ones. Property test against a plain count across a wrap |
| `fault` | T0 | Plain data. `tests/client` acts on the values two real drivers report, over their models: one client routine for both |

## Known gaps

* `Fault` has been drawn from two drivers. Expect `Cause` to grow with the
  first desktop GPU, where memory itself can be lost.
