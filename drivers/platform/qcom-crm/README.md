# halos-qcom-crm

## Scope

The three CESTA resource managers (CRM) SM8850 has enabled, after
`drivers/soc/qcom/crm-v2.c` of `android_kernel_oneplus_sm8850`
(b41ca28f):

| `Config` | Node | Votes | Hardware clients |
|---|---|---|---|
| `CAMERA` | `crm@9548000`, `qcom,cam-crm-v3` | levels, bandwidth | 3, two states |
| `DISPLAY` | `crm@9bc3000`, `qcom,disp-crm-v3` | bandwidth, pass-through | 9, two states |
| `PCIE` | `crm@1d01000`, `qcom,pcie-crm-v3` | levels, pass-through | 2, five states |

Each block also has one software client. The counts of clock domains,
nodes and power states come from the hardware. No other crate drives a
CRM.

## Layout

`regs` holds the three layouts and `ctrl` the `Controller`, an
`rpmh::crm::Crm`. Providers use that trait: `qcom-icc-rpmh` votes for
bandwidth through it, and clock controllers for levels.

A software vote takes effect at once, and an active one returns when it
holds. Votes of a hardware client are kept. `apply` writes all of them to
the channel not in use and lets the hardware change over. The display
changes over between frames by itself, so call `apply` at most once per
frame there.

Where it differs from Linux:

- A timeout is an error. Linux stops the kernel.
- After a timeout or a dropped call the next one waits for the old vote
  or switch first. Linux picks the other channel although the hardware may
  still use it.
- Completions are polled. The interrupt lines stay masked.
- Pass-through nodes share one completion, so only that one is enabled.
  Linux writes an enable per node, past the end of the interrupt block.
- More resources than the layout has room for is `Unsupported`.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Kept votes, register layout, parameters | T3 | three Kani proofs |
| Hardware votes | T1 | property test against a map, all blocks |
| Votes, limits, late answers, power loss | T2 | eight model tests |
| Ordering, removal | T2 | audit and removal at every access, all blocks |

The model rejects a vote while one is under way and writes to the channel
in use. Also a `Send` test, a WASI demo and a Criterion benchmark.

## Known gaps

- Model-only. Nothing has run on a phone.
- The number of clock domains and nodes on the phone is not in the device
  tree. The model fills the register layout.
- The `crm_b`, `crm_b_pt` and `crm_v` windows are only read by the debug
  dumps of Linux, which are left out.
- Version 2 blocks of older chips are not described.
