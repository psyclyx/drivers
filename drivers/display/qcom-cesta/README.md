# halos-qcom-cesta

Display side of CESTA on SM8850, the block that votes for the display
clock and the memory bandwidth in hardware. Each display path is a client
with an idle and a busy vote. This crate keeps the demand of the clients,
places their votes at the resource manager and sets up their state
machines.

This is a separate crate. The node has its own windows, and all display
paths share it. `halos-qcom-crm` drives the resource manager behind it and
`halos-qcom-sde13` the display engine in front of it.

## Is it needed?

Yes. See the README of `halos-qcom-sde13` for the evidence: the display
clock of this phone has no other setting than a vote at the resource
manager, and Linux never shows a frame without this block.

## Scope and Linux files

`android_kernel_oneplus_sm8850-modules`, `display-drivers/msm`:
`sde_cesta.c`, `sde_cesta_hw.c`, the CESTA parts of `sde/sde_encoder.c`,
`sde/sde_core_perf.c` and `sde/sde_encoder_phys_{cmd,vid,wb}.c`, and
`drivers/clk/qcom/clk-rcg2.c` of the kernel. Node `qcom,sde_cesta@0x9bd8000`
of the phone (`infiniti`, board 24831), which is enabled.

* Version check, setup of clients 1 to 8, software vote that keeps the
  display clock at a rate, wait for the power collapse.
* Clients for a command-mode panel, a raster and the writeback block.
* Rising votes before a frame, falling ones after it, forced votes for the
  first frame and after a fall. The peak bandwidth follows from the sum
  over all clients.
* `CTL_CESTA_FLUSH` words for the display engine, the wait for a grant,
  reset of a client and its status.

Where it differs from Linux:

* A client is in doubt after an error or a dropped call. Its next frame
  places all votes and the setup again. Linux continues.
* A client that needs less of one clock number and more of another gets
  the higher of both during the frame. Linux compares the larger of the two numbers only
  and can miss a change of the smaller one.
* The clock gate is counted per client. Linux counts calls.
* A grant that does not come is an error. Linux ignores it.

## Integration

Power the display (`core_gdsc`, `core_int2_gdsc`) and enable its branch
clock, start the resource manager, call `start`, then `hold` with a rate
for register access. Linux uses 650 MHz for the first setup and 19.2 MHz
later. Before the very first use Linux also votes for the highest
bandwidth as a software client; `Arbitrated` of `halos-qcom-icc-rpmh` with
`Arbiter::DisplaySoftware` does this.

Per frame: `begin`, pass the flush to `hand_over` of the display path, for
a DisplayPort frame call `settle`, submit, wait for the frame, `complete`,
and pass that flush on as well. For the bandwidth path use
`Arbitrated::group` with one slot for state 0 and one for state 1 of
`Arbiter::Display(client)`. The client number is the same everywhere.

After `Controller::stop`, `end` the client and pass its flush on. With all
clients ended, set the hold to zero, release the clocks and domains and
call `stop` before the supply is lowered.

## Verification

Model-only. No hardware has run this code.

| Tier | Coverage |
| --- | --- |
| [T1](tests/votes.rs) | property: votes cover the frame before and the current one, four clients |
| [T2](tests/) | 12 tests: words and setup of all kinds of clients, order of rising and falling votes, limits, a failure at every vote, a missing grant, power down and up, the registers of `halos-qcom-crm`, audit and removal at every access, `Send` |
| [T3](src/proofs.rs) | 4 Kani harnesses: rounding, overlap of two frames, limits of two clients, setup word |

The futures of `hold`, `begin`, `settle`, `complete`, `end` and `stop` use
56, 480, 248, 384, 360 and 240 bytes in a debug x86-64 build. The voter
itself has 912 bytes with zero-sized windows.

## Known gaps

* Variable refresh rate with adaptive sync, auto-refresh, two joined DSI
  links, sessions of a trusted display, and the wait for an expected
  present time.
* Versions before 4.3.0, which take a vote for the always-on supply.
* The MMRM budget check. `halos-qcom-mmrm` has the table.
* The demand of a frame. Linux takes it from user space, which derives it
  from the layers, and votes for the maximum without it. `Demand::Most`
  does the same.
