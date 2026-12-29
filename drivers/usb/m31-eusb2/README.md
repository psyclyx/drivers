# halos-m31-eusb2 (`m31_eusb2`)

Model-only: nothing here has run on a phone.

## Scope and Linux sources

The M31 eUSB2 PHY in Qualcomm's wrapper, which carries USB 2.0 on the
SM8850 (OnePlus 15, `hsphy@88e3000`). The sequences follow
`drivers/usb/phy/phy-msm-m31-eusb2.c` in the vendor kernel:

| Function | Here |
|---|---|
| `msm_m31_eusb2_phy_init`, `msm_m31_eusb2_phy_reset`, `msm_m31_eusb2_ref_clk_init` | `Controller::start` |
| `m31_eusb_phy_tbl`, `m31_eusb_phy_override_tbl`, `m31_eusb_phy_reset_tbl` | `wire::{INIT, TUNING, RELEASE}` |
| `msm_m31_eusb2_phy_set_suspend` | `suspend`, `resume`, `disconnect` |
| `msm_m31_eusb2_phy_power`, `msm_m31_eusb2_phy_clocks` | the order of `Resource` requests |
| `msm_m31_eusb2_phy_probe` with EUD active, `msm_m31_eusb2_phy_remove` | `start` with a live debugger, `stop` |

This is a crate of its own beside `halos-qusb2`. The QUSB2 driver programs
a PLL and tune bank, polls a lock bit and arms line comparators. This PHY
has none of those. It has a repeater behind it, masked writes with a
read-back and a debugger that is handed the port through three words
outside the PHY.

## Layout and ownership

* `regs` maps the eleven wrapper registers the vendor sequences use.
* `wire` holds the three sequences, the two reference rates and the range
  check for board writes.
* `Controller<'a, M>` borrows the board writes and owns the MMIO handle,
  the lifecycle and the state of each request. No allocation or DMA.
* `model` checks request order, the reset pulse, clock settling and who
  owns the PHY, and says whether the PHY ended up operational.

## Integrating

1. Read the rate of `ref_clk_src` and pass it through
   `Reference::from_hz`. Give `qcom,param-override-seq` as
   `Write::new(value, offset)` pairs. The OnePlus 15 has none.
2. Implement `async |resource, held| -> bool`. Regulator requests include
   voltage and load. `EudDetect` is bit 0 of the `eud_detect_reg` word,
   which must reach the device before the answer. `Repeater` powers,
   resets and initializes the PMIC's eUSB2 repeater, or holds it in reset
   and powers it down (`halos-eusb-repeater`). `DebuggerOff` clears the
   `eud_enable_reg` word through the secure monitor and its release writes
   1 again. Requests can repeat after an interruption.
3. Sample bit 0 of `eud_enable_reg` and call `start` with it. In the
   device role a live debugger gets a powered PHY and keeps its registers
   (`State::Debugger`). In the host role the debugger is turned off first
   and gets its enable back at the disconnect.
4. After the USB controller has suspended the bus call `suspend`. When the
   cable goes call `disconnect` with a fresh sample of the enable word.
   For a disconnect the debugger only simulates, call neither. A PHY that
   ends in `State::Debugger` stays powered.
5. After an error or a dropped future finish `stop`, repeating it until it
   succeeds, then start again. `stop` touches no PHY register and also
   serves a PHY that has gone away.

The driver returns `Fault::Readback` when a write does not stick and
`Unsupported::Reference` for other clock rates. The vendor driver logs
both and carries on.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Entire crate | T0 | no_std, unsafe forbidden, clippy, wasm32, bare metal and docs |
| Masked steps, board write range, reference rates | T3 | 3 Kani harnesses |
| Bring-up, suspend, debugger hand-over, refusals | T2 | 11 tests, one of them a property over random sessions |
| Cancellation | T2 | 2 tests drop the future at every platform request and inside the reset pulse |
| Full lifecycle | T2 | 2 audits: fences and sync, and removal at every access in both roles |
| Future placement | T1 | 1 Send test |

16 integration tests. `m31_eusb2_wasm_demo` runs a host session with a
debugger hand-over under Wasmtime. `benches/datapath.rs` compiles. No
timings have been recorded.

## Known gaps

* The PHY reports no status, so a start that returns `Ok` means the writes
  stuck, not that the PLL locked.
* Register reset values in the model are its own. The vendor source does
  not state them.
* Charger current, the debugfs tuning files and `DATAPATH_CTRL` or burn-in
  test modes of the wrapper are left out.
* Host mode clears the debugger's enable. If the secure monitor denies
  that write, `start` fails and unwinds instead of continuing.
