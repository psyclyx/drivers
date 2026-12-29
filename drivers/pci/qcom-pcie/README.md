# halos-qcom-pcie (`qcom_pcie`)

## Scope and sources

The PCIe root port of the SM8850, `pcie@1c00000` on the OnePlus 15, which
carries the WLAN and Bluetooth chip. The port runs with its CESTA resource
manager: clocks, rails and interconnect follow a performance level that a
hardware state manager may change by itself while the system sleeps.

| Vendor source, `drivers/pci/controller/pci-msm.c` | Here |
|---|---|
| `msm_pcie_enable`, `msm_pcie_disable`, `msm_pcie_core_phy_reset` | `ctrl`: requests, resets, start, stop and recovery |
| `pcie_phy_init`, `msm_pcie_cesta_load_sm_seq` | `wire::PhySequence`, `wire::Sequencer`, `setup` |
| `msm_pcie_config_controller`, `msm_pcie_config_sid`, `msm_pcie_iatu_config_shift` | `setup`, `wire::StreamTable` |
| `msm_pcie_link_train`, `msm_pcie_set_target_link_speed` | `setup`, `power::set_speed` |
| `msm_pcie_config_l1`, `l1ss`, `l0s`, `msm_pcie_prevent_l1`, `msm_pcie_allow_l1` | `power::set_link_power`, `block_l1`, `unblock_l1` |
| `msm_pcie_drv_suspend`, `msm_pcie_drv_resume` | `power::hand_over`, `take_back` |
| `handle_global_irq` | `irq` |

A crate of its own rather than a row of `halos-exynos-pcie`: both contain a
DesignWare core, but the wrapper, the PHY program, the resource model and
the hand-over share nothing with it.

This driver is model-only. It has not run on the phone.

## Layout

* `wire` checks the board's PHY sequence and state manager program,
  computes stream hash entries and maps performance to resource levels.
* `regs` has five audit maps: the wrapper (PARF), configuration space
  (DBI), ELBI, the translation unit and the PHY status.
* `ctrl` owns requests and lifetime. `setup` resets, programs and trains.
* `bus` is `pci::ConfigSpace` over the ECAM aperture.
* `power` sets link states on both ends, keeps clients' L1 vetoes, changes
  speed and hands the port to the state manager.
* `irq` reads and acknowledges the global interrupt.
* `model` emulates the wrapper, the PHY, training, the state manager and
  the protected header, with a `pci-model` hierarchy below the port.

## Integration

1. Map `parf`, `phy`, `dm_core` (the ECAM aperture), `elbi`, `iatu` and
   the state manager into `Windows`. Read `qcom,phy-sequence` into
   `PhySequence` and the `qcom,pcie-sm-*` words into `Sequencer`. Both
   stay with the caller: they are board data and are not in this crate.
2. Implement `async |request| -> bool`. Make each request idempotent and
   answer false only when nothing changed. For `Request::Performance` vote
   `Performance::levels` for the port's hardware voter in the PCIe CRM,
   commit them, and set the matching interconnect vote. The CRM itself is
   a separate driver.
3. Call `start`, then enumerate through `pci::Controller` over `bus`.
   Program MSI towards the interrupt translation service with the stream
   IDs from the table. Restore an endpoint's configuration after every
   restart.
4. With both ends in D0 call `set_link_power`. `block_l1` holds the link
   in L0 for one of 32 clients until `unblock_l1`.
5. For system sleep quiesce the endpoint and call `hand_over`. Registers
   are off limits until `take_back`, which finds out whether the link
   survived. Without a hand-over use `stop` and `start`.
6. Deliver `IrqHandle::take` snapshots to the owner. After a link-down or
   an error stop DMA and call `recover`. After a dropped future call
   `stop`: it repeats every request whose outcome is unknown. After
   removal isolate the port and call `release_removed`.

## Differences from the vendor driver

* The read-only header is closed again once it has been set up.
* The bandwidth status is cleared before a retrain, so an old event cannot
  end the wait.
* Leaving L0s is polled with a bound.
* MSI events of the wrapper stay disabled, since messages go to the ITS.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Whole crate | T0 | no_std, unsafe forbidden, clippy, bare metal, wasm32 and docs |
| Board programs, hash and levels | T3 | 5 Kani harnesses and 4 property tests, with a separate CRC |
| Bring-up | T2 | 12 scenarios: register contents, request order, slower partners, an older wrapper, every refused request, every dropped request, faults, enumeration and removal |
| Link power | T2 | 8 scenarios: both ends' link states, vetoes, speed changes, hand-over with a surviving and a lost link, interrupts and a silent endpoint |
| Boundaries | T2 | per-window fence and sync audit, removal at all 784 accesses |
| Future placement | T1 | 1 Send test |

27 tests. `qcom_pcie_wasm_demo` runs under Wasmtime on
`wasm32-wasip1`. Debug future sizes in bytes with `NopHal`, `ZeroMmio` and
a ready provider: start 640, stop 448, recover 664, release_removed
248, block_l1 256, set_speed 400, hand_over and take_back 192 each.
The benchmark compiles. No timings have been recorded.

## Known gaps

* Ports that CESTA does not run: their pipe clock, clock list, rails and
  bandwidth-scaled regulators.
* The traffic class to stream table, integrated MSI and port bifurcation.
* Taking over a link that firmware left up. `start` always resets.
* Flushing after a link-down without a reset, link width overrides, and
  the L1 substate timeout interrupt outside a hand-over.
* Link power inside switches, and the I²C setup of an external switch.
* The state manager's power control overrides (`pcie_sm_regs`) and its
  debug properties. Endpoint mode and debugfs.
* Electrical margins, the board sequence and real wake latency need the
  phone.
