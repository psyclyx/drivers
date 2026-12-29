# halos-sdhci-model

A `sim::Device` implementing an SDHCI slot, removable SD memory or eMMC,
and an optional integrated SDCC v5 host. Use `SdhciModel` for a standard
slot. `MsmModel` adds a separate power interrupt, clock and rail provider,
DLL phase and DDR lock behaviour, CQHCI and an optional `halos-qcom-ice-model`.

## Using the integrated model

Choose `CardConfig::uhs` or `CardConfig::hs400` in `msm::ModelConfig`.
Give `Controller::new_msm` the simulation's MMIO and
`MsmModel::provider(&sim)`. The provider records requests and simulates
the selected clock rates and rail state. `sim.mmio()` starts at the host,
and `hw::Window` views at `msm::CQ` and `msm::ICE` expose the queue and
engine. These offsets are local to the simulation.

The standard model uses byte enables to handle narrow register writes.
Commands update the card state machine and transfer data over simulated
SDMA or ADMA2. The integrated model checks clock, rail, tap and strobe
selection at command issue. The queue reads task, link and transfer
records over the simulated bus, accesses the same storage, and raises
CQHCI and host interrupts. History records the upper crypto context.
Data stays in plaintext. The model has no keys, analog signalling or
controller firmware, and schedules queue tasks in submission order.

The card accepts CMD5 sleep only after deselection and rejects status
commands until wake. A short or long power-off notification ends the
session. DAT0 busy works with hardware R1b and software polling. Test
partial power loss with `Card::lose_cache_state` or change the serial
with `Card::set_serial` before identification. `tests/power.rs` exercises
retained and full-cycle recovery against both host models.

`inject` accepts errors at the slot, SDCC, queue or inline engine.
`vanish` removes the entire device. For DMA ordering, partial bring-up,
faults and recovery see the driver tests `msm`, `msm_audit` and `cqhci`.

The examples `sdhci_wasm_demo` and `sdhci_msm_wasm_demo` build natively
and for `wasm32-wasip1`. The integrated example negotiates SDR104 and
HS400, publishes a write and direct cache flush, reads the sectors back
and resumes after retained eMMC sleep before powering down. These simulations are T2 evidence.
