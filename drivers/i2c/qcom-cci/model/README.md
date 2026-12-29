# halos-qcom-cci-model

A dual-master CCI device for `halos-sim`. Attach `i2c_model::Target`
instances to `CciModel::bus_mut(master)`. The two buses are independent.
The sequencers fetch the actual command words, model the START, byte and
STOP events, wait for simulated line events and delays, and expose FIFO
levels and interrupts. `CciModel::submissions` records command lists.

Use `inject` to drop queue words, hold a master, corrupt a FIFO count or
suppress acknowledgements. `clear_faults` releases injected faults and
`vanish` disconnects the register bank. The model advances in FIFO-sized
steps. It does not simulate SCL edges, analogue timing or arbitration on
external wires.

The example `qcom_cci_wasm_demo` runs on the host and `wasm32-wasip1`.
