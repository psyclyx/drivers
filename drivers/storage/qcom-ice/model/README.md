# halos-qcom-ice-model

`IceModel` implements `sim::Device` and `sim::regfile::DwordRegs` for
the non-secure inline engine and host capability array. Construct it from
`ModelConfig`, wrap it in `Sim` and pass `s.mmio()` to `Engine::new`.
Use `s.mmio().window(HOST)` for `Profile::discover`. A storage model
can embed the same engine and call `host_word` for host-relative reads.

The model provides delayed BIST, the interrupt mask, sticky stream
errors and reset. `inject` can drop a control write, hold BIST, report
a syndrome or latch error bits. `vanish` turns the aperture into an
all-ones window. There are no secure registers, real keys or payload
cryptography. The implementation and tests share register definitions
with [halos-qcom-ice](../README.md).

The [WASI example](examples/qcom_ice_wasm_demo.rs) exercises startup
and fault acknowledgement. The parent crate contains the T2 scenarios
and removal sweep.

```sh
nix-shell -A shell --run 'cargo build -p halos-qcom-ice-model --target wasm32-wasip1 --example qcom_ice_wasm_demo && wasmtime target/wasm32-wasip1/debug/examples/qcom_ice_wasm_demo.wasm'
```
