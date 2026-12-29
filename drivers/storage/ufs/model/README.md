# halos-ufs-model

[`halos-ufs`](../README.md) exercises the same DMA, link, query and error
paths on three `sim::Device` implementations.

| Model | Windows in its simulated aperture | Additional behavior |
|---|---|---|
| `UfsModel` | Standard UFSHCI at zero | UIC/DME, legacy and MCQ request processing, task management, independent LUs backed by `halos-scsi-model` |
| `qcom::QcomModel` | UFSHCI at zero, `qcom::PHY`, optional `qcom::ICE` | External resource ordering, reset and QMP calibration, QUniPro timers, delayed PCS and TX readiness, auto-Hibern8 wake and error, ICE self-test and slot metadata |
| `exynos::ExynosModel` | UFSHCI at zero, `exynos::HCI`, `exynos::UNIPRO`, `exynos::PMA`, `exynos::HSI2` | External PHY isolation, coherence, reset, PCS selector banks, per-lane calibration, explicit Hibern8, nexus validation, both PRDT units and KDN IV decoding |

Configure each model through its `ModelConfig` and put it in `Sim::new`.
Use `Window::new(s.mmio(), offset)` for the additional mappings. Pass
`QcomModel::provider(&s)` or `ExynosModel::provider(&s)` as the external
resource implementation. The provider records the visible actions
together with their virtual times. Use `inject` for register- or
provider-level faults, `host_mut().inject` for target and protocol
errors, and `vanish` to simulate removal.

Use `Features::write_protect` to populate `bLUWriteProtect` on each normal
LU. Drive `fPowerOnWPEn` with `set_device_flag` or a query. The model
changes the SCSI target's write protection along with the device flag,
so an ordinary WRITE command reports DATA PROTECT even through the raw
command interface. Power-on protection affects retention policy. A
permanently protected LU stays read-only independently of the flag.
Simulated supply changes leave that flag under the test's control.

During runtime suspend check `host().power_mode()` independently of
`host().hibern8()`. Either Hibern8 transition can fail on demand. The
QUniPro model also rejects wake with missing lane clocks, bandwidth or a
required high-speed reference. Cold link startup restores the active
power condition while preserving the RAM disk.

For a shared system controller, set `exynos::ModelConfig::iocc` to
the initial synthetic word. The provider accepts PHY control directly
and checks coherence through `exynos::IOCC` in HSI2. This field uses
mask and enable value `0x30`. `Fault::Iocc` corrupts the next update
for readback and rollback tests. `exynos::Kdn` links the monitor and
slot state to confirmed GSA service operations.

The driver tests exercise T2 behavior through DMA on both vendor
models. They check reset, clock transitions, held requests, recovery,
malformed descriptors, removal and cache ordering. These are functional
register models. They use synthetic rates and lanes and check observable
properties of the trim and clock sequences. They do not model analogue
signalling, key services or encryption. The RAM disk stores plaintext.

## WASI examples

Run from the workspace root.

```sh
nix-shell -A shell --run 'cargo build -p halos-ufs-model --target wasm32-wasip1 --examples'
nix-shell -A shell --run 'wasmtime target/wasm32-wasip1/debug/examples/ufs_wasm_demo.wasm'
nix-shell -A shell --run 'wasmtime target/wasm32-wasip1/debug/examples/ufs_platform_wasm_demo.wasm'
```
