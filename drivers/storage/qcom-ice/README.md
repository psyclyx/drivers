# halos-qcom-ice

The Qualcomm inline crypto engine (ICE) is a separate register block
next to a UFSHCI or CQHCI storage host. This family crate owns its
non-secure control interface and the format of the capability table that
both hosts expose. It is `no_std`, allocation-free and forbids `unsafe`.

## Scope

| Source | Coverage |
|---|---|
| `drivers/soc/qcom/crypto-qti-common.c`, `crypto-qti-ice-regs.h` | Revision and fuse checks, clock and low-power controls, built-in self-test (BIST), interrupt mask and clear |
| `drivers/scsi/ufs/ufshcd-crypto-qti.c`, `ufshci.h` | CCAP and CRYPTOCAP discovery, AES-XTS-256, logical slot count, 64-bit DUN checks |
| `drivers/mmc/host/cqhci-crypto-qti.c`, `cqhci.h` | Shared capability encoding, supported units of 512 B through 64 KiB and 32-bit DUN limits |
| `drivers/soc/qcom/ice.c` of the SM8850 6.12 kernel | Hardware-wrapped keys on ICE 3.2 and later: key manager selection, health, slot pairs and the crypto configuration (`src/hwkm.rs`) |

`src/regs.rs` defines two register maps. `src/ctrl.rs` owns the ICE
context, `IrqHandle` and explicit lifecycle. `src/profile.rs` decodes the
storage host's CCAP table once into a small fixed-size `Profile`.
`Binding` selects the first matching algorithm index and data-unit mask.
`Context` identifies an externally provisioned slot and a logical
data-unit number (DUN) on the request path.

## Managed bindings

`keys::Slots` optionally records acknowledgements from a
`keys::Manager` on a drained host. The provider's associated type
identifies an opaque wrapped input. The table retains only the installed
size masks, one per logical slot. It checks full DUN extents and exact
size agreement before descriptor publication.

By default a caller can manage its own slots. The first `update` or
`invalidate` selects managed checks and starts with no usable slots.
After provider failure or cancellation, encrypted I/O remains blocked.
Complete provider recovery and explicitly install or evict the same
slot. Reprogram after an ICE reset. `invalidate` only discards local
state. Revoke actual keys through the provider before releasing power.
See [the HWKM implementation](../../security/qcom-hwkm) and the
`update_ice` integration in [UFS](../ufs) and [SDHCI](../sdhci).

## Wrapped keys

On SM8850 the key manager slave sits inside the ICE window, and only
TrustZone unwraps keys. Construct the engine with `Config::WRAPPED`. A
start then leaves legacy mode and checks the slave's self-test, and fails
rather than fall back to raw keys. After it, `engine.wrapped_slots(fw)`
returns a `keys::Manager`. It disarms a crypto configuration, has the
caller's `hwkm::Firmware` program the pair of key-manager slots behind
it, and arms it again.

The firmware implementation makes the secure monitor calls
[`ice_config`, `ice_clear` and `ice_secret`](../../../subsys/scm), owns
the memory that carries the key and erases it afterwards. Set the ICE
mapping to 0x1_8000 bytes, which includes the slave at 0x8000. The
SM8850 device tree gives ICE no interrupt, so `WRAPPED` leaves
interrupts off.

## Embedding

1. Supply separate host and ICE mappings, enabling the required clocks
   and power domains. Check CAP.CS on the host before reading
   `Profile::discover(&host)`. The highest possible capability offset
   is `0x4fc`. The ICE mapping includes ADVANCED_CONTROL at `0x1000`.
2. Construct `Engine::new(ice, Config::LINUX)`. After each host reset,
   run `engine.start(hal).await` before enabling encrypted descriptors.
   The caller can select `interrupts: false` when the non-secure IRQ
   is unavailable. A failed start precludes encrypted I/O.
3. Use `profile.binding(slot, data_unit)` for the parameters to the
   secure provisioning service. Reserve any slots required by local policy.
   Restore slots after a host reset. Validate the entire DUN extent with
   `profile.check_io` before publishing descriptors. The UFS and CQHCI
   integrations do that check themselves.
4. Keep slots live until the associated DMA completes. Drain the host
   before changing a slot. Forward errors from `irq_handle().take_irq()`
   to the host's recovery path and fail affected requests.
5. Clear the host's general enable, revoke keys in the secure provider,
   call `engine.stop(hal)` and release power. The host owner coordinates
   all resets, clock changes and protection-domain transitions.

`Timeouts::LINUX` sets a 5 ms BIST bound with 50 µs polling. A completed
test with a nonzero syndrome is a device fault. Interrupt setup uses the
published `ICE_NON_SEC_IRQ_MASK` bits. The vendor source uses the
register offset as its mask in `ice_enable_intr()` and `ice_disable_intr()`.
The driver preserves unrelated bits, including a valid all-ones reset
value, and checks presence separately.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Crate | T0 | Scoped build, clippy, docs, `wasm32-unknown-unknown`, `x86_64-unknown-none` |
| Revision, capability selection, slot, unit and DUN math | T1, T3 | Four property tests and four Kani harnesses in `src/proofs.rs` |
| Wrapped keys | T1, T2, T3 | `tests/hwkm.rs`: install, eviction, reset, firmware refusal, unhealthy slaves, removal and the slot arithmetic. Two Kani harnesses cover the slot pairs and generation |
| Managed slots | T1, T2, T3 | Generated install and eviction sequences, error injection, dropped futures and a Kani proof of interrupted slot isolation |
| Control and IRQ | T2 | Seven scenarios, including BIST timeout, failed writes, fuse restrictions, masked interrupts, removal and reset |
| Removal and ordering | T2 | `tests/audit.rs` checks every one of 23 register accesses through capability discovery, start and stop. Host tests audit DMA and doorbells. |

There are 21 native tests and seven Kani harnesses. The
`Send` test measures `Engine::start` at 360 bytes on x86_64 debug builds
with `ZeroMmio` and `NopHal`. No standalone throughput benchmark has been
measured. The model's [WASI example](model/examples/qcom_ice_wasm_demo.rs)
checks BIST, capability discovery, interrupt delivery and shutdown.

## Limits

The caller coordinates key lifetime with the storage queues.
[halos-qcom-hwkm](../../security/qcom-hwkm) can provision and evict
wrapped keys on hosts with dedicated key-manager banks. Firmware
implementations use their own secure monitor protocols. ICE
registers with secure access restrictions are outside this interface.
After a power loss, restart the engine and install every key again. Key
import and ephemeral wrapping belong to the keystore, which talks to
firmware directly.
The model checks metadata and register effects using synthetic hardware
properties. It performs no encryption. Physical timing, cryptographic
results and hardware interoperability remain unverified.
