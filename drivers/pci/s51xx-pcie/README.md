# halos-s51xx-pcie

PCIe endpoint for Samsung S51xx external modems. The controller owns
BAR0 notifications, conventional MSI routing and recovery of a PCI
function after D3 or link loss. It accepts any explicitly selected
Samsung function with the required capabilities. The host must first
identify it as a modem.

The comparison is Linux `radio/samsung/s5400/s51xx_pcie.c` and
`modem_ctrl_s5100.c`, especially `s51xx_pcie_probe`, `request_pcie_int`,
`s51xx_pcie_send_doorbell_int`, `s51xx_pcie_save_state`,
`s51xx_pcie_restore_state` and `s51xx_pcie_event_cb`.

## Integration

1. Allocate the type 0 endpoint BARs and conventional MSI. Linux uses
   four vectors with messages on vector zero and flow-control status
   on vector one. Dedicated packet processor vectors are additional
   root-port allocations. Bind the same `hw::PciConfig` function for
   every call and serialize configuration changes.
2. Use `Doorbell::assigned` for a doorbell at the start of BAR0. For
   an internal offset, reserve the correct base with the PCI bus owner
   and use `Doorbell::new`. Supply PCI bus addresses, then map BAR0 from
   its first byte. `physical` translates the doorbell into a host
   aperture for externally authorized audio traffic.
3. Establish all DMA and interrupt mappings before `start`. The driver
   checks the full identity, BAR and vector assignment, enables memory
   and mastering and saves a boot snapshot. After the host acknowledges
   an MSI, classify the message with `irq_handle().take_irq` and pass
   the snapshot to `on_irq`. Quiesce and restore invalidate old handles.
4. After publishing CPIF data, pass the integration's interrupt number
   to `ring`. The driver sets bit 16, issues a DMA write fence and
   flushes the posted write. `send` can also restore lost command bits
   after rechecking the assignment. Confirm a CPIF ticket only after
   delivery. A floating readback returns `Gone` immediately and leaves
   a pending number. Use `reconcile` on confirmed receipt or discarded
   session. Only use `retry_unaccepted` after positive confirmation
   of non-delivery and recovery of the link.
5. Drain traffic, block L1, mask interrupts and call `suspend`. Supply a
   bounded, idempotent PCI power callback that handles PME policy and
   D-state settling. `save` also works independently. Keep all mappings
   reserved. After host recovery use `resume`, choosing `Restore::Boot`
   at ROM entry or `Restore::Runtime` for retained traffic. The driver
   replays PCIe controls, BARs and MSI and restores the command last.
   Re-enable interrupt delivery and L1 policy after success.
6. Feed root-port failures to `event`. They block notifications until
   recovery. Link outages and completion timeouts have separate retry
   counts. On exhausted recovery, contain DMA and synchronize interrupts
   before `release_removed`. Use `stop` for an orderly shutdown.

## Verification

Run `scripts/check.sh -p s51xx-pcie`. The WASI example
`s51xx_pcie_wasm_demo` delivers notifications across retained D3.

| Coverage | Evidence |
| --- | --- |
| T0 | `no_std`, unsafe forbidden, clippy, docs, bare metal and WebAssembly builds |
| T1 | Three properties for aperture arithmetic, doorbells and MSI routing, plus a Send test |
| T2 | Eighteen scenarios, including a full 266-access removal sweep, fence audit and a real Exynos root port and PCI core driving a CPIF boot handshake |
| T3 | Three Kani harnesses for aperture bounds, valid-bit coding and MSI classification |
| Debug futures | On the tested host, 384 bytes for start, 288 each for send and retry, 56 for suspend and 64 for resume |
| Criterion | Doorbell encoding and vector dispatch, built without timings |

## Scope

The independent PCI model implements command gating, W1C status,
64-bit BAR0, masking, message generation and configuration loss in
D3hot. It can reject notifications or accept a write while losing the
flush. PCIe electrical training, IOMMU and protection setup, GPIO
power sequencing and modem firmware belong to other owners. No PCIe
hardware or live modem firmware has been exercised.
