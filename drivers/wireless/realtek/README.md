# halos-realtek

The register-level logic Realtek's rtw88 and rtw89 PCIe Wi-Fi transports
share, written once. A *family* crate (ARCHITECTURE.md, "Layers of the
workspace"): `no_std`, no `unsafe`, no allocation, no dependencies, and
only `halos-rtw88` and `halos-rtw89` (and their models) depend on it.
Realtek's Ethernet (`r8169`) is a different family and shares nothing here.

## Scope

| Module | Contents | Linux |
|--------|----------|-------|
| `ring` | the buffer-descriptor index register (host index 11:0, device index 27:16: `hw_idx`, `host_idx`) and `BdIndex`, a ring's `wp`/`rp` state as a `Copy` value: TX room with one descriptor reserved, advance, the consumed count; RX next buffer and slots (both `rx_ring_eq_is_full` conventions), the filled count, advance; reset and `restore` | rtw88 `pci.h`/`pci.c`: `struct rtw_pci_ring`, `avail_desc()`, `rtw_pci_tx_write_data()`, `rtw_pci_tx_isr()`, `rtw_pci_get_hw_rx_ring_nr()`, `rtw_pci_rx_napi()`; rtw89 `pci.h`/`pci.c`: `struct rtw89_pci_dma_ring`, `rtw89_pci_get_avail_txbd_num()`, `rtw89_pci_tx_bd_ring_update()`, `rtw89_pci_dma_recalc()`, `rtw89_pci_get_rx_skb_idx()`, `rtw89_pci_rxbd_increase()`, `rtw89_pci_reset_trx_rings()` |

Deviation from Linux, as in both drivers before the lift: a device index
at or beyond the ring (or, on TX, beyond what the host published) is
refused (`None`) rather than turned into a count; the driver reports it
as `Fault::BadIndex`.

## What stays in the drivers, and why

Cohesion pass 5 compared the two generations module by module. Only the
ring index arithmetic was a copy. The rest is Realtek-flavoured but not
shared:

* **Buffer descriptors**: rtw88's TX BD is two 8-byte entries (packet
  descriptor + payload, `psb_len`), rtw89's an address-info list behind a
  WD page; the RX BDs and tags differ too.
* **Power sequences**: rtw88 runs Linux's cut-masked byte-register tables
  with the `PFM_WOWL` poll retry; rtw89 runs `Op` programs (32-bit
  writes, XTAL SI, MDIO, conditions on cut/RFE/e-fuse) built from
  Linux's per-chip functions. A shared interpreter would be the union of
  both vocabularies with one user per half.
* **E-fuse**: only rtw88 reads and replays one; rtw89 takes the facts from
  the caller.
* **H2C/C2H**: rtw88's HMEBOX mailboxes and 32-byte H2C packets vs rtw89's
  FWCMD ring with 8-byte headers, done-acks and register mailbox.
* **rtw89's FWCMD multi-tag window** (`Holdback`): rtw89 only; it stays
  in `rtw89::ring`, built on this crate's `BdIndex`.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| everything | T0 | `forbid(unsafe_code)`, clippy pedantic clean, `wasm32-unknown-unknown` and `x86_64-unknown-none` |
| `ring` | T3 | Kani (9 harnesses, moved with the code: 4 from rtw88, 5 from rtw89): TX avail equals rtw88's `avail_desc()` and rtw89's `rtw89_pci_get_avail_txbd_num()` and holds one back, `tx_advance` takes exactly it; `tx_recalc` is `rtw_pci_tx_isr()`'s / `rtw89_pci_dma_recalc()`'s count and refuses unpublished or out-of-ring indexes for every register value; RX recalc/slot/next/advance land on the device index under both `eq_is_full` conventions (Linux's unwrapped `wp + 1`); reset; `avail_desc` bounded; index fields. Proptests against both drivers' literal expressions |
| in use | T2 | every rtw88 and rtw89 scenario test, audit and surprise-removal sweep runs its rings on `BdIndex` |

Counts: 3 unit tests (incl. 2 proptests), 9 Kani harnesses
(`scripts/kani.sh -p realtek`, all verified).

## Known gaps

* rtw88's USB and SDIO transports, and rtw89's, have no rings and do not
  use this crate; a USB Realtek family module would be a new concern.
* If a third Realtek PCIe generation arrives (rtw89's BE successors, or
  rtl8xxxu-era PCIe parts), the H2C header shape is the next candidate.
