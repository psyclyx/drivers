# Wave 7: tier 3 (wireless and firmware-heavy, host side only)

Branch `inbox-close`, alongside the four inbox agents (iommu, harness, net,
megaraid-sas + i2c-designware). The standing instructions are
`docs/agent-brief.md`; this file adds what is specific to the wave.

| Lane | Crate | Linux |
|---|---|---|
| W1 | `drivers/wireless/iwlwifi` | net/wireless/intel/iwlwifi/{pcie, fw, iwl-trans*, iwl-drv.c} |
| W2 | `drivers/wireless/ath11k` (ath12k as rows/variants where the CE/HAL shape matches) | net/wireless/ath/ath11k, ath12k |
| W3 | `drivers/wireless/mt76` | net/wireless/mediatek/mt76 (dma.c, mt76_connac*, mt7921/mt7915 MCU) |
| W4 | `drivers/wireless/rtw89` (rtw88 PCIe where it shares shape) | net/wireless/realtek/rtw89, rtw88 |
| W5 | `drivers/sound/sof` | sound/soc/sof (ipc3/ipc4, intel/hda-dsp, hda-ipc, loader) |

## Shared rules for this wave

- **Host side only.** Each crate is the bus transport (DMA rings,
  doorbells, interrupts), firmware loading (parse the firmware file
  format as a pure `wire/` codec; the blob is the caller's bytes, never
  in the repo), and the host-command / event / IPC channel to firmware.
  The 802.11 MAC (mac80211, cfg80211, rate control, scanning policy) is
  out of scope; data frames are opaque payload `Segment`s to the
  transport. Expose the firmware command channel as a sync submit/poll
  value with a thin `async` wrapper, like NVMe admin or bt-hci.
- **Models** emulate the device's transport and a minimal firmware that
  speaks the command protocol (alive/boot notification, a few commands,
  an rx/tx echo), written from the Linux structures independently of the
  driver's encoders. QEMU emulates none of these; no scenarios.
- **No shared 802.11 crate this wave.** Four lanes would race to create
  it. Keep 802.11 knowledge minimal (most of it is the MAC's), and list in
  the README under "Toward shared wireless crates" what would lift into a
  `spec/ieee80211` (frame control, radiotap-like rx status, ...) so a
  cohesion pass can do it once.
- Wireless crates live in `drivers/wireless/<dev>/`; SOF in
  `drivers/sound/sof/` and may reuse `drivers/sound/hda`'s registers only
  by copying the few definitions it needs (no driver → driver edge), or by
  proposing what belongs in a shared layer in its report.
- Firmware-heavy surfaces are large. Prioritise: bring-up to firmware
  alive, the command channel, the data rings, interrupts, error/recovery
  (firmware crash → dump decode → `Escalation`), then breadth. Say plainly
  in the README what is missing.
- Shared files (root `Cargo.toml`, root `README.md`, `docs/roadmap.md`,
  `ARCHITECTURE.md`): re-read immediately before each edit, one-line
  additions, never reorder. Nine agents share the machine; scope checks
  with `-p`. Do not commit. Mark your roadmap row ▶ when you start and ✓
  (with what is covered) when green.
