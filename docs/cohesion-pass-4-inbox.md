# Inbox

Cross-crate follow-ups (per-crate gaps live in each crate's README under
"Known gaps"). One line of reason each; delete items as they land.

Every pass-4 item has landed (wave 6 lane G and the inbox-close round:
`subsys/iommu`, smmu-v3 `GERRORN` ownership, per-device register counts in
the QEMU summary, igb's QEMU bounds, e1000e statistics on
`intel_eth::stats`, r8169 RSS, `spec/sff`, megaraid-sas `from_parts`, the
designware/intel-lpss split).

## Shared layers to lift
- `spec/ieee80211`: iwlwifi, ath11k, mt76 and rtw89 each list in their
  README ("Toward shared wireless crates") what they kept local on
  purpose (rx status fields, AC → queue mapping, tx completion status,
  firmware chunking through a staging ring, crash-dump collection).
  Lift once, from all four READMEs side by side.
- HD Audio core: sof copies the stream descriptor, capability walk, link
  reset and BDL codec that `pure-hda` also has. A `drivers/sound/hda-core`
  family crate (or `spec/hda` for the pure parts) would serve both; see
  sof's README "Toward a shared HD Audio layer".
- `spec/mpi2`: megaraid-sas (`wire/mpt.rs`, Fusion) and mpt3sas both encode MPI2
  request/reply descriptors and IOC INIT; one codec crate for both.
- RSS key / indirection-table packing: r8169's now overlaps
  `intel_eth::rss`; it fits `spec/eth`.

## Tests
- e1000e PCH statistics (PHY page 778 under the semaphore) are covered
  only through their pure parts; the model is an 82574L.

## Harness
- The QEMU register summary names registers from each driver's map; xhci
  (several maps on one BAR) and virtio-device print offsets, and
  configuration space is not counted.
