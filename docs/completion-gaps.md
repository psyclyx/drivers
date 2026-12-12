# Completion gaps

Roadmap rows marked ✓ whose crate still lacks something a real deployment
needs (beyond the per-crate "Known gaps" polish). A row is complete when
its entry here is gone. One line of reason each.

## Must-have for real hardware
- ath11k: QMI host caps, firmware memory, board data and M3 download
  (real firmware will not come up without them); WCN7850 non-CE ring layout.
- iwlwifi: 9000 section load (`start_fw` refuses), 7000/8000 single-queue RX.
- rtw89: 8852C and 8922A power sequences and BE setup; rtw88 PCIe (own crate).
- mt76: MT7915/MT7916 bring-up (refused), Connac3 (MT7925+).
- sof: Skylake/Kabylake code-loader DMA (`Unsupported::ClDma`); IPC4 library loading.
- dwc3: isochronous endpoints, bulk streams.
- thunderbolt: DisplayPort tunnels; Thunderbolt 1–3 device router operations.
- bnxt: P5/P7 backing store (FUNC_BACKING_STORE_QCAPS/CFG context memory); Thor firmware refuses rings without it.
- tg3: refused families 5700–5704, 5714/5780, 5906, 5785/57780 (phylib PHYs);
  SerDes PHYs; jumbo ring.
- ice: double-VLAN mode setup after DDP download, RSS LUT/key, PHY config
  commands; i40e: RSS key/LUT, MAC/VLAN filters.
