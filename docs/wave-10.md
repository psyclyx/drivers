# Wave 10: completion fill-in

Branch `wave-10` (from `wave-8` at 7762e2c). Every roadmap row is ✓; this
wave closes `docs/completion-gaps.md` (what a real deployment still needs).
Standing instructions: `docs/agent-brief.md`. Each lane owns the named
crates (and creates any new one it names); delete your line in
`docs/completion-gaps.md` when it lands and update the crate README and
the roadmap row text.

| Lane | Crate(s) | Close |
|---|---|---|
| A | ath11k (+ subsys/mhi if needed) | QMI host caps, firmware memory, board data, M3 download; WCN7850 ring layout |
| B | iwlwifi | 9000 section load; 7000/8000 single-queue RX |
| C | rtw89 | 8852C and 8922A power sequences and BE setup |
| D | new `drivers/wireless/rtw88` | rtw88 PCIe (8822B/8822C/8821C/8723D) |
| E | mt76 | MT7915/MT7916 bring-up; Connac3 (MT7925) |
| F | sof | Skylake/Kabylake code-loader DMA; IPC4 library loading |
| G | dwc3 | isochronous endpoints; bulk streams |
| H | bnxt, tg3, ice, i40e | bnxt P5/P7 backing store; tg3 refused families, SerDes, jumbo; ice DVM + RSS + PHY config; i40e RSS + filters |

Rules: keep every existing test, audit, sweep and QEMU scenario green;
Kani counts never drop. Shared files (root `Cargo.toml`, `README.md`,
`docs/roadmap.md`, `docs/completion-gaps.md`): re-read right before each
edit, touch only your own lines. Format only your crates (`cargo fmt -p`),
never repo-wide `treefmt`. Never `while pgrep -f ...` (it matches the
waiting shell); wait on a PID or a file. Never run Kani on a crate another
lane owns (scope your gate with `-p`; run the unscoped gate only with
`--fast`). Do not commit. Do not run benchmarks.
