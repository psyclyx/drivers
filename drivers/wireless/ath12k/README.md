# halos-ath12k

The data path formats of Qualcomm's Wi-Fi 7 client chips: Peach (WCN786x) and
QCC2072. Pure codecs, no rings and no registers yet. The PCIe transport of
these chips (MHI boot, QMI, Copy Engine, HTC) is `halos-ath11k`.

| Module | Linux files (`drivers/net/wireless/ath/ath12k`) |
|--------|--------------------------------------------------|
| `desc` | `wifi7/hal_desc.h`, `wifi7/hal_tx.c`, `wifi7/hal_rx.c`, `wifi7/dp_tx.c` |
| `rx` | `wifi7/hal_qcc2072.c`, `wifi7/hal_rx_desc.h` |
| `reo` | `wifi7/hal_rx.c`, `wifi7/dp_rx.c` |
| `htt` | `dp_htt.c`, `wifi7/dp_rx.c` |
| `wmi` | `wmi.c`; the vendor's `wma` for the interface's power limit |

## Verification

| Component | How |
|-----------|-----|
| buffer addresses, ring entries, peer events, queue updates | Kani: round trip, any input |
| all formats | unit tests against words from the headers |
| extended WMI commands | proptest: short buffers and wrong lengths are refused |

## Known gaps

- The SRNG setup of the data path's rings, buffer replenishment and the
  handling of the rings themselves are the caller's.
- The WMI init command and the merge of the service ready events.
- One link per peer; no multi-link operation, no monitor mode.
- No model of the chip.
