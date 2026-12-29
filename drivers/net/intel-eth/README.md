# halos-intel-eth

The register-level logic Intel's e1000e, igb and igc Ethernet drivers share
(and what of it ixgbe reuses: the advanced descriptors, `EERD`, the
filter and RSS encodings, the statistics tables),
written once. Linux implements each of these three times
(`drivers/net/ethernet/intel/{e1000e,igb,igc}`); here a driver composes them.
A *family* crate (`docs/cohesion-pass-4.md` D1): `no_std`, no `unsafe`, no
allocation, depends on `hw` and `eth` only, and only those three drivers
depend on it. Generic IEEE 802.3 pieces (MAC addresses, the Ethernet CRC,
pause resolution, MII registers, the Toeplitz hash) are `eth`'s.

## Scope

| Module | Contents | Linux |
|--------|----------|-------|
| `regs` | the shared registers and bitfields (`MDIC`, `EERD`/`EEWR` and the I225's moved pair, the common `EECD` bits, `SWSM`, `SW_FW_SYNC` masks, `RAL`/`RAH` with both ranges, `MTA`, `VFTA`, `RETA`, `RSSRK`, `MRQC`) as one `hw::regs!` map, `INTEL_ETH` | `e1000_regs.h`, `e1000_defines.h` (e1000e, igb), `igc_regs.h`, `igc_defines.h` |
| `mdic` | `Mdic<V>`: one clause-22 read or write (opcode, `READY` wait, `E` check), optional settle before the first look (igc), and e1000e's additions: the `REGADD` echo check, retries after a failure (never for a gone device) and the 82579's pause after each transaction | `e1000e_read_phy_reg_mdic()`, `igb_read_phy_reg_mdic()`, `igc_read_phy_reg_mdic()` and the writes |
| `nvm` | `Eerd<V>`: `EERD`/`EEWR` word transactions over a caller-chosen register; `check_range`; `checksum_of`/`checksum_word`; the station address from `RAR[0]` or NVM words; shared NVM word addresses | `*_read_nvm_eerd()`, `igb_write_nvm_srwr()`, `*_validate_nvm_checksum_generic()`, `e1000_read_mac_addr_generic()` |
| `sem` | `Semaphore<V>`: `SWSM.SMBI`/`SWESMBI` with the three `SMBI` policies (fail; I210/I225 clear-once; 82571 tolerate-and-count `smb_counter`), `SW_FW_SYNC` acquire/release bounded by a `Bound`, the `EECD.REQ`/`GNT` grant and its SPI-terminating release | `e1000_get_hw_semaphore_82571()`, `igb_get_hw_semaphore()`, `_i210()`, `igc_get_hw_semaphore_i225()`, `*_acquire_swfw_sync_*()`, `e1000e_acquire_nvm()`, `igb_acquire_nvm()` |
| `filters` | `RAR` words and the flushed two-write program, the multicast hash (`mc_filter_type`, any table size), the MTA shadow and its highest-first write, `VFTA` index and the I350 ten-write | `e1000_hash_mc_addr()`, `*_rar_set()`, `*_update_mc_addr_list()`, `*_write_vfta()` |
| `fc` | `FlowControl` (`struct e1000_fc_info` with `requested: Option<FcMode>`, `None` = from the NVM), the Intel pause advertisement (full advertises both bits), the NVM pause word, the `FCRTL`/`FCRTH` values | `*_set_fc_watermarks()`, `*_set_default_fc()`, `*_phy_setup_autoneg()` |
| `desc` | the advanced Tx context/data and Rx read/write-back descriptors as one superset codec for igb and igc (launch time, Qbv "first", timestamp register and timer); checksum verdict with the 82576 SCTP erratum; RSS and packet types | `union e1000_adv_tx_desc`, `union igc_adv_tx_desc`, `union *_adv_rx_desc`, `igb_rx_checksum()` |
| `itr` | adaptive interrupt moderation: latency ranges, `set_itr`, `update_ring_itr` (with a `moderated` flag where igb says "gigabit" and igc "not 10/100"), the `EITR` interval and initial value | `igb_update_itr()` = `igc_update_itr()`, `*_set_itr()`, `*_update_ring_itr()`, `*_write_itr()` |
| `rss` | key words, the default table, `RETA` packing per layout (82575 bits 7:6, 3-bit, 2-bit), the inverse for models, `MRQC` hash fields and mode | `*_write_rss_key()`, `*_write_rss_indir_tbl()`, `*_setup_mrqc()` |
| `stats` | the clear-on-read statistics block (`CRCERRS`..`LENERRS`, `SCVPC`), the base and 82575 clear lists, `HwStats`/`NetStats` accumulated through a family's `reads!` tables (igb, igc; e1000e not yet, see its README); `Read<S = HwStats>` and `reads![in S; ..]` + `accumulate` let a family with its own counter struct use the same tables (ixgbe) | `e1000_clear_hw_cntrs_base()`, `igb_clear_hw_cntrs_82575()`, `igb_update_stats()`, `igc_update_stats()` |

### Errors: the driver's own

A shared protocol runs inside a driver's control path, so its errors *are*
the driver's. `Mdic<V>`, `Eerd<V>` and `Semaphore<V>` are generic over the
driver's `hw::errors!` vocabulary `V` and return `hw::Error<V>`: `?` needs no
conversion, and an `Event::Waited` from an `MDIC` wait in igb reads
`igb: wait MdicReady …`. A vocabulary qualifies (`intel_eth::Vocab`, blanket
impl) when its `Wait`, `Invalid` and `Fault` take `intel_eth::{Wait, Invalid,
Fault}` by `From`; a driver gives each a same-named variant and writes three
small `From` impls (orphan rules forbid converting into `hw::Error<_>`
directly). The values hold only their bounds, copied from the driver's
`Timeouts` at attach, and are `Copy`. Semaphore failures are
`Error::Timeout { waiting_for: SwsmSmbi | SwsmSwesmbi | SwFwSync | NvmGrant }`
rather than Linux's undifferentiated `-E1000_ERR_SWFW_SYNC`.

### Test helpers

No `testing` feature: a family crate may not depend on `sim` (std), the
helpers that need a simulation are typed on each driver's queues, and the
sim-free ones are spec codecs (`eth::frame`, `eth::arp`, `eth::ip` build test
frames; `eth::rss::toeplitz` computes model hashes). The models share this
crate's `desc`, `rss::reta_queue` and `filters` directly.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `desc` | T3 | Kani: data and context descriptors round-trip for every field value and classify (`tx_data_roundtrip`, `tx_context_roundtrip`), TSO lengths partition the header, read descriptors never show `DD` (whatever the header address), `RssType` round-trips, the checksum verdict follows `igb_rx_checksum()`; proptest round-trips |
| `filters`, `fc`, `nvm`, `mdic` encodings | T3 | Kani: RAR words and NVM words round-trip the address with `AV` iff non-zero, the multicast hash stays in 32/64/128-word tables and equals Linux's formula, `VFTA` index injective, watermarks only with Tx pause, the Intel advertisement and its resolution, the NVM range check is exactly interval containment, `EERD`/`EEWR`/`MDIC` commands carry their fields; the MDIC retry policy (`mdic_retry_policy`); proptests |
| `itr`, `rss` | T3 | Kani: no movement without traffic, `set_itr` lands on a rate, `update_ring_itr` ≤ 1500 and honours the conservative floor, `EITR` interval never zero, `MRQC` fields and mode, `RETA` byte placement; proptests (`reta_queue` inverts `reta_words` per layout, default table monotone) |
| `mdic`, `nvm::Eerd`, `sem` protocols | T2 | exercised end to end by the igb scenario tests (MDIC never ready and error, `EERD` never done, firmware holding `SW_FW_SYNC`, stuck `SWSM`, slow MDIC/EERD) against the 82576 model; adopted by igc and e1000e (e1000e through its 82574L model: offset check and errors); unit tests of retry, retry exhaustion, no retry when gone and the offset check over a scripted `MDIC` |

Counts: 31 unit tests (proptests included), 2 doctests, 21 Kani harnesses
(`scripts/kani.sh -p intel-eth`, all green).

## Known gaps

* e1000e's `EXTCNF_CTRL` semaphores (`MDIO_SW_OWNERSHIP`, `SWFLAG`) and the
  ICH flash NVM stay in e1000e; they are not `SWSM`.
* No protocol emits a log line: what Linux logs on these paths (`MDI Error`,
  `SMBI bit is set`) is the labelled `Event::Waited`/`Error` instead.
