# halos-eth (`eth`)

IEEE 802.3 and Internet-protocol codecs that every NIC driver, NIC model
and NIC test shares and no one vendor owns. A `spec` crate
(`docs/cohesion-pass-4.md` D1, finding C4): pure functions over bytes and
integers. The reflected CRC accumulator uses [`hw::crc32`](../../base/hw/src/crc32.rs).
No register access, waiting or `Hal` required.
`no_std`, no allocation, `#![forbid(unsafe_code)]`.

## Scope

| Module | What | Linux / standard |
|--------|------|------------------|
| `addr` | `MacAddr`: multicast, broadcast, zero, valid, locally administered; `%pM` display | `include/linux/etherdevice.h` |
| `crc` | `crc32_le(seed, ..)`, `ether_crc_le`, `ether_crc` (bit-reversed, for top-bit hash filters), `fcs` | `lib/crc32.c`, `include/linux/crc32.h`; 802.3 §3.2.9 |
| `link` | `Speed` (10 M … 10 G), `Duplex` | `include/uapi/linux/ethtool.h` |
| `pause` | `FcMode`; `advertise` (`mii_advertise_flowctrl`), `resolve_ieee` (`mii_resolve_flowctrl_fdx`, Table 28B-3), `resolve` (the Intel drivers' variant of 28B-3, `e1000_config_fc_after_link_up`) | `include/linux/mii.h`; 802.3 Annex 28B |
| `mii` | clause-22 register numbers and every `BMCR_`/`BMSR_`/`ADVERTISE_`/`LPA_`/`CTL1000_`/`ESTATUS_` bit with Linux's name; `phy_id`; clause-45-over-22 access (`mmd_indirect`) | `include/uapi/linux/mii.h`; 802.3 22.2.4, Annex 22D |
| `mmd` | clause-45 device addresses, EEE ability/advertisement registers and bits, 2.5G/5G/10GBASE-T advertisement | `include/uapi/linux/mdio.h`; 802.3 45.2 |
| `frame` | Ethernet II header, EtherTypes, 802.1Q TCI, tag insertion and lookup, frame writer | `include/uapi/linux/if_ether.h`, `include/linux/if_vlan.h` |
| `arp` | ARP for IPv4 over Ethernet; request frames and reply matching | RFC 826, `include/uapi/linux/if_arp.h` |
| `ip` | RFC 1071 sum and checksum, IPv4 header codec, UDP/TCP headers, pseudo-header L4 checksum, `ipv4_frame`/`udp_frame`/`tcp_frame` writers | RFC 791, 768, 793, 1071 |
| `rss` | Toeplitz hash, Microsoft's verification key `MS_KEY`, `indir_default` and the whole default table `indir_table`, `repeat_key` (52-byte X710/E810 keys), the little-endian dword packing every key and table register file takes (`le_dword`, `le_dwords`) and its inverse for models (`dword_byte`) | Microsoft RSS spec; `ethtool_rxfh_indir_default()`; `(u32 *)key` in `igb_write_rss_key()`, `rtl8169_store_rss_key()`, `i40e_config_rss_reg()` |

Users: `intel-eth`, e1000e, igb, igc, r8169, their models (which must
compute the CRCs, checksums and hashes the hardware computes), their tests
(frame builders) and the QEMU network scenarios (`harness/scenarios/src/arp.rs`).

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `addr` | T3 | Kani: `is_valid` ⇔ unicast ∧ non-zero for every address; proptest of every predicate against its definition |
| `crc` | T3 | Kani: `ether_crc` = bit-reversed `ether_crc_le`, FCS residue `0xdebb20e3` for every 2-byte frame; proptests: against an MSB-first model, incremental seeding, residue; the CRC-32 check value |
| `pause` | T3 | Kani: IEEE resolution symmetric for every pair of requested modes; Intel resolution never adds transmit PAUSE, `Full` iff both advertise and `Full` was asked, strict with no advertisement is `None`, for every 16-bit advertisement pair; proptests of the same; `advertise` against `mii.h` |
| `frame` | T3 | Kani: TCI round trip; proptests: header round trip, tag insert then read |
| `ip` | T3 | Kani: a stored checksum verifies for every 8-byte buffer; RFC 1071 worked example; a known IPv4 header; proptests: UDP/TCP frames verify end to end, `ipv4_frame` = `udp_frame`, sum commutativity |
| `arp` | T1 | proptest round trip; request/reply unit test |
| `rss` | T3 | Kani: `rss_dwords_round_trip` (packing and read-back of 16 symbolic bytes), `rss_indir_table_in_range`; the five IPv4 rows of Microsoft's verification table (with and without ports); proptests of GF(2) linearity, table round robin, pack/unpack, key repetition |
| `mii`, `mmd`, `link` | T0/T1 | generated from the Linux headers; spot-checked values |

Counts: 31 unit and property tests, 8 Kani harnesses (`scripts/kani.sh -p eth`).

## Performance

Everything is `const fn` or `#[inline]` and allocation-free. The CRC is
bitwise (no table): drivers hash six-byte multicast addresses on the
control path only; a model checksumming whole frames pays 8 shifts per
byte, which is irrelevant in simulation.

## Known gaps

* IPv6 headers and the IPv6 pseudo-header are not here yet (no driver
  checksum test needs them).
* `resolve` is the Intel drivers' reading of Table 28B-3, kept beside the
  standard one because three drivers share it; a non-Intel driver should
  use `resolve_ieee`.
* usb-ncm builds its own NTBs and passes Ethernet frames through; it does
  not need this crate today.
