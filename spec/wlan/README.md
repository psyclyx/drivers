# halos-wlan

Shared IEEE 802.11 byte codecs and channel arithmetic. The crate is
`no_std` and allocation-free. It depends on `hw` for `ByteSource`.

## Scope

| Module | Operation |
|---|---|
| `channel` | Exact frequency conversion in the 2.4, 5 and 6 GHz families, primary location, 20 through 320 MHz channel geometry including 80+80 MHz and EHT puncturing |
| `ie` | Checked information element iteration, extended IDs, fragmentation, borrowed pieces, reassembly and encoding |
| `p2p` | Wi-Fi Direct device and Group Owner negotiation elements, peer and operating-channel checks, negotiation request, response and confirmation |
| `rsn` | Group cipher, pairwise suites, AKMs, management protection flags, PMKID list, group management suite and association request body |
| `frame` | MAC header lengths, four DS address combinations, QoS, sequence fields, beacon and probe responses, clear MSDUs, A-MSDU validation and building, LLC/SNAP conversion |
| `radiotap` | v0 metadata and extended bitmaps, vendor namespaces, TLVs, TSFT, channel, power, HT/VHT/HE rates, aggregation, data padding and FCS |

## Linux files covered

The reference points are `include/linux/ieee80211.h`, channel and header
helpers in `net/wireless/util.c`, `net/wireless/chan.c` for channel geometry
and `net/wireless/scan.c` for fragment handling. Radio metadata follows
`include/net/ieee80211_radiotap.h`, `net/wireless/radiotap.c` and
`net/mac80211/rx.c`. Aggregation follows `net/mac80211/tx.c`. The
Wi-Fi Direct formats follow AOSP `external/wpa_supplicant_8/src/p2p/`
`p2p_go_neg.c` and `p2p_build.c`.

## Layout and ownership

Parsers borrow input. Builders and defragmentation write to caller-owned
slices. Frames exclude FCS and hardware padding. Suite selectors are
four-byte network-order values and RSN counts use little endian.

## Integrating

Convert frequencies or channel numbers to `Channel`, then validate the
whole `Definition`. Keep the caller's regulatory and device restrictions
in force. Walk information elements via `Elements`. For long elements use
`Element::parts` or `Element::copy`. Supply a complete RSN body to
`Rsn::parse`, excluding the IE header. Aggregate iteration is available
only after all subframe lengths have been checked. `AggregateBuilder`
adds alignment before each new subframe. `radiotap::Packet::parse`
separates the MAC header, payload and reported FCS. Check
`Status::corrupt` before delivering data. The decoder skips unknown
vendor records and TLVs by length and rejects unknown fixed fields.
`Status::encode` writes an aligned v0 header up to `MAX_HEADER` bytes
for drivers with separate receive descriptors. Supply the complete
MAC frame and any indicated padding and FCS after this header.

For Wi-Fi Direct, check the known peer in a discovery result with
`p2p::discovery`. After mutual approval, choose one allowed 20 MHz
operating channel. `Action::request` and `Action::response` bind an
offer to the approved device. `Message::parse` validates the Public
Action body and reassembles up to 512 bytes per vendor format. Match
the enclosing source address, destination and BSSID in the transport.
A zero status is required to advance. Use `Action::confirm` for a
matching response, then `confirmed` after successful transmission.
The responder verifies the received confirmation with `accepted`.
The result contains the elected owner, peer interface, SSID and channel.
Provisioning and link authorization remain separate.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Crate | T0 | Bare metal and wasm32 builds, unsafe forbidden, docs and clippy |
| Arithmetic | T3 | Seven Kani harnesses for exact channel inversion, puncturing, header sizes, radio padding, encoded extent, owner election and disjoint channel bits |
| Codecs | T1 | Fourteen examples and six properties covering fragmentation, malformed frames, unknown suites, encapsulation and channel assignments |
| Wi-Fi Direct | T1 | Four examples and two properties cover both peers, refusal, mismatched groups, split elements, invalid methods, truncated fields and tie breakers |

All 26 tests passed natively and under Miri with four cases per property.

## Known gaps

No sub-GHz or directional multi-gigabit bands, regulatory database,
key handling, decryption, reassembly of fragmented MPDUs or mesh header
decoding. Wi-Fi Direct supports the push-button method selector for
new groups on 2.4 and 5 GHz global operating classes. Policy, peer
consent, persistent groups and provisioning are outside the codec. Radio metadata leaves CRC verification to the caller. The RSN parser requires explicit group, pairwise and AKM fields.
The frame converter accepts complete clear data frames. Protected data
requires prior processing by the caller.
