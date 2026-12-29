# halos-usb-ncm

A pure, verified, `no_std` reimplementation of the Linux CDC-NCM host
driver (`drivers/net/usb/cdc_ncm.c`) over the USB core in
[`halos-usb`](../../../subsys/usb). No allocation, no `unsafe`, no locks, no
atomics. Dependencies: `halos-hw` and `halos-usb` only.

## Scope

| Area | Implemented |
|------|-------------|
| Wire (`wire/`) | NTH16/NTH32, NDP16/NDP32 headers and datagram pointer entries (encode/decode, both formats in one shape); the NTB parameter structure (GET_NTB_PARAMETERS reply, with Linux's zero-filled short reply) and the NTB input size; CDC functional descriptors (header, union, Ethernet, NCM) and `cdc_parse_cdc_header` (garbage skipping, first-union-wins, duplicate header/Ethernet/MDLM → error); class request codes and SETUP builders; notifications (NETWORK_CONNECTION, CONNECTION_SPEED_CHANGE); the `iMACAddress` hex decode (`hex2bin`). |
| Negotiation (`negotiate.rs`, `ncm.rs`) | `cdc_ncm_bind_common` / `cdc_ncm_init` / `cdc_ncm_setup` in Linux's order: SET_INTERFACE(data, 1) then (data, 0) unless `AVOID_ALTSETTING_TOGGLE`, GET_NTB_PARAMETERS (required), SET_CRC_MODE(off) when `NCAP_CRC_MODE`, SET_NTB_FORMAT when NTB32 is offered (32 with `PREFER_NTB32`, falling back to 16 on failure), `wNtbOutMaxDatagrams` fix-up, `max_ndp_size`, the 10 ms settle, SET_INTERFACE(data, 1), `cdc_ncm_find_endpoints` (data then control, `maxp != 0`), the MAC string (`usb_string` truncation to 12 characters), `cdc_ncm_update_rxtx_max` (rx clamp, SET_NTB_INPUT_SIZE only on change and failure-tolerant, tx clamp with the "too low" rule, the pad byte, `min_tx_pkt`), `cdc_ncm_fix_modulus`, `cdc_ncm_set_dgram_size` (GET/SET_MAX_DATAGRAM_SIZE when `NCAP_MAX_DATAGRAM_SIZE`), MTU / `max_mtu`, `cdc_ncm_change_mtu`, `cdc_ncm_select_altsetting` (`prefer_mbim`), the union / IAD data-interface rules, `cdc_ncm_update_filter` / `usbnet_cdc_update_filter`. |
| Quirks (`quirks.rs`) | `cdc_devs[]` (all 22 rows, Linux order) with the six `driver_info`s as data; `FLAG_*` and `CDC_NCM_FLAG_*` bit-compatible `flags!` sets; `Config::for_usb(vid, pid, &intf)`. |
| Tx (`tx.rs`) | `cdc_ncm_fill_tx_frame` with `cdc_ncm_ndp16`/`32` and `cdc_ncm_align_tail` into a caller-owned DMA buffer: NDP reserved after the NTH (or appended with `NDP_TO_END`), divisor/remainder/alignment padding zeroed, NDP room check with Linux's reserve, "won't fit" drop, NTB-full and max-datagram send reasons, a refused frame that leaves the NTB as it was (Linux also adds the padding for it, then sends the NTB at once), the short-packet rule (pad a large NTB to `tx_max`, else one byte off a packet boundary, else `URB_ZERO_PACKET` with `FLAG_SEND_ZLP`: `Ncm::transmit` sets `usb::TransferFlags::ZERO_PACKET`, one transfer, one completion), sequence numbers, statistics. |
| Rx (`rx.rs`) | `cdc_ncm_rx_fixup` with `cdc_ncm_rx_verify_nth16/32` and `_ndp16/32`: every check and its outcome (reject, skip NDP, end table), the 50-NDP loop bound, the sequence-glitch rule, statistics; yields `(offset, len)` per datagram, no copy. |
| Status (`status.rs`) | `cdc_ncm_status`: carrier with duplicate suppression, speed change in one packet or split over two (`EVENT_STS_SPLIT`), unexpected notifications. |
| Recovery (`ncm.rs`) | `After::from_status` (usbnet's `rx_complete`/`tx_complete` classes) and `Ncm::recover` under `usb`'s halt-on-error rule: `clear_halt` after a stall (`EVENT_RX_HALT`/`EVENT_TX_HALT`: cancel, CLEAR_FEATURE, host reset), throttle + host-side `reset_endpoint` after transaction errors, `reset_endpoint` alone after babble; `stop` (cancel), `unbind` (data altsetting 0). |

Linux files covered: `drivers/net/usb/cdc_ncm.c` (bind, init, setup,
rx/tx size handling, `fill_tx_frame`, `rx_fixup`, status, device table),
`include/linux/usb/cdc_ncm.h`, `include/uapi/linux/usb/cdc.h` (NCM and
CDC parts), `cdc_parse_cdc_header` from `drivers/usb/core/message.c`,
`usbnet_get_ethernet_addr`, the URB-status handling and
`THROTTLE_JIFFIES` of `drivers/net/usb/usbnet.c`, and
`usbnet_cdc_update_filter` from `cdc_ether.c`. `usbnet_generic_cdc_bind`
is not used by `cdc_ncm` (it parses only `cur_altsetting->extra`), so its
descriptor-location fallbacks are not applied here either.

Deliberate deviations, each documented where it happens:

* NTB16 caps `tx_max` at 65535 (Linux would truncate `wBlockLength`);
  `min_tx_pkt` is computed without Linux's `u16` truncation (identical
  for every `tx_max` below 65536).
* `prefer_mbim` defaults to false: Linux defaults it to true when the MBIM
  driver is built, and this workspace has none.
* The tx coalescing timer (400 µs hrtimer, `tx_timer_pending`) is the
  caller's: `Push::Queued { ready }`, `TxAggregator::timer_rearms` and
  `Timeouts::tx_timer` give it the rule and the interval.
* The first tx clamp uses `max_datagram_size = 0`, as Linux's does
  (`cdc_ncm_setup` sets the datagram size after it); this is Linux's
  behaviour, kept on purpose.

## Layout and ownership

```
src/lib.rs        crate docs: layers, ownership, concurrency, waiting, Lifecycle, wiring
src/wire/         ntb.rs params.rs cdc.rs   (pure codecs)
src/negotiate.rs  Limits::LINUX and the negotiation arithmetic
src/quirks.rs     cdc_devs[], InfoFlags, NcmFlags, DriverInfo
src/ctrl.rs       Config { usb, timeouts: Timeouts::LINUX, limits, info, flags, .. }, Config::for_usb, Params (flags resolved)
src/ncm.rs        Binding::detect, Ncm::bind and the control path, data-path submit calls, After, Ncm::recover
src/tx.rs         TxAggregator (sync)
src/rx.rs         RxParser, Datagrams (sync)
src/status.rs     LinkState (sync)
src/error.rs      hw::errors! vocabulary: Wait, Invalid, Unsupported, Fault (Disconnected, Transfer, Bind, Usb); ErrorExt
src/proofs.rs     Kani harnesses
tests/            ncm (scenarios), properties, send (Send + future sizes); common/mod.rs: world/world_with/bring_up, fast, Net
benches/          criterion data path against hw::NopHal + HostDma
```

The caller owns everything: the host and `usb::Device`, the `Ncm`
(plain `Copy` data, changed only by the control path), one
`TxAggregator` plus a few NTB buffers of `tx_max` bytes (one fills while
the others are on the bus), one `RxParser` plus receive buffers of
`rx_max` bytes, one `LinkState` and a notification buffer. Tx, rx and
status are separate values with no shared state, so each can live on its
own CPU; only the host is common, as for every class driver.

The driver never allocates. NCM inherently copies datagram bytes into
the NTB on transmit (Linux copies each skb into `skb_out` too); on
receive the datagrams are only addressed.

There is no PCI identity: `Config::for_usb(vendor, product, &intf)` is
the analogue of `for_pci`, keyed as Linux's `cdc_devs[]` is, and `None`
where the table does not bind.

### Execution model

* Bounds: the data path (`submit_rx`, `submit_status`, `transmit`,
  `RxParser::receive`, `LinkState::receive`) takes `B: hw::Barrier`; the
  control path takes `H: Sleep + Barrier + Diag` (what `usb`'s control
  messages need). The crate holds no `Mmio` or `DmaBuffer` type of its
  own: per-call buffers are generic `D: DmaBuffer`, and nothing is kept by
  value, so there is no `into_buffers`.
* No interrupt registers of its own (the function's events are host
  completions), so no `IrqHandle`/`take_irq`: the notification endpoint is
  read with `submit_status` and decoded by `LinkState::receive`.
* No lifecycle `State`: an `Ncm` exists only once `bind` returns and the
  data path is the caller's values, so there is nothing for `staged!` to
  name. Ignored results where Linux ignores them (the first altsetting
  toggle, SET_CRC_MODE, SET_NTB_INPUT_SIZE, GET/SET_MAX_DATAGRAM_SIZE,
  the packet filter) go through `hw::ignore` (an `Event::Ignored`).
* Quirks: `Config.info` and `Config.flags` (Linux's table and
  `drvflags`) are resolved once at bind into `ctrl::Params`
  (`toggle_altsetting`, `preferred_format`, `ndp_to_end`, `zero_packet`,
  `link_intr`, `filter`), kept in `Ncm::params`; code reads the values,
  the flags stay for display. Nothing is discovered at run time, so there
  is no `Detected`.
* The control futures are `Send` when the caller's types are
  (`tests/send.rs`, over `NopHal`, `HostDma` and a do-nothing host).
  Sizes (`size_of_val`, x86_64, that host): `Ncm::bind` 1032 bytes,
  `change_mtu` 408, `recover` 424, `unbind` 624.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::ntb` | T0 T1 T3 | proptests: NTH/NDP/DPE round trips per format, decoder totality on arbitrary bytes and offsets, `align_pad` against a model; Kani: `nth_roundtrip`, `ndp_and_dpe_roundtrip`, `ndp_frames_formula`, `align_pad_bounds` |
| `wire::params` | T0 T1 T3 | proptests: round trip, short reply zero-fill, input size forms; Kani: `ntb_parameters_roundtrip` |
| `wire::cdc` | T0 T1 T3 | unit tests (NCM function, garbage, duplicates, truncation, wrong lengths); the descriptor walk is `usb::DescriptorHeaders` in CDC mode (its own proptests and Kani harness are in `halos-usb`); proptests: header-walk totality, `cdc_header_walk_matches_linux` (garbage and truncation against a transcription of `cdc_parse_cdc_header`'s loop), MAC decode against `u8::from_str_radix`, notification round trip; Kani: `cdc_header_total`, `parse_mac_total` |
| `negotiate` | T0 T1 T3 | unit tests with Linux's numbers; proptests: rx/tx clamp bounds, pad and `min_tx_pkt`, `fix_modulus` remainder identity; Kani: `check_rx_max_bounds`, `check_tx_max_bounds`, `fix_modulus_sane`, `tx_datagrams_and_ndp_size` |
| `quirks`, `ctrl::Params` | T0 T1 T3 | table size, order and matching against `cdc_ncm.c`, bit values; Kani: `params_resolve` (every flag word resolves to exactly its values) |
| `tx` | T0 T1 T2 T3 | unit tests of Linux's byte layout (offsets, NDP, padding, short-packet byte, ZLP, `NDP_TO_END`, drop, refused frames); proptest `tx_into_rx_round_trip` (random device parameters and frames: every queued frame comes back in order, NTBs within `tx_max`, payload on the divisor/remainder boundary, short-packet rule); scenarios; Kani: `tx_push_in_bounds`, `tx_refused_push_changes_nothing`, `tx_finish_in_bounds` |
| `rx` | T0 T1 T2 T3 | unit tests of each check; proptests `rx_matches_linux_on_structured_ntbs` and `rx_matches_linux_on_bytes` against a line-by-line transcription of `cdc_ncm_rx_fixup` (a one-character mutation of the parser is caught); scenarios with every corruption the model can inject; Kani: `rx_verify_nth_total`, `rx_datagrams_in_bounds` |
| `status` | T0 T1 T2 T3 | unit test; scenarios (connect, speed, split speed change); Kani: `status_decode` |
| `ncm` (bind, control path) | T0 T2 | 19 scenarios against the model: Linux's request order, NTB32, NTB16-only devices, odd parameters (`dwNtbInMaxSize` below 2048 with SET_NTB_INPUT_SIZE refused, `dwNtbOutMaxSize` 2048, divisor 32 remainder 6, bad alignment, 8 datagrams, `wMaxSegmentSize` 9000), soft failures (format and input size stalls), hard failures (GET_NTB_PARAMETERS stall, refused data altsetting, missing union with and without IAD, bad MAC, no notification endpoint), link notifications, aggregation by count and by size, `NDP_TO_END` at SuperSpeed, `FLAG_SEND_ZLP` with `URB_ZERO_PACKET` (the function sees the NTB and one zero-length packet, the host one completion), oversized frames, malformed rx NTBs, bulk IN/OUT stalls with CLEAR_HALT, transaction errors through `Ncm::recover` (throttle and endpoint reset), unplug, vanished host, packet filter, MTU, unbind, sysfs-style `update_rxtx_max`; proptest `frames_through_the_model` (random frame sequences, NTB16/32, NDP placement, divisor and remainder: tx → model → loopback → rx) |
| Syncs, surprise removal (cohesion pass 4, P4-e) | T2 | `tests/audit.rs`: `probe::audit::sync` (and `fences`) over binding, aggregated NTBs sent and parsed back in loopback, and link notifications, at high and SuperSpeed, on the model host (which fences and rings a doorbell per transfer handed over, as an HCD does): clean, no finding. `tests/gone.rs`: `ModelHost::vanish_after(k)` for every host operation of enumeration, bind, a sent NTB, a received one and a notification: every run ends `Gone` (a data-path completion reporting the host gone must also classify as `After::Stop`), none panics or hangs |

Counts: 36 unit tests (15 of them proptests), 27 integration tests (19
scenarios, 4 properties, 1 `Send` check, 2 audit, 1 removal sweep; 24
before Phase 4 of cohesion pass 4); all pass under `cargo nextest run -p
halos-usb-ncm`. The model's independent checks of host NTBs (alignment,
remainder, datagram limit, sequence) report nothing in any scenario or
property run, which cross-checks Linux's alignment arithmetic against the
NCM specification's statement of it.

T0: `#![forbid(unsafe_code)]`, clippy pedantic clean, builds for
`wasm32-unknown-unknown` and `x86_64-unknown-none`.

Kani (`scripts/kani.sh -p halos-usb-ncm`): 18 harnesses in `src/proofs.rs`, all verified (listed in the table above). `tx_push_in_bounds` and `tx_finish_in_bounds` each take one step from any state of the aggregator, with any parameters for up to two datagrams, so they cover any number of frames and any order of calls. `tx_refused_push_changes_nothing` shows that a frame that is not queued leaves the open NTB as it was. `rx_datagrams_in_bounds` takes one step from any state the parser can be in, over a transfer of any length whose bytes are all unknown, and shows that the steps end: that covers every chain and offset in both formats. What the steps yield is compared with Linux by the `rx_matches_linux_*` proptests. `cdc_header_total` takes one step with any descriptor of up to 24 bytes, which reaches every kind the parser knows; the walk between the steps is proved in `halos-usb`.

The model (`halos-usb-model::ncm::NcmFunction`, a `ClassFunction`) is
written from NCM 1.0 / CDC 1.2 / ECM 1.2: an IAD (optional), the
communication interface with header, union (optional), Ethernet and NCM
functional descriptors and an interrupt notification endpoint (optional,
any max packet size: 8 splits SPEED_CHANGE), the data interface with an
empty altsetting 0 and the bulk pair on altsetting 1; every class request
NCM defines, gated by the capabilities and the spec's rules (SET_NTB_FORMAT
only in altsetting 0, SET_NTB_INPUT_SIZE within `[2048, dwNtbInMaxSize]`,
datagram size within `wMaxSegmentSize`); altsetting 0 resets the data
state, altsetting 1 sends SPEED_CHANGE then NETWORK_CONNECTION. Host NTBs
are decoded with this crate's `wire` module and checked independently;
the NTBs it sends are built byte by byte. Faults: stalls of
GET_NTB_PARAMETERS / SET_NTB_FORMAT / SET_NTB_INPUT_SIZE, a refused data
altsetting, bulk IN/OUT stalls, five kinds of corrupted IN NTB, raw NTB
injection, plus the device-level `DeviceFaults` and host `vanish()`.

QEMU has no CDC-NCM device (`usb-net` is CDC-ECM/RNDIS), so this crate is
model-only: there is no `boot-qemu` scenario.

## Performance

`cargo bench -p halos-usb-ncm --bench datapath`, release profile, against
`hw::NopHal` with `HostDma` memory, a 16 KiB NTB16 with Linux's
default high-speed parameters.
Measured before cohesion pass 4 and not re-run since:

| Bench | Time | What |
|-------|------|------|
| `tx_push_64` | 9.7 ns / datagram | copy a 64-byte frame into the NTB with alignment and NDP bookkeeping, plus 1/40 of the finish (NDP, NTH, pad to `tx_max`) |
| `tx_push_1514` | 25.9 ns / datagram | the same for a full-size frame (10 per NTB, finish amortised) |
| `tx_finish_small` | 36.1 ns | push one 64-byte frame and close the NTB (NDP write, short-packet rule, NTH, `sync_for_device`) |
| `rx_parse_64` | 182 ns / NTB = 4.5 ns / datagram | `RxParser::receive` (sync, fence, NTH checks) and the offsets of 40 datagrams |
| `rx_parse_1514` | 30.3 ns / NTB = 3.0 ns / datagram | the same for 10 full-size datagrams |
| `status` | 7.4 ns | a NETWORK_CONNECTION notification from DMA memory to a carrier change |

The receive side never touches payload bytes; the transmit side's cost
is dominated by the copy and, for full NTBs, by zeroing the pad to
`tx_max` that Linux also writes.


Numbers from one run on the development machine; they move a few percent
run to run. The per-transfer cost of the host underneath is
`halos-xhci`'s.

## Integrating

```text
config  = enumerate::configure(&mut host, hal, &usb, &mut dev, &mut scratch).await?
cfg     = Config::for_usb(vid, pid, &comm_intf)?            // cdc_devs[]
binding = Binding::detect(&cfg, &config)?                 // from config.raw(); any raw size R
ncm     = Ncm::bind(&mut host, hal, &cfg, &mut dev, &config, &binding, &mut alts, &mut scratch).await?
ncm.set_packet_filter(&mut host, hal, &cfg, &dev, Ncm::packet_filter(false, false)).await?
tx = ncm.tx_aggregator(&cfg)?; rx = ncm.rx_parser(&cfg); link = ncm.link_state();
ncm.submit_status(..); ncm.submit_rx(..) per rx buffer

xmit:  match tx.push(&mut ntb_buf, frame) { Queued{ready:false} => arm Timeouts::tx_timer,
         Queued{ready:true} | timer => ntb = tx.finish(&mut ntb_buf)?; ncm.transmit(.., &ntb, token),
         Full => finish + transmit, push again,  Dropped => tx_dropped++ }
rx:    for d in rx.receive(hal, &rx_buf, c.transferred)? { deliver rx_buf[d.offset..][..d.len] }
irq:   link.receive(hal, &notify_buf, c.transferred) -> Carrier / Speed
poll:  loop { p = host.poll(hal); take every completion (take_completion per endpoint);
         if p != Polled::Backpressure { break } }   // a full host queue: drain, poll again
error: a = After::from_status(&c.status); if a == Stop { stop } else { ncm.recover(.., ep, a).await?; resubmit }
       // usb's halt-on-error rule: stall -> clear_halt, transaction error -> throttle + reset_endpoint,
       // babble -> reset_endpoint; the transfers queued behind the failed one then resume
```

## Known gaps

* MBIM (`cdc_mbim.c`) and the Huawei NCM front-end (`huawei_cdc_ncm.c`,
  which sets `NDP_TO_END`; the flag itself is implemented and tested).
* CRC-appended datagrams (Linux never enables them), the 8-byte
  SET_NTB_INPUT_SIZE form (Linux sends 4 bytes), multicast filter lists
  (Linux takes every multicast), GET/SET_NET_ADDRESS.
* Suspend/resume and `manage_power`; the low-memory tx fallback
  (`tx_low_mem_*`: there is no allocation to fail).
* Several NDPs per tx NTB (Linux uses one signature, so one NDP).
* No QEMU scenario (no emulated NCM device) and no T4 trace comparison.
