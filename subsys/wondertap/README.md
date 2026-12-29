# halos-wondertap

Google Wonder v1 virtual soft-MAC, vendor interface and independent
basic service set (IBSS) data. The host owns regulatory authorization,
radio resources and security. This layer has no singleton, Linux
network-device dependency or allocation.

| Linux source | Coverage |
| --- | --- |
| `wlan/wonder/main.c` and `include/wonder/wondertap.h` | Compatible version indices, capability layout, rate profiles, vendor binding |
| `nl80211_ven_cmd.c` and `wondertap.c` | Cached profile, rate checks, startup retries, live changes and teardown |
| `mac80211.c` | Soft-MAC negotiation, data headers, transmit metadata, A-MSDU queue delay, radiotap and IBSS filtering |
| `bcm4390/dhd_linux_rx.c` | Ordered single, first, intermediate and last receive completions |

## Integration

1. Supply the allowed provider and a complete `Profile` with an
   independently generated local unicast address. Approve the country
   and exact channel before use. `Capabilities::select` intersects
   optional features with the provider report. The cached fixed
   settings supply a preamble ceiling during rate adaptation.
2. Bind the virtual and physical interfaces on the same serialized
   owner. Resolve coexistence using the advertised bits. Keep the
   radio awake and scans quiescent across `Controller::start`,
   active traffic and `stop`. The provider keeps firmware operations
   resumable and confirms rollback before reporting a rejection.
3. Use `change` only for live operations supported by the provider.
   Call `resume` with that same provider after cancellation or a
   transport timeout. A rejected open consumes a retry only with a
   definitive retry indication. No duplicate command follows loss of
   a firmware reply. `after_reset` discards bookkeeping after external
   teardown including DMA isolation.
4. Use `transmit` for local QoS data. Supply LLC/SNAP for Ethernet II,
   or form a complete aggregate with `wlan::frame::AggregateBuilder`.
   Apply per-peer and provider limits in addition to the protocol
   limits. Use `Batch::remaining` from the first enqueued packet.
   Providers accepting whole packets can prepend `Tx::prefix`. Native
   providers can place `Tx::header` directly in a descriptor. Keep the
   matching body mapping live until the real device completion.
5. Give each RX queue a `Receiver` with scratch for the largest
   permitted segmented packet. A single complete packet borrows the
   original bytes. Use `with_fcs` for firmware always including a
   trailing FCS. Pass the binding captured for those buffers and
   discard interrupted chains on queue loss or reset. The receiver
   checks indicated or computed FCS, BSSID, channel, addresses,
   direction and every clear subframe before delivery. Host security
   policy must authorize each peer. Protected frames require external
   verification, replay checking and decryption before `authenticated`.
6. Drain and delete the binding's queues before `stop`. A provider
   must assign a new generation to a subsequent binding.

## Verification

| Tier | Evidence |
| --- | --- |
| T0 | no_std, bare metal, wasm32, docs and clippy |
| T1 | Version and profile checks, rate limits, addresses, split positions, packet corruption, A-MSDUs and FCS |
| T2 | Two virtual peers, live commands, rollback and cancellation, removal at every provider call |
| T3 | Three Kani proofs for sequence wrap, HT stream ranges and capability extraction |

Twenty tests including three properties also pass Miri with four cases per property. `wondertap_wasm_demo` runs
two interfaces and exchanges QoS data. The 64-bit debug futures over
the model occupy 304, 272, 312 and 304 bytes for start, resume, change
and stop. Criterion builds TX and receive/FCS benchmarks. No timings
recorded.

## Scope

The v1 IBSS path uses 2.4 and 5 GHz with HT, VHT or HE. Regulatory
decisions, key management, peer discovery and raw management frame
handling remain with the host or authorized firmware. Timed hopping,
custom retry limits, station tables, promiscuous capture and unrelated
network roles are outside this path. Provider capabilities describe
available features independently of host support. The peer model
implements control and packet framing without RF timing or cryptography.
