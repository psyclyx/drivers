# halos-ipa

Qualcomm IPA 4.11 and 5.5 wire formats. The crate has no device or allocator and
takes no references to live descriptors. All wire words are little-endian.
The caller checks mapping ownership, synchronizes DMA and sequences updates
against live traffic.

## Interface

- `command` encodes and parses all fourteen immediate command opcodes
  for this generation. Place the opcode in the GSI descriptor and point it
  at the bytes returned by `Payload::bytes`. Local command addresses include
  the SRAM reservation. A zero-length region may only omit one half of a
  filter or route initialization. `Command::decode` accepts canonical payloads.
- `rule` packs filter masks and header pointers, emits and validates lists
  of classifier rules and selects hardware equation slots. Input values and
  masks are host integers. IPv6 word arrays have the most significant word
  first. Empty predicates emit a wildcard. Keep external memory aligned to
  `rule::BLOCK` and reserve the hardware prefetch margin for local rules.
- `context` appends aligned templates and writes processing records for
  Ethernet, L2TP and DSCP. The caller chooses the protocol-specific offsets.
- `nat` encodes and reads NAT44 entries, indices, PDN metadata and IPv6
  tracking state. `command::Update::new` checks half-word bank writes.
  Hashing, collision chains and checksum deltas belong to the table manager.
- `status` separates LAN data, foreign status, tagged completion and
  fragmentation records. `Format::records` includes the alignment and
  optional eight-byte trailer in each span. A parse error terminates that
  aggregate. Check `Status::deliver` before forwarding packet bytes.
- `rule::v5` and `status::v5` hold the two records IPA 5.5 changed. Rule
  headers have eight-bit priorities, endpoints and tables plus an aggregation
  close bit. The filter bitmap starts at bit zero. `status::v5::read` returns
  the common `Status`, and `Format::split_v5` walks a stream of them. A tag has
  36 bits. Rules with an extension half-word (TTL, QoS, ingress policing) are
  rejected, and `Command::Packet` still names endpoints 0 to 31 only.
- `stats` locates packed quota, drop, tethering and filter/route counters
  from the enabled endpoints. The tethering initializer emits sparse row
  headers and clears the counter array.

## Sources and verification

The field layouts follow
[Linux command definitions](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_cmd.c),
[receive processing](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_endpoint.c)
and [the downstream hardware interfaces](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipahal)
in `ipahal_i.h`, `ipahal_fltrt_i.h`, `ipahal_fltrt.c`,
`ipahal_nat_i.h` and `ipahal_hw_stats_i.h`.

Thirty-one tests exercise independent word vectors, all equation slots,
sparse tables, aggregate bounds, canonical decoding and nine property
suites. Twelve Kani harnesses cover DMA and table limits, rule layout,
counter encoding, NAT updates, tags and aggregate spans. The wire tests
also run under Miri. The companion controller supplies simulated DMA and
MMIO integration. Physical hardware verification is outstanding.
