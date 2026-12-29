# halos-libie

The admin queue protocol Intel's 40G (i40e) and E800 (ice) Ethernet
controllers share, written once: Linux's
`include/linux/net/intel/libie/adminq.h` plus the control queue code that
`i40e_adminq.c` and `ice_controlq.c` each carry a copy of. A *family*
crate: `no_std`, no `unsafe`, no allocation, depends on `hw` only, and only
`i40e` and `ice` depend on it (iavf and idpf would too).

## Why a new family crate and not `intel-eth`

`intel-eth`'s charter is the e1000 lineage (e1000e, igb, igc, and what
ixgbe reuses): `MDIC`, `EERD`, `SWSM`, the advanced descriptors. None of
that exists on i40e or ice, and nothing here exists on those. Linux draws
the same line (`libie` serves i40e/ice/iavf/idpf only). One crate per
generation keeps each charter one sentence, keeps the AdminQ out of the
e1000-generation drivers' dependency graph, and names the crate after the
Linux library a reader will look for.

## Scope

| Module | Contents | Linux |
|--------|----------|-------|
| `desc` | `Desc` (the 32-byte descriptor: encode/decode, parameter accessors, `direct`, `indirect`, `with_buffer`, `reads_buffer`), `AqFlags`, `AqRc` (every `libie_aq_err`, low byte only), `DESC_SIZE`, `LG_BUF`, `MAX_BUF_LEN` | `struct libie_aq_desc`, `LIBIE_AQ_FLAG_*`, `enum libie_aq_err`, `libie_aq_str()` |
| `opc` | the generic opcodes (Get Version, Driver Version, Queue Shutdown, Request/Release Resource, List Function/Device Capabilities) | `enum libie_adminq_opc` |
| `cq` | `ControlQueue<D, V>`: the send ring + one command buffer and the receive ring + its event buffers in two caller buffers, over a `CqRegs` value (ten registers from the driver's map); `start`/`stop`, `is_alive`, `critical`, `take_errors`; sync `submit`/`poll`, `stage` (a buffer built in place), `abandon`, `response` (a `ByteSource` window), `receive` (closure over the event and its message) and `next_event` (copy out), `has_event`, `state`; the `async` `command` wrapper (submit, poll under a `Bound`, critical vs. slow on a timeout). `CqLen`, `Geometry` (ring lengths, buffer sizes, alignment, the `Response` rule), `Data` (none, write, read, generated, staged) | `i40e_init_asq/arq()`, `i40e_config_asq/arq_regs()`, `i40e_asq_send_command()`, `i40e_clean_asq()`, `i40e_asq_done()`, `i40e_clean_arq_element()`, `i40e_shutdown_asq/arq()`, `i40e_check_asq_alive()`; `ice_init_sq/rq()`, `ice_cfg_cq_regs()`, `ice_sq_send_cmd()`, `ice_clean_sq()`, `ice_sq_done()`, `ice_clean_rq_elem()`, `ice_shutdown_sq/rq()`, `ice_check_sq_alive()`, `__ice_clean_ctrlq()`, `ice_ctrlq_pending()` |
| `caps` | `Elem` (one capability record), the `LIBIE_AQC_CAPS_*` ids both drivers read, `elems_in`, `list`, `count` | `struct libie_aqc_list_caps(_elem)` |
| `res` | Request/Release Resource builders, the resource ids and access types, `timeout`, `Grant` and `grant` (the global config lock's status field) | `struct libie_aqc_req_res`, `i40e_aq_request_resource()`, `ice_aq_req_res()` |
| `ctx` | `Field`, `set_bits`/`get_bits` (little-endian bit strings, total: widths clamp to 64, bits past the buffer drop), `field_mask`, `table_is_disjoint` | `i40e_write_byte/word/dword/qword()`, `pack_fields()` with `QUIRK_LITTLE_ENDIAN \| QUIRK_LSW32_IS_FIRST` |

### Errors: the driver's own

As in `intel-eth`: `ControlQueue<D, V>` is generic over the driver's
`hw::errors!` vocabulary and returns `hw::Error<V>`. A vocabulary
qualifies (`libie::Vocab`, blanket impl) when its `Wait`, `Invalid` and
`Fault` take `libie::{Wait, Invalid, Fault}` by `From`; each driver maps
them onto its existing variants (i40e: `AdminCommand`, `AdminBusy`,
`NotReady(Step::AdminQueue)`, `AdminQueueFull`, …; ice: `Command`,
`CommandInFlight`, `QueueDown`, `QueueFull`, …), so its errors, labels and
`Event::Waited` lines read as before. `error::Standalone` is libie's own
vocabulary for tests and tools.

### Where the drivers differed, and what the queue does

The two Linux implementations are one protocol; the two Rust ports had
drifted in details. One behaviour was kept per point, the Linux one where
the drivers agree, and the one difference Linux itself has is a field:

* **Response length** (`Geometry::response`): i40e copies the whole buffer
  sent (`Response::Sent`: an `ENOMEM` capability answer's `datalen` is the
  size firmware wants, read by the retry); ice copies `datalen` and fails
  past the buffer (`Response::Written`, `Fault::ResponseTooLong`).
* **Alignment** (`Geometry::align`): i40e page aligns
  (`I40E_ADMINQ_DESC_ALIGNMENT`), ice 64 bytes.
* **Reclaim**: a consumed send descriptor is zeroed (`memset` in both
  `i40e_clean_asq()` and `ice_clean_sq()`; the ice port had skipped it).
* **Critical check** on a timeout: both length registers (`ARQCRIT` or
  `ATQCRIT`, as `ice_sq_send_cmd()`; the i40e port read `ATQLEN` only).
* **`is_alive`**: started, not all ones, and length and enable as programmed
  (`ice_check_sq_alive()`; i40e checked the enable bit).
* **Receive head past the ring**: `Fault::HeadOverrun` (the i40e port
  returned "no event", which would never advance).
* **Gone during `poll`**: the command is over (no longer in flight).

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `desc` | T3 | Kani `aq_descriptors_round_trip` (every 32 bytes), `desc_roundtrips` (every field), `aq_return_codes_strip_the_high_byte`, `return_codes_roundtrip`, `aq_buffer_addresses_round_trip` (`indirect` + address: `BUF`, `LB` exactly past 512), `buffer_descriptors_carry_address_and_size` (`with_buffer`, `SI` kept); proptests; layout unit test against `struct libie_aq_desc` |
| `ctx` | T3 | Kani `set_bits_writes_exactly_the_field` (lsb < 64, width 1..=64 in 16 bytes), `set_get_roundtrip_and_isolation` (byte-level isolation in 8 bytes); proptests: `set_bits` equals i40e's typed load/mask/store, bit-by-bit model, bits past the end dropped; overlapping tables caught |
| `res` | T3 | Kani `resource_grants_follow_ice_aq_req_res`; unit tests of layouts and grants |
| `caps` | T1 | proptests (records round-trip at any index, `elems_in` never past the buffer); unit test of the list command |
| `cq` | T3/T1/T2 | Kani `valid_geometries_fit`; unit tests over `ArrayMmio` + `HostDma` (geometry and alignment, register programming and posting, one command at a time and completion on head, reclaim and zeroing, both response rules, staged and generated buffers, abandoned commands filling the ring, head overrun, all-ones is `Gone` everywhere, events consumed, re-posted and `ERR` reported, error latches cleared, a timed-out command told critical from slow); end to end in the i40e and ice scenario tests, fence and sync audits and surprise-removal sweeps against their models |

Counts: 24 unit tests (proptests included), 10 Kani harnesses
(`scripts/kani.sh -p libie`, all verified; they moved here from i40e (4)
and ice (6) with the code they prove).

## Known gaps

* The sideband queue (E822/E823/E825) and iavf/idpf's mailbox use the
  same `ControlQueue`; neither driver exists here yet.
* Not lifted (each stays in its driver): the opcode tables beyond the
  generic seven, Get Version (`__le16` fields on i40e, bytes on ice), the
  resource acquire loops (i40e retries `EBUSY` within a fixed bound, ice
  waits out the owner's time and knows "already done"), the capability
  structs each driver keeps, the context tables, the 16-byte Tx descriptor
  and `GLINT_DYN_CTL` shapes (data path and interrupt plumbing, not the
  admin queue).
