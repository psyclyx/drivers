# pure-scsi

Pure, verified, `no_std` SCSI command and response codecs: the subset of
SPC/SBC a block transport needs to probe a disk and move data. CDBs are
built into a 16-byte array with their data direction and length; replies
(sense, INQUIRY, READ CAPACITY, MODE SENSE) are decoded through
`hw::ByteSource`, so the same accessor runs over a `DmaBuffer` the
device wrote and over a `&[u8]`. No state, no allocation, no `unsafe`, no
dependency beyond `pure-hw`.

It is not a driver: it has no registers, no queues and no lifecycle. A
transport wraps the CDB in its own protocol and hands the device's reply to
the decoders. Today that transport is `pure-virtio`'s virtio-scsi
(`virtio::scsi`, which depends on this crate; callers name `scsi`
directly). Other candidates: USB mass storage (Bulk-Only and UAS) in
`pure-usb`, and ATAPI packet commands in `pure-ahci`, which today builds
its own CDB for IDENTIFY PACKET only (`ahci` `Command::cdb`).

## Scope

| Implemented | Where |
|-------------|-------|
| Opcodes (`scsi_proto.h` names); CDB builders with data direction and length: TEST UNIT READY, INQUIRY, REQUEST SENSE (fixed or descriptor), READ CAPACITY (10)/(16), READ/WRITE (10)/(16) with FUA, SYNCHRONIZE CACHE (10), MODE SENSE (6)/(10), START STOP UNIT, PREVENT ALLOW MEDIUM REMOVAL, REPORT LUNS; the inverse accessors a device model needs (`lba`, `blocks`, `fua`, `allocation_length`) | `cdb.rs` |
| Sense: keys, the ASC values a disk transport meets, `scsi_normalize_sense` (fixed and descriptor formats, truncated buffers), `scsi_sense_desc_find`, the filemark/EOM/ILI byte, fixed-format construction | `sense.rs` |
| Standard INQUIRY data (`scsi_probe_lun`'s 36 bytes, peripheral qualifier/type, RMB, version, vendor/product/revision) | `inquiry.rs` |
| READ CAPACITY (10)/(16) parameter data, `read_capacity_10`'s fall-back-to-16 rule, `sd_read_capacity`'s capacity fix-ups (`US_FL_FIX_CAPACITY`, `US_FL_CAPACITY_HEURISTICS`), supported block lengths | `capacity.rs` |
| MODE SENSE (6)/(10) headers, the write-protect bit (`sd_read_write_protect_flag`), the Caching page (`sd_read_cache_type`: WCE, RCD) | `mode.rs` |
| SAM status codes | `status.rs` |
| The 8-byte SAM LUN (`int_to_scsilun`/`scsilun_to_int`) | `lun.rs` |

### Linux files covered

* `include/scsi/scsi_proto.h`: opcodes, status codes.
* `include/scsi/scsi_common.h`, `drivers/scsi/scsi_common.c`:
  `scsi_normalize_sense`, `scsi_sense_desc_find`, `scsi_sense_valid`,
  `int_to_scsilun`, `scsilun_to_int`.
* `drivers/scsi/scsi_scan.c`: `scsi_probe_lun` (INQUIRY length, the
  zero-filled short reply).
* `drivers/scsi/sd.c`: `sd_setup_read_write_cmnd` (READ/WRITE 10 vs 16,
  FUA), `read_capacity_10`, `read_capacity_16`, `sd_read_capacity`,
  `sd_read_write_protect_flag`, `sd_read_cache_type`, `sd_sync_cache`,
  `sd_start_stop_device`.
* `drivers/scsi/scsi_lib.c`: `scsi_mode_sense`, `scsi_set_medium_removal`.

## Layout and ownership

```text
src/lib.rs        crate docs, re-exports
src/cdb.rs        opcode, Direction, Cdb, Command (builders + inverse accessors)
src/sense.rs      SenseKey, asc, Sense (normalize), desc_find, fixed_sense
src/inquiry.rs    Inquiry, PeripheralType
src/capacity.rs   ReadCapacity10, ReadCapacity16, Capacity
src/mode.rs       ModeHeader, CachingPage
src/status.rs     Status
src/lun.rs        Lun
src/proofs.rs     Kani harnesses (cfg(kani))
benches/codecs.rs criterion
```

Nothing owns anything: every type is `Copy` data and every function is pure.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `cdb` READ/WRITE builders | T3 | Kani: READ (16) and WRITE (10) decode back to LBA, block count and FUA for every input; `Cdb::from_bytes` inverts `as_bytes`; data length is `blocks * block_len` (`read_write_cdb_roundtrip`); proptests over READ/WRITE/SYNC (10)/(16) and every allocation-length field |
| `sense::Sense::normalize`, `fixed_sense` | T3 | Kani: a fixed-format block normalises to the key/ASC/ASCQ it encodes, and every 18-byte input normalises without panicking (`sense_normalize`); proptests incl. descriptor format and truncation |
| `capacity` | T3 | Kani: READ CAPACITY (10)/(16) round trips; the fix-ups take off at most one block and never the last (`capacity_roundtrip_and_fixups`) |
| `lun`, `status` | T3 | Kani: `int_to_scsilun`/`scsilun_to_int` inverse for every `u64`; status byte round trip (`lun_and_status_roundtrip`) |
| `inquiry`, `mode` | T1 | proptests: INQUIRY and MODE SENSE header round trips; Caching page found after other pages, missing page reported |
| Against a device | T2 | Through `pure-virtio`'s virtio-scsi scenario tests (the model's `scsi-hd` decodes CDBs with this crate's accessors and answers with its encoders) and, in QEMU, `boot-qemu`'s virtio-scsi scenario against QEMU's `scsi-hd` |

18 unit and property tests (`cargo test -p pure-scsi`; clean under `miri test -p
pure-scsi --lib`, 8 cases per proptest); `scripts/kani.sh -p
pure-scsi` verifies the 4 harnesses. Builds for `wasm32-unknown-unknown`
and `x86_64-unknown-none`.

## The disk target model (`model/`, `pure-scsi-model`, lib `scsi_model`)

A software SCSI disk target for the transport models (USB Bulk-Only and
UAS in `pure-usb-model`, `pure-virtio-model`'s virtio-scsi, the UFS
model's logical units; they adopt it in cohesion pass 4 phase 4). It knows
no bus: a transport model unwraps the CDB from its framing, calls
`ScsiModel::execute(lun, cdb, data_out) -> Option<Response>` and wraps
the `Response` (status, data-in cut to the allocation length, autosense)
back. `ModelConfig` (LUNs, geometry, write protect, removable, write
cache, fixed or descriptor sense, power-on unit attention, INQUIRY
strings, serial) + `config()`, `inject(Fault)`, `vanish()` (then
`execute` returns `None`), `reset()` (RESET unit attention on every
unit), `store`/`store_mut` per LUN, `data_out_len(cdb)`.

Commands: TEST UNIT READY, REQUEST SENSE (pending unit attention, else
the latched CHECK CONDITION sense, else the not-ready state, else NO
SENSE; `DESC` selects the format), INQUIRY (standard, VPD `0x00`/`0x80`,
qualifier 3 / type `0x1f` for a missing LUN), READ CAPACITY (10)/(16),
READ/WRITE (6)/(10)/(16), MODE SENSE (6)/(10) with block descriptor and
Caching page, SYNCHRONIZE CACHE (10)/(16), START STOP UNIT, PREVENT
ALLOW MEDIUM REMOVAL, REPORT LUNS (through any LUN); anything else is
ILLEGAL REQUEST / INVALID COMMAND OPERATION CODE. Unit attention per
SPC-4 5.14: INQUIRY, REPORT LUNS and REQUEST SENSE pass it, any other
command reports and clears it. Faults: becoming ready for *n* commands,
medium removed/inserted (then MEDIUM CHANGED), unrecoverable read error
at an LBA (INFORMATION field set, both sense formats), BUSY for *n*
commands, write-protect switch, queued unit attentions. Every reply is
built with this crate's encoders and every test decodes it with this
crate's parsers.

Tests: 9 (7 scenario tests and 2 proptests: a random read/write sequence
matches a flat byte array; every reply to a random CDB honours its
allocation length and every CHECK CONDITION's sense normalises).

## Performance

`cargo bench -p pure-scsi` (criterion, x86_64, release, one operation per
iteration; measured on a loaded machine before cohesion pass 4 and not
re-run since, so upper bounds):

| Benchmark | What it measures | Time |
|-----------|------------------|------|
| `read10_build` | `Command::read10`: 10-byte CDB, direction, data length | 6.9 ns |
| `read16_build` | `Command::read16` | 6.3 ns |
| `sense_normalize` | `Sense::normalize` of an 18-byte fixed-format block | 3.2 ns |
| `read_capacity16_parse` | `ReadCapacity16::parse` of 32 bytes | 5.8 ns |

## Integrating

```text
cmd  = Command::read10(lba, blocks, fua, block_len)     // cmd.cdb.as_bytes(), cmd.direction, cmd.data_len
...transport sends cmd.cdb with a data phase of cmd.data_len bytes in cmd.direction...
if status == Status::CheckCondition { s = Sense::normalize(&sense_bytes)?; s.sense_key, s.asc, s.ascq }
inq  = Inquiry::parse(&reply)?;  inq.peripheral_type.is_block()
rc   = ReadCapacity10::parse(&reply)?;  if rc.needs_16() { ReadCapacity16 ... }
cap  = Capacity::from_last_lba(last_lba, block_len, fix_capacity, heuristics)
```

## Known gaps

* Only the block-device subset: no tape, changer, enclosure, persistent
  reservations, UNMAP/WRITE SAME, VPD page decoders (block limits, device
  identification), ATA PASS-THROUGH CDB construction (opcodes only), or
  REPORT LUNS list decoding (the model encodes the list by hand).
* READ/WRITE (6) are decoded (for a model) but not built; Linux `sd` uses
  them only for `use_10_for_rw = 0` devices.
* No error-handling policy (`scsi_check_sense`'s retry/fail decisions); the
  transport decides what a sense key means for it.
