# halos-mpi2 (`mpi2`)

The LSI/Broadcom Message Passing Interface 2.x codecs every MPI host
shares: request and reply descriptors, `MPI2_IOC_INIT_REQUEST`, the MPI
and IEEE scatter/gather elements and the SCSI IO request header.
`no_std`, `#![forbid(unsafe_code)]`, no allocation, depends on `hw` only
(for `ByteSource`).

Lifted in cohesion pass 5 out of `halos-mpt3sas`'s `wire/` and
`halos-megaraid-sas`'s `wire/mpt.rs`, which each carried a copy: MegaRAID
Fusion wraps its RAID context and MFI frames in the same descriptor words,
IOC Init and IEEE elements that a SAS HBA speaks natively.

## Scope

| Module | Contents | Linux |
|--------|----------|-------|
| `function`, `hdr` | `MPI2_FUNCTION_*`; the request/reply header offsets | `mpi2.h` |
| `desc` | `RequestWord` (the 64-bit layout every request descriptor shares, for hosts with their own types, as MegaRAID's `MFA`/`LD_IO`/`NO_LOCK`), `RequestDescriptor` (SCSI IO, fast path, high priority, default), `ReplyDescriptor` (success, address, other, unused with Linux's "either dword all ones" rule, `posted()`) | `MPI2_REQUEST_DESCRIPTOR_UNION`, `MPI2_REPLY_DESCRIPTORS_UNION`, `_base_process_reply_queue()`, `complete_cmd_fusion()` |
| `ioc_init` | `IocInit` (every field), `parse_host`, offsets, `WhoInit`/`MsgFlags`/`ConfigurationFlags` values, `RDPQ_ENTRY_BYTES`, `RDPQ_DEPTH_MIN`, `MPI2_VERSION` | `MPI2_IOC_INIT_REQUEST`, `mpi2_ioc.h` |
| `sge` | MPI simple/chain and IEEE simple/chain encoders (`mpi_simple`, `mpi_chain`, `ieee_element`) and readers (`MpiSge`, `IeeeSge`), flag values | `MPI2_SGE_SIMPLE64`, `MPI2_SGE_CHAIN64`, `MPI2_IEEE_SGE_SIMPLE64`, `MPI25_IEEE_SGE_CHAIN64` |
| `scsi_io` | `MPI2_SCSI_IO_REQUEST` header offsets, `Control` and `IoFlags` values | `mpi2_init.h` |

Not here: how many elements a frame holds and how a list chains
(`_base_build_sg_scmd*()` and `megasas_make_sgl_fusion()` differ; each
driver keeps its own), IOC Facts, Port Facts, configuration pages, events,
`IOCStatus` and the SCSI IO reply (one consumer, `halos-mpt3sas`),
MegaRAID's RAID context, request types and MFI frames
(`halos-megaraid-sas`).

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `desc` | T3 | Kani `request_descriptor_round_trip`, `reply_descriptor_rules` (moved from `halos-mpt3sas`), `request_word_round_trip` (every 64-bit word); proptests: round trips, decode total, `posted()` position; layout test against `mpi2.h` |
| `ioc_init` | T3 | Kani `ioc_init_round_trip` (every field symbolic); proptest round trip; layout test at `mpi2_ioc.h` offsets; short buffers read as zeros |
| `sge` | T3 | Kani `sge_round_trip` (MPI simple, MPI chain, IEEE); proptests of each; byte layout test |
| `scsi_io` | T1 | layout test |

* Tests: 12 unit and property tests (`cargo test -p halos-mpi2`).
* Kani: `scripts/kani.sh -p mpi2` → 5 harnesses, 5 verified.
* wasm32 and `*-unknown-none` builds in the gate.

## Known gaps

* MPI 2.6 PCIe encapsulated (NVMe) requests and SGLs, target mode and RAID
  accelerator descriptors are not encoded (no consumer).
