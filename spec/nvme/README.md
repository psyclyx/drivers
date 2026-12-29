# halos-nvme-spec (`nvme_spec`)

The NVMe codecs every host shares, whatever carries its commands: the
64-byte submission queue entry and the 16-byte completion, status codes
(with the fabrics ones), Identify structures, Set/Get Features payloads,
admin and NVM command builders, SGL descriptors (with the fabrics
subtypes), the controller property layouts (`CAP`, `VS`, `CC`, `CSTS`,
`CRTO`) and the fabrics commands (Connect and its data, Property Get,
Property Set, NQNs). `no_std`, `#![forbid(unsafe_code)]`, no allocation,
depends on `hw` only (for `bitfield!` and `ByteSource`).

Lifted out of `halos-nvme`'s `wire/` in wave 8 so that the PCIe driver
(`halos-nvme`) and the NVMe/TCP host (`halos-nvme-tcp`) use one set of
codecs, and a target model decodes with the same code. The package is
`halos-nvme-spec` and the lib `nvme_spec` because the driver already owns
the lib name `nvme`; the directory is `spec/nvme`.

## Scope

| Module | Contents | Linux |
|--------|----------|-------|
| `sqe` | the 64-byte SQE, field accessors, PRP and SGL data pointers | `struct nvme_common_command`, `NVME_CMD_*` |
| `cqe` | the 16-byte CQE | `struct nvme_completion` |
| `status` | `Status` with every `NVME_SC_*` name, SCT/CRD/M/DNR, retry semantics; the fabrics codes (`CONNECT_*`, `AUTH_REQUIRED`) and `fabrics_name()` | `NVME_SC_*`, `nvme_decide_disposition()`, `nvmf_log_connect_error()` |
| `identify` | Identify Controller / Namespace / NS list accessors over any `ByteSource` (no 4 KiB copy), `ControllerIdentity` (now with `MAXCMD`, `IOCCSZ`, `IORCSZ`, `ICDOFF`, `MSDBD`), `trim_ascii`, `CTRATT` bits | `struct nvme_id_ctrl`, `struct nvme_id_ns`, `nvme_init_identify()` |
| `features` | Feature identifiers, Number of Queues, Async Event Configuration | `NVME_FEAT_*`, `nvme_set_queue_count()`, `nvme_enable_aen()` |
| `admin` | Identify, Set/Get Features, Abort, AER and its decoding, Get Log Page, opcode names | `enum nvme_admin_opcode`, `nvme_complete_async_event()` |
| `nvm` | Read/Write/Compare, Flush, Write Zeroes, Dataset Management | `nvme_setup_rw()`, `nvme_setup_flush()`, `nvme_setup_discard()` |
| `sgl` | SGL descriptors with type and subtype: data block, segments, in-capsule offset, transport data block | `struct nvme_sgl_desc`, `NVME_SGL_FMT_*`, `nvme_tcp_set_sg_*()` |
| `property` | property offsets and widths, `Cap`/`Vs`/`Cc`/`Csts`/`Crto` layouts and their values | `NVME_REG_*`, `NVME_CAP_*`, `NVME_CC_*`, `NVME_CSTS_*` |
| `fabrics` | Connect (admin and I/O), Connect data (host id, cntlid, NQNs), Connect results (cntlid, AUTHREQ, invalid-parameter offsets), Property Get/Set, `Nqn` | `struct nvmf_connect_command`, `struct nvmf_connect_data`, `struct nvmf_property_{get,set}_command`, `nvmf_connect_cmd_prep()`, `nvmf_connect_data_prep()`, `nvmf_reg_read32/64()`, `nvmf_reg_write32()` |

What is not here: PRP lists, doorbells, the admin queue base registers and
Create/Delete I/O Queue (only a memory-based controller has them; they stay
in `halos-nvme`), and NVMe/TCP's PDUs and digests (`halos-nvme-tcp`'s
`wire`).

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `sqe`, `cqe`, `status` | T3 | proptest round trips; Kani `sqe_cid_roundtrip_preserves_other_bytes` (64 symbolic bytes), `cqe_roundtrip`, `status_word_roundtrip` (every 16-bit word) |
| `admin`, `nvm`, `sgl`, `features`, `identify` | T3 | proptest encode∘decode = id, layout tests at Linux's offsets; Kani `admin_encoders_roundtrip`, `rw_roundtrip`, `descriptor_roundtrips` (now with every subtype), `number_of_queues_roundtrip` |
| `fabrics` | T3 | layout tests against `struct nvmf_*` offsets (Linux's admin Connect: `SQSIZE` 31, `KATO` 5000; `nvmf_reg_read64(CAP)`: `ATTRIB` 1); proptest round trips of Connect, Property Get/Set, Connect results and Connect data with arbitrary NQNs; Kani `fabrics_roundtrip`, `connect_result_roundtrip` |
| `property` | T1 | field tests against Linux's values (`CC` = `0x460001` for a 4 KiB host) |

* Tests: 40 unit and property tests (`cargo test -p halos-nvme-spec`).
* Kani: `scripts/kani.sh -p nvme-spec` → 9 harnesses, 9 verified. Seven
  moved from `halos-nvme` with the codecs; `fabrics_roundtrip` and
  `connect_result_roundtrip` are new.
* wasm32 and `*-unknown-none` builds in the gate.

## Known gaps

* Discovery log page entries (`struct nvmf_disc_rsp_page_entry`) and the
  authentication commands (`AUTH_SEND`/`AUTH_RECEIVE`, DH-HMAC-CHAP) have
  their opcode constants only.
* Zoned and key-value command sets are not encoded.
