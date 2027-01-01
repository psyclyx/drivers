//! | [`object`] | what sealing a secret takes: `CreatePrimary`, `Create`, `Load`, `Unseal`, `StartAuthSession`, `PolicyPCR`, `PolicyGetDigest`, `FlushContext`, `PCR_Reset`, and the decoders of their responses |
//! On-the-wire data: the TPM 2.0 command and response framing, as pure
//! encode/decode over caller-owned byte buffers (TPM 2.0 Library Part 2
//! "Structures" and Part 3 "Commands"; Linux `include/linux/tpm_command.h`,
//! `drivers/char/tpm/tpm-buf.c`, `tpm2-cmd.c`).
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`header`] | the ten-byte header ([`Header`]): tag, size, command/response code; `TPM2_ST_*`, `TPM2_CC_*` |
//! | [`rc`] | response codes ([`Rc`]): format-zero vs format-one decode (`tpm2_rc_value`), the `TPM2_RC_*` names, warnings |
//! | [`alg`] | `TPM_ALG_*` ids and digest sizes ([`Alg`]) |
//! | [`buf`] | [`CmdWriter`] / [`RespReader`]: Linux's `tpm_buf_append_*` / `tpm_buf_read_*` over a caller slice, big-endian, bounds-checked |
//! | [`cmd`] | the command encoders Linux's kernel-internal users need: `Startup`, `Shutdown`, `SelfTest`, `GetRandom`, `PCR_Read`, `PCR_Extend` (TPML_DIGEST_VALUES with the empty password session), `GetCapability` |
//! | [`resp`] | their response decoders: `GetRandom`, `PCR_Read`, a `TPM_PT_*` property, the PCR bank allocation (`tpm2_get_pcr_allocation`) |
//! | [`duration`] | `tpm2_calc_ordinal_duration`: the per-command maximum duration table |
//!
//! Nothing here touches hardware; a bus analyser or a fuzzer can use it
//! alone. Every encoder has a decoder and the pair is property-tested and
//! Kani-proved (`src/proofs.rs`).

pub mod alg;
pub mod buf;
pub mod cmd;
pub mod duration;
pub mod header;
pub mod object;
pub mod rc;
pub mod resp;

pub use alg::{Alg, Digest, MAX_DIGEST_SIZE};
pub use buf::{BufError, CmdWriter, RespReader};
pub use cmd::{EMPTY_AUTH_SIZE, MAX_RNG_DATA, PCR_SELECT_MIN, PLATFORM_PCR, StartupType};
pub use duration::ordinal_duration;
pub use header::{HEADER_SIZE, Header, cc, st};
pub use rc::Rc;
pub use resp::{BankInfo, Banks, MAX_PCR_BANKS, PcrSelection};
