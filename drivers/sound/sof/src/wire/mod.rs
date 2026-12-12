//! Pure codecs, usable on their own (a firmware inspector, a fuzzer, a
//! trace decoder): nothing here touches a register or waits.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`ipc3`] | `sof_ipc_cmd_hdr`, replies, `FW_READY` and its windows, PM messages, the compact doorbell, panic codes, ABI versions |
//! | [`ipc4`] | the 64-bit header and its builders, reply statuses, notifications, `SET_DX`, `FW_CONFIG` tuples |
//! | [`image`] | firmware files: the IPC3 `XMan` manifest, the Reef container, the IPC4 `$AE1`/`$AM1` manifest and module entries |
//! | [`fsr`] | the ROM status register and ROM error codes, with Linux's names |
//! | [`oops`] | the Xtensa register dump and panic info of a crashed IPC3 firmware |
//! | [`bdl`] | the code loader's buffer descriptor list (the entry codec is `hda-spec`'s `BdlEntry`) |

pub mod bdl;
pub mod fsr;
pub mod image;
pub mod ipc3;
pub mod ipc4;
pub mod oops;
