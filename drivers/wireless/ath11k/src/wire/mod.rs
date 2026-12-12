//! On-the-wire formats, pure and usable alone (a capture reader or a
//! fuzzer wants these without the driver).
//!
//! | Module | Format | Linux |
//! |--------|--------|-------|
//! | [`board`] | `board-2.bin`: the container, the board-name ladder, the selection | `core.c` (`ath11k_core_fetch_bdf()`) |
//! | [`ce`] | Copy Engine source/destination/status descriptors; the target CE pipe and service-to-pipe records | `hal_desc.h`, `ce.h` |
//! | [`htc`] | HTC header, endpoint-0 control messages, credit trailers | `htc.h`, `htc.c` |
//! | [`wmi`] | WMI command header, TLV walk, ready event | `wmi.h`, `wmi.c` |
//! | [`qrtr`] | QRTR v1 packets and name-service control packets | `net/qrtr/af_qrtr.c` |
//! | [`qmi`] | QMI header and TLVs; every WLFW message the firmware boot exchanges (host and target caps, memory, board data, M3, CE configuration, mode) | `soc/qcom/qmi.h`, `qmi_encdec.c`, ath11k/ath12k `qmi.c` |
//! | [`dump`] | the firmware crash dump file | `coredump.h` |

pub mod board;
pub mod ce;
pub mod dump;
pub mod htc;
pub mod qmi;
pub mod qrtr;
pub mod wmi;
