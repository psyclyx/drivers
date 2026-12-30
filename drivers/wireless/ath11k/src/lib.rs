//! # halos-ath11k
//!
//! A pure, verified, `no_std` host transport for Qualcomm 802.11ax/be PCIe
//! chips: Linux `drivers/net/wireless/ath/ath11k` (QCA6390, WCN6855,
//! QCA2066, QCA6698AQ, QCN9074) with `ath12k` (WCN7850, QCC2072, QCN9274)
//! as rows of the same tables where the hardware shape matches, and Peach
//! (WCN786x) from Qualcomm's vendor driver. It is the bus
//! half of those drivers: per-chip parameters, the BAR register window,
//! the PCIe power-up and reset sequence, the firmware boot over MHI
//! (`halos-mhi`), the Copy Engine rings over HAL SRNGs, the HTC endpoint
//! layer, WMI command/event framing, and the QRTR/QMI firmware boot
//! (host capabilities, firmware memory, board data from `board-2.bin`,
//! the regulatory database and calibration data, the M3 image, the Copy
//! Engine layout) that brings the firmware up. The 802.11 MAC (mac80211,
//! WMI and HTT message *content*, the data path rings) is out of scope.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | BAR0 registers with Linux's names; SoC addresses; SRNG register blocks |
//! | [`window`] | SoC address → BAR offset: the window register (pure [`window::Window::route`]) and [`window::Bar`] |
//! | [`quirks`] | the per-chip table ([`quirks::Chip`] rows), PCI ids, the SoC-version ladder |
//! | [`srng`] | HAL SRNG head/tail arithmetic, pure |
//! | [`hal`] | CE ring register addresses, ring ids, the shadow-register plan, the ring setup program |
//! | [`wire`] | CE descriptors, HTC, WMI, QRTR, QMI, crash dump file: pure codecs |
//! | [`ce`] | [`ce::TxPipe`], [`ce::RxPipe`]: the Copy Engine data path |
//! | [`htc`] | [`htc::Htc`]: endpoints, credits, the ready/connect handshake |
//! | [`link`] | [`Link`]: HTC over the pipes, the WMI command channel (sync + `async`) |
//! | [`mhi_cfg`] | the MHI controller tables and parameters |
//! | [`qmi`], [`qmi_link`] | the WLFW QMI client over QRTR, and over the MHI `IPCR` channels |
//! | [`boot`] | the QMI firmware boot: host caps, firmware memory, board data, M3, `FW_READY`, the CE layout; [`FwFiles`] |
//! | [`fwmem`] | [`FwMem`]: the firmware-memory pool, Linux's placement and "delayed" fallback |
//! | [`ctrl`] | [`Config`]/[`Timeouts`]/[`Retries`], [`Controller`]: identify, reset, power, CE setup, QMI/HTC/WMI bring-up, crashes |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR0 (`Clone`: the MHI
//! host and the window share it), [`DmaBuffer`](hw::DmaBuffer) for every
//! ring, pool and context, and the `hal`. Values:
//!
//! * [`Controller`]: the BAR with its window state, the `mhi::Host` and its
//!   buffers, the chip row and shadow plan, the lifecycle;
//! * [`QmiLink`]: the `IPCR` channels, their slot pools, the QMI client and
//!   its latch of early indications;
//! * [`FwMem`]: the buffers the firmware was granted (the firmware's until
//!   power-down), and the `m3.bin` buffer in [`FwFiles`] likewise;
//! * [`Link`]: the HTC state and every Copy Engine pipe with its buffers;
//! * `mhi::IrqHandle` for the interrupt context.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. The control context owns the
//! [`Controller`] (and the [`QmiLink`], which borrows its MHI host per
//! call); the data context owns the [`Link`] and borrows only the register
//! handle to ring doorbells, which resolve to shadow registers or static
//! windows at setup, so the data path never moves the window. The IRQ
//! context reads MHI state through its handle; the owner applies the
//! result with [`Controller::on_irq`].
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Config::for_pci`], [`Controller::new`] (no I/O), [`Controller::identify`], [`Controller::init_pci`] | `ath11k_pci_probe()` |
//! | reset | [`Controller::sw_reset`] (inside power up/down) | `ath11k_pci_sw_reset()` |
//! | handoff | [`Controller::power_up`]: MHI to mission mode | `ath11k_pci_power_up()` |
//! | configure | [`Controller::qmi_bring_up`] (host caps, firmware memory, board data, M3, the CE layout), [`Controller::tx_pipe`]/[`rx_pipe`](Controller::rx_pipe), [`Controller::htc_bring_up`] | `ath11k_qmi_*`, `ath11k_ce_init_pipes()`, `ath11k_htc_*` |
//! | start | [`Controller::wmi_init`] | `ath11k_core_start()` to WMI ready |
//! | stop | [`Controller::power_down`] | `ath11k_pci_power_down()` |
//! | recover | [`Escalation`]: [`Controller::collect_dump`], then power down and bring up again | `ath11k_mhi_op_status_cb()` → `reset_work` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! cfg = Config::for_pci(PciKey::read_from(&pci))?; ctrl = Controller::new(bar0, ctx, cmd, ers, cfg)?
//! ctrl.init_pci(&pci); chip = ctrl.identify(hal)?
//! ctrl.power_up(hal, &mut image).await?                     // the firmware file in DMA memory
//! files = FwFiles { board2, board, regdb, caldata, variant, m3: Some((&m3_buf, len)), mem: &mut fw_mem, pmu: None }
//! ctrl.qmi_bring_up(hal, &mut qmi_link, &mut files, &mut scratch).await?  // firmware running
//! link.add_tx(ctrl.tx_pipe(hal, ce, ring, staging)?) ..      // every CE of chip.host_ce
//! eid = ctrl.htc_bring_up(hal, &mut link, &mut buf).await?
//! ready = ctrl.wmi_init(hal, &mut link, eid, &init, &mut buf, &mut deliver).await?
//! irq: match ctrl.on_irq(hal, handle.take_irq()) { Escalation::CollectDump => .., _ => link.poll(..) }
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "ath11k";

#[cfg(test)]
extern crate std;

pub mod boot;
pub mod ce;
pub mod ctrl;
pub mod error;
pub mod fwmem;
pub mod hal;
pub mod htc;
pub mod link;
pub mod mhi_cfg;
pub mod qmi;
pub mod qmi_link;
pub mod quirks;
pub mod regs;
pub mod srng;
pub mod window;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use boot::{FwFiles, PmuSink};
pub use ctrl::{
    Config, Controller, CrashInfo, Detected, Escalation, Retries, State, Timeouts, escalation,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use fwmem::FwMem;
pub use link::{Link, Rx};
pub use qmi_link::QmiLink;
