//! # halos-ath11k-model
//!
//! A software Qualcomm ath11k/ath12k PCIe function implementing
//! [`sim::Device`], written from the device's side:
//!
//! * BAR0 with the register window: window 1 shows the SoC page the
//!   window register selects, windows 2 and 3 the static pages; the PCIe
//!   glue registers (`PCIE_SOC_GLOBAL_RESET`, which clears the window
//!   register, `PCIE_SOC_WAKE_PCIE_LOCAL_REG`, `TCSR_SOC_HW_VERSION`), and
//!   a sparse SoC register file behind the windows (`PCIE_PCIE_PARF_LTSSM`,
//!   the PHY registers, `TCSR_SOC_HW_SUB_VER`, `WLAON_*`);
//! * the MHI block at BAR offset 0, served by `mhi_model::MhiEngine`
//!   (PBL → BHI → SBL → BHIe → mission mode, command and transfer rings);
//! * a WLFW firmware on the MHI `IPCR` channels ([`Wlfw`]): QRTR `HELLO`
//!   and `NEW_SERVER`, answers to every QMI request, the shadow-register
//!   list taken from `WLAN_CFG`, and `FW_READY` after `WLAN_MODE`;
//! * the Copy Engines: SRNG rings programmed through their R0 registers,
//!   head/tail pointers moved through R2 registers or the shadow
//!   registers, source descriptors consumed (payload read by DMA, the tail
//!   pointer written back to the host's pointer word), receive buffers
//!   filled with status descriptors;
//! * an HTC/WMI target ([`Target`]): `READY` once the firmware is up,
//!   service connects, `SETUP_COMPLETE`, WMI `SERVICE_READY`, a `READY`
//!   event for `WMI_INIT_CMDID`, every other WMI command echoed back as an
//!   event with a credit report, and an echo on the HTT endpoint;
//! * faults ([`Fault`], [`Ath11kModel::inject`]) and surprise removal
//!   ([`Ath11kModel::vanish`]).
//!
//! The model decodes with `ath11k::regs`/`ath11k::wire` and the chip table;
//! the behaviour is written here.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use ath11k::quirks::{AuxUc, Chip, Family, HwRev, chip};
use ath11k::regs::{self, WINDOW_RANGE_MASK, WINDOW_START, soc};
use ath11k::wire::board::{self, BoardId, Ie, NameKind};
use ath11k::wire::ce::{DstDesc, SrcDesc, StatusDesc};
use ath11k::wire::htc::{self, ConnectResponse, ConnectService, Frame, Header, Ready, svc};
use ath11k::wire::qmi::{
    self as q, HostCap, MemGrant, MemSeg, PhyCap, QmiStr, TargetCap, mem_type,
};
use ath11k::wire::wmi::{self, ReadyEvent};
use hw::pci::{PciId, vendor};
use hw::{BusAddr, Instant};
use mhi::Ee;
use mhi_model::{Downlink, Firmware, MhiEngine};
use qmi::{Header as QmiHeader, Message, Status};
use qrtr::{Address, Command, Kind, Server};
use sim::pci::ConfigBytes;
use sim::{Ctx, Device, Presence, Width};

/// What the chip is and how it behaves.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// The chip row.
    pub rev: HwRev,
    /// PCI device id.
    pub device_id: u16,
    /// `TCSR_SOC_HW_VERSION` (major in 11..8, minor in 7..0).
    pub soc_version: u32,
    /// `TCSR_SOC_HW_SUB_VER`.
    pub sub_version: u32,
    /// The MHI engine (layout, images, latencies).
    pub mhi: mhi_model::ModelConfig,
    /// From `WLAN_MODE` to `FW_READY`.
    pub fw_ready_latency: Duration,
    /// HTC `READY`'s credit count.
    pub credits: u16,
    /// HTC `READY`'s credit size.
    pub credit_size: u16,
    /// The MAC address in the WMI ready event.
    pub mac: [u8; 6],
    /// `PCI_SUBSYSTEM_VENDOR_ID` / `PCI_SUBSYSTEM_ID`.
    pub subsystem: (u16, u16),
    /// What the WLFW firmware expects and answers.
    pub expect: Expect,
}

impl ModelConfig {
    /// A QCA6390 hw2.0 with default latencies.
    #[must_use]
    pub fn qca6390() -> Self {
        Self::for_rev(HwRev::Qca6390Hw20)
    }

    /// A chip of revision `rev`.
    #[must_use]
    pub fn for_rev(rev: HwRev) -> Self {
        use ath11k::quirks::device;
        let (device_id, soc_version, sub_version, mission) = match rev {
            HwRev::Qca6390Hw20 => (device::QCA6390, 0x200, 0, Ee::AMSS),
            HwRev::Qcn9074Hw10 => (device::QCN9074, 0x100, 0, Ee::AMSS),
            HwRev::Wcn6855Hw20 => (device::WCN6855, 0x201, 0, Ee::AMSS),
            HwRev::Wcn6855Hw21 => (device::WCN6855, 0x210, 0x0019_0000, Ee::AMSS),
            HwRev::Qca2066Hw21 => (device::WCN6855, 0x210, 0x1019_a0e1, Ee::AMSS),
            HwRev::Qca6698aqHw21 => (device::WCN6855, 0x211, 0x001e_60e1, Ee::AMSS),
            HwRev::Wcn7850Hw20 => (device::WCN7850, 0x200, 0, Ee::AMSS),
            HwRev::Qcn9274Hw10 => (device::QCN9274, 0x100, 0, Ee::AMSS),
            HwRev::Qcn9274Hw20 => (device::QCN9274, 0x200, 0, Ee::AMSS),
            HwRev::Qcc2072Hw10 => (device::QCC2072, 0x100, 0, Ee::AMSS),
            HwRev::PeachHw20 => (device::PEACH, 0x200, 0, Ee::AMSS),
            HwRev::Ipq8074 => (0, 0, 0, Ee::AMSS),
        };
        Self {
            rev,
            device_id,
            soc_version,
            sub_version,
            // BHI below TCSR_SOC_HW_VERSION (0x224), BHIe where Linux's
            // PCIE_TXVECDB (0x360) says it is.
            mhi: mhi_model::ModelConfig {
                mission_ee: mission,
                bhi_off: 0x100,
                ..mhi_model::ModelConfig::default()
            },
            fw_ready_latency: Duration::from_micros(300),
            credits: 4,
            credit_size: 2048,
            mac: [0x00, 0x03, 0x7f, 0x11, 0x22, 0x33],
            subsystem: (0x17aa, 0x9309),
            expect: Expect::for_chip(chip(rev)),
        }
    }

    /// The chip row.
    #[must_use]
    pub fn chip(&self) -> &'static Chip {
        chip(self.rev)
    }

    /// The board id the firmware's `CAP` reports, and the names Linux
    /// builds from it: a `board-2.bin` holding this model's board data
    /// under the full name (with `variant`), its regulatory database under
    /// the bus-type name, and decoys under other boards' names.
    #[must_use]
    pub fn board2(&self, variant: &str) -> Vec<u8> {
        let c = self.chip();
        let id = BoardId {
            search: c.boot.bdf_search,
            pci: [
                vendor::QCOM,
                self.device_id,
                self.subsystem.0,
                self.subsystem.1,
            ],
            chip_id: self.expect.cap.chip_id,
            board_id: self.expect.cap.board_id,
            variant,
        };
        let full = board::board_name(c.family, &id, NameKind::Full);
        let other = BoardId {
            board_id: id.board_id + 1,
            ..id
        };
        let decoy = board::board_name(c.family, &other, NameKind::Full);
        let bus = board::board_name(c.family, &id, NameKind::BusType);
        let regdb = self.expect.regdb.clone().unwrap_or_default();
        let mut entries: Vec<(Ie, &[u8], &[u8])> = vec![
            (Ie::Board, decoy.as_bytes(), b"not this board"),
            (Ie::Board, full.as_bytes(), &self.expect.board.1),
        ];
        if !regdb.is_empty() {
            entries.push((Ie::Regdb, bus.as_bytes(), &regdb));
        }
        let mut out = vec![
            0u8;
            64 + entries
                .iter()
                .map(|e| 32 + e.1.len() + e.2.len())
                .sum::<usize>()
        ];
        let n = board::build(&mut out, c.family, &entries).expect("room");
        out.truncate(n);
        out
    }
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self::qca6390()
    }
}

/// The function's configuration space: the id, a PCIe capability (link
/// control for ASPM) and an MSI capability.
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ConfigBytes {
    let mut c = ConfigBytes::new()
        .with_id(PciId::new(vendor::QCOM, cfg.device_id))
        .with_subsystem(PciId::new(cfg.subsystem.0, cfg.subsystem.1))
        .with_class(0x02_8000);
    // PCI_CAP_ID_EXP v2 with ASPM L0s|L1 enabled in LNKCTL.
    let mut exp = [0u8; 0x3a];
    exp[0] = 0x02;
    exp[0x10 - 2] = 0x03;
    c.add_capability(hw::pci::PCI_CAP_ID_EXP, 0x3c, &exp);
    c.add_capability(hw::pci::PCI_CAP_ID_MSI, 0x18, &[0x8a, 0x00]);
    c
}

// ---------------------------------------------------------------------
// The WLFW firmware on the IPCR channels.
// ---------------------------------------------------------------------

/// `IPCR` uplink channel.
pub const IPCR_UL: u32 = 20;
/// `IPCR` downlink channel.
pub const IPCR_DL: u32 = 21;
/// The firmware's QRTR node.
pub const FW_NODE: u32 = 3;
/// The WLFW server's port.
pub const WLFW_PORT: u32 = 0x10;
/// What the firmware writes at the start of every memory segment it is
/// granted (so a test can see the memory reached the device).
pub const FW_MEM_STAMP: &[u8; 8] = b"WLFWMEM!";

/// `QMI_WLFW_AFC_MEM_V01`: a memory type `cnss2` provides and ath12k does
/// not.
pub const MEM_AFC: u32 = 10;

/// `QMI_ERR_*` codes the model answers refusals with.
pub mod qmi_err {
    /// `QMI_ERR_MALFORMED_MSG_V01`.
    pub const MALFORMED: u16 = 0x01;
    /// `QMI_ERR_NO_MEMORY_V01`: the "delayed" memory answer's refusal is
    /// error 0, so anything else here.
    pub const INVALID_ARG: u16 = 0x30;
    /// `QMI_ERR_INVALID_MESSAGE_ID_V01`-like: a step out of order.
    pub const OUT_OF_ORDER: u16 = 0x4f;
}

/// One file the firmware is receiving over `BDF_DOWNLOAD`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Download {
    /// The bytes so far.
    pub data: Vec<u8>,
    /// The next `seg_id` expected.
    pub next_seg: u32,
    /// The `file_id` it carried.
    pub file_id: u32,
    /// `total_size` of the first segment.
    pub total: u32,
    /// `end` came.
    pub done: bool,
    /// An EEPROM request (no data).
    pub eeprom: bool,
}

/// The WLAN firmware's QMI service: it requires the boot exchange Linux
/// does and refuses to come up without it. `FW_READY` is sent only once
/// the host gave its capabilities, memory the firmware could reach,
/// the board data (and regulatory database and calibration data where
/// the configuration expects them) byte for byte, and an M3 image whose
/// bytes match; `WLAN_CFG` and `WLAN_MODE` are refused before it, and the
/// HTC target stays silent until `WLAN_MODE`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Wlfw {
    /// `qmi_service_ins_id` it announces.
    pub instance: u8,
    /// The family (ath12k reads `shadow_reg_v3`, wants 64 KiB alignment).
    pub ath12k: bool,
    /// A firmware whose host is `cnss2`: every memory segment provided, no
    /// `PHY_CAP`, `FW_READY` only when asked for.
    pub cnss: bool,
    /// The `IND_REGISTER` asked for `FW_READY`.
    pub fw_ready_enable: bool,
    /// The `Platform` fields of `HOST_CAP`: wake MSI, name, build type.
    pub platform: (Option<u32>, Option<String>, Option<u32>),
    /// `AUX_UC_INFO` `(addr, size)`.
    pub aux_uc: Option<(u64, u32)>,
    /// The auxiliary microcode read back matched.
    pub aux_uc_ok: Option<bool>,
    /// What came of the trace configuration.
    pub qdss: Vec<u8>,
    /// What the firmware expects and answers.
    pub expect: Expect,
    started: [bool; 2],
    announced: bool,
    /// Every request seen, by message id.
    pub requests: Vec<u16>,
    /// `IND_REGISTER` asked for the memory indications.
    pub mem_indications: bool,
    /// The `HOST_CAP` received.
    pub host_cap: Option<HostCap>,
    /// Memory requests sent.
    pub mem_requests: u32,
    /// The segments of the outstanding request.
    asked: Vec<MemSeg>,
    /// The memory granted (and accepted).
    pub mem: Vec<MemGrant>,
    /// The granted memory is waiting for the device to touch it.
    pub mem_check: bool,
    mem_ready_sent: bool,
    cap_sent: bool,
    /// Files by `bdf_type`.
    pub files: BTreeMap<u8, Download>,
    /// `M3_INFO` `(addr, size)`.
    pub m3: Option<(u64, u32)>,
    /// The M3 image read back matched.
    pub m3_ok: Option<bool>,
    ready_at: Option<Instant>,
    ready_after: Duration,
    /// `FW_READY` was sent.
    pub ready: bool,
    /// `WLAN_INI` came.
    pub wlan_ini: bool,
    /// The shadow registers `WLAN_CFG` assigned.
    pub shadow: Vec<u32>,
    /// The target CE pipes `WLAN_CFG` carried.
    pub pipes: usize,
    /// `WLAN_MODE` asked for the calibration, whose end is still to be said.
    calibrated: bool,
    /// `WLAN_MODE` normal came after `WLAN_CFG`: the HTC target runs.
    pub mode_on: bool,
    /// Refuse requests with this message id (result 1, error 0x4f).
    pub refuse: Option<u16>,
    /// Why the firmware refused something, in order.
    pub refusals: Vec<String>,
    /// Send [`bad_packets`] before every message.
    pub bad_packets: bool,
    /// Send packets of an unknown version without end, and nothing else.
    pub flood: bool,
    /// Answer requests with this message id with a TLV that overruns.
    pub bad_answer: Option<u16>,
    data_sent: u32,
    awaiting_resume: bool,
    held: VecDeque<Vec<u8>>,
    /// `RESUME_TX` packets received.
    pub resumes: u32,
}

/// What the firmware expects from the host and what it says about itself.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Expect {
    /// `CAP`'s answer.
    pub cap: TargetCap,
    /// `PHY_CAP`'s answer (ath12k); `None`: refused.
    pub phy_cap: Option<PhyCap>,
    /// The first memory request.
    pub mem_request: Vec<MemSeg>,
    /// The request after a "delayed" answer (empty: the firmware has none
    /// and gives up).
    pub mem_fallback: Vec<MemSeg>,
    /// The board data it must receive, and its `bdf_type`.
    pub board: (u8, Vec<u8>),
    /// The regulatory database it must receive (`None`: not required).
    pub regdb: Option<Vec<u8>>,
    /// The calibration data it must receive (`None`: not required; an
    /// empty vector with `cap.eeprom_caldata` set: an EEPROM request).
    pub caldata: Option<Vec<u8>>,
    /// The M3 image it must find at the `M3_INFO` address.
    pub m3: Vec<u8>,
    /// The auxiliary microcode it must find at the `AUX_UC_INFO` address
    /// (`None`: neither supported in `fw_caps` nor required).
    pub aux_uc: Option<Vec<u8>>,
    /// Ask for `RESUME_TX` on every `n`th data packet (0: never) and hold
    /// further packets until it comes.
    pub confirm_rx_every: u32,
}

impl Default for Expect {
    fn default() -> Self {
        Self {
            cap: TargetCap::default(),
            phy_cap: None,
            mem_request: Vec::new(),
            mem_fallback: Vec::new(),
            board: (q::bdf_type::BIN, Vec::new()),
            regdb: None,
            caldata: None,
            m3: Vec::new(),
            aux_uc: None,
            confirm_rx_every: 0,
        }
    }
}

fn pattern(len: usize, seed: u8) -> Vec<u8> {
    (0..len)
        .map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed))
        .collect()
}

impl Expect {
    /// What a chip's firmware asks for and expects by default: a small
    /// memory request (big blocks first; chunks after a "delayed"
    /// answer), an ELF board file on the chips whose firmware takes one
    /// (QCA6390, WCN6855, WCN7850) and a `BIN` one plus calibration data
    /// elsewhere, a regulatory database where Linux sends one, an M3
    /// image, and `RESUME_TX` asked for on every fifth packet.
    #[must_use]
    pub fn for_chip(c: &Chip) -> Self {
        let ath12k = c.family.is_be();
        let elf = matches!(
            c.rev,
            HwRev::Qca6390Hw20
                | HwRev::Wcn6855Hw20
                | HwRev::Wcn6855Hw21
                | HwRev::Qca2066Hw21
                | HwRev::Qca6698aqHw21
                | HwRev::Wcn7850Hw20
                | HwRev::Qcc2072Hw10
                | HwRev::PeachHw20
        );
        let mut board = pattern(13_000, 7);
        if elf {
            board[..4].copy_from_slice(board::ELFMAG);
        }
        let kib = |n: u32| n * 1024;
        let s = |size, ty| MemSeg { size, ty };
        let (mem_request, mem_fallback) = if ath12k {
            let tail = [
                s(kib(64), mem_type::M3_DUMP),
                s(kib(64), mem_type::BDF),
                s(kib(64), mem_type::PAGEABLE),
                s(kib(64), mem_type::MLO_GLOBAL),
            ];
            let mut first = vec![s(kib(1024), mem_type::HOST_DDR)];
            first.extend(tail);
            if c.family == Family::Cnss {
                first.push(s(kib(64), MEM_AFC));
            }
            let mut then = vec![s(kib(256), mem_type::HOST_DDR); 4];
            then.extend(tail);
            (first, then)
        } else {
            (
                vec![
                    s(kib(256), mem_type::HOST_DDR),
                    s(kib(64), mem_type::M3_DUMP),
                    s(kib(64), mem_type::CALDB),
                ],
                [
                    vec![s(kib(64), mem_type::HOST_DDR); 4],
                    vec![s(kib(64), mem_type::M3_DUMP), s(kib(64), mem_type::CALDB)],
                ]
                .concat(),
            )
        };
        Self {
            cap: TargetCap {
                chip_id: 0x2,
                chip_family: 0x4001,
                board_id: 0x106,
                soc_id: 0x400c_0210,
                fw_version: 0x110c_ffff,
                fw_build_timestamp: QmiStr::new(b"2026-12-01 10:00"),
                fw_build_id: QmiStr::new(b"QC_IMAGE_VERSION_STRING=WLAN.MODEL.1.0"),
                eeprom_caldata: 0,
            },
            phy_cap: match c.rev {
                HwRev::Wcn7850Hw20 | HwRev::Qcc2072Hw10 => Some(PhyCap {
                    num_phy: Some(2),
                    board_id: Some(0x106),
                    single_chip_mlo_support: Some(1),
                    dynamic_ddr_support: Some(0),
                }),
                HwRev::Qcn9274Hw10 | HwRev::Qcn9274Hw20 => Some(PhyCap {
                    num_phy: Some(1),
                    board_id: Some(0x106),
                    single_chip_mlo_support: Some(0),
                    dynamic_ddr_support: None,
                }),
                _ => None,
            },
            mem_request,
            mem_fallback,
            board: (board::bdf_type_of(&board), board),
            regdb: (ath12k || c.boot.supports_regdb).then(|| pattern(300, 3)),
            caldata: (!elf && !matches!(c.boot.caldata, ath11k::quirks::CalData::Never))
                .then(|| pattern(7000, 11)),
            m3: pattern(5000, 5),
            aux_uc: match c.boot.aux_uc {
                AuxUc::Never => None,
                AuxUc::Always | AuxUc::WhenCapable => Some(pattern(4500, 9)),
            },
            confirm_rx_every: 5,
        }
    }
}

/// One of each packet Linux drops (`qrtr_endpoint_post()`, `-EINVAL`) or
/// skips (`qmi_handle_message()`: too short, no handler, not decodable).
#[must_use]
pub fn bad_packets() -> Vec<Vec<u8>> {
    let data = |qmi: &[u8]| {
        let to = Address::new(ath11k::qmi::HOST_NODE, ath11k::qmi::HOST_PORT);
        let h = qrtr::Header::new(Kind::Data, Address::new(FW_NODE, WLFW_PORT), to);
        let mut b = vec![0; 64];
        let n = h.encode(&mut b, qmi).expect("room");
        b.truncate(n);
        b
    };
    let ready = data(&[4, 0, 0, 0x21, 0, 0, 0]);
    let mut stray = data(&Command::Hello.bytes());
    stray[4] = Kind::Hello as u8;
    let mut empty = ready[..32].to_vec();
    empty[20] = 0;
    vec![
        ready[..8].to_vec(),                           // no whole header
        [&[9], &ready[1..]].concat(),                  // version
        ready[..36].to_vec(),                          // cut short
        [&ready[..], &[0; 4]].concat(),                // too long
        ready[..39].to_vec(),                          // no padding
        empty,                                         // no payload
        stray,                                         // control traffic to the client's port
        data(&[4, 0, 0]),                              // no whole QMI header
        data(&[4, 0, 0, 0x99, 0, 9, 0, 1, 9]),         // no handler: neither length nor TLV fits
        data(&[4, 0, 0, 0x21, 0, 2, 0, 1, 9]),         // FW_READY that does not decode
        data(&[4, 0, 0, 0x35, 0, 4, 0, 1, 1, 0, 200]), // REQUEST_MEM of 200 segments
        data(&[2, 0xff, 0xff, 0x24, 0, 1, 0, 2]),      // an answer to nothing
    ]
}

impl Wlfw {
    fn dl(dl: &mut Downlink, h: qrtr::Header, payload: &[u8]) {
        let mut out = vec![0u8; h.version.size() + payload.len() + 4];
        let n = h.encode(&mut out, payload).expect("room");
        out.truncate(n);
        dl.push(IPCR_DL, out);
    }

    /// Send a QMI message, with QRTR flow control: every
    /// `confirm_rx_every`th packet asks for `RESUME_TX`, and nothing more
    /// goes out until it comes (`qrtr_tx_wait()`, made strict).
    fn send_data(&mut self, dl: &mut Downlink, qmi: &[u8]) {
        if self.awaiting_resume {
            self.held.push_back(qmi.to_vec());
            return;
        }
        self.pester(dl);
        self.data_sent += 1;
        let every = self.expect.confirm_rx_every;
        let confirm = every != 0 && self.data_sent.is_multiple_of(every);
        self.awaiting_resume = confirm;
        let h = qrtr::Header {
            confirm,
            ..qrtr::Header::new(
                Kind::Data,
                Address::new(FW_NODE, WLFW_PORT),
                Address::new(ath11k::qmi::HOST_NODE, ath11k::qmi::HOST_PORT),
            )
        };
        Self::dl(dl, h, qmi);
    }

    fn pester(&self, dl: &mut Downlink) {
        if self.bad_packets {
            for p in bad_packets() {
                dl.push(IPCR_DL, p);
            }
        }
    }

    fn respond(&mut self, dl: &mut Downlink, txn: u16, msg: u16, err: Option<u16>) {
        let mut b = [0u8; 32];
        let s = err.map_or(Status::OK, Status::failure);
        let n = qmi::respond(&mut b, QmiHeader::request(txn, msg), s).expect("room");
        self.send_data(dl, &b[..n]);
    }

    fn indicate(&mut self, dl: &mut Downlink, msg: u16) {
        let mut b = [0u8; 16];
        let n = QmiHeader::indication(msg)
            .encode(&mut b, &[])
            .expect("room");
        self.send_data(dl, &b[..n]);
    }

    fn request_mem(&mut self, dl: &mut Downlink, segs: Vec<MemSeg>) {
        let r = q::MemRequest::new(&segs).expect("at most 52");
        let mut b = vec![0u8; 1024];
        let n = r.encode(&mut b).expect("room");
        self.mem_requests += 1;
        self.asked = segs;
        self.send_data(dl, &b[..n]);
    }

    #[allow(clippy::unnecessary_wraps)] // reads as the answer it is
    fn refuse_because(&mut self, why: impl Into<String>) -> Option<u16> {
        self.refusals.push(why.into());
        Some(qmi_err::INVALID_ARG)
    }

    fn announce(&mut self, dl: &mut Downlink) {
        if self.flood {
            return;
        }
        if self.announced || !self.started.iter().all(|&s| s) {
            return;
        }
        self.announced = true;
        self.pester(dl);
        let server = Server {
            service: q::wlfw_service(self.instance),
            address: Address::new(FW_NODE, WLFW_PORT),
        };
        for c in [Command::Hello, Command::NewServer(server)] {
            let (from, to) = (Address::control(FW_NODE), Address::control(qrtr::BROADCAST));
            Self::dl(dl, qrtr::Header::new(c.kind(), from, to), &c.bytes());
        }
    }

    /// Is everything the firmware needs in place?
    fn boot_complete(&self) -> bool {
        let file =
            |t: u8, want: &[u8]| self.files.get(&t).is_some_and(|d| d.done && d.data == want);
        let e = &self.expect;
        self.host_cap.is_some()
            && self.mem_ready_sent
            && self.cap_sent
            && file(e.board.0, &e.board.1)
            && e.regdb.as_ref().is_none_or(|r| file(q::bdf_type::REGDB, r))
            && e.caldata.as_ref().is_none_or(|c| {
                if e.cap.eeprom_caldata != 0 {
                    self.files
                        .get(&q::bdf_type::EEPROM)
                        .is_some_and(|d| d.done && d.eeprom)
                } else {
                    file(q::bdf_type::CALDATA, c)
                }
            })
            && self.m3_ok == Some(true)
            && (e.aux_uc.is_none() || self.aux_uc_ok == Some(true))
    }

    fn on_mem(&mut self, m: &Message<'_>) -> Option<u16> {
        let mut g = [MemGrant::default(); q::MAX_NUM_MEM_SEG];
        let Ok(n) = q::decode_respond_mem(m, &mut g) else {
            return Some(qmi_err::MALFORMED);
        };
        if n == 0 {
            // The host could not allocate the big blocks: refuse with error
            // 0 and ask again in chunks.
            return Some(0);
        }
        let g = &g[..n];
        if n != self.asked.len() {
            return self.refuse_because(format!("{n} segments for {} asked", self.asked.len()));
        }
        let align = if self.ath12k { 64 * 1024 } else { 4096 };
        for (i, (s, a)) in g.iter().zip(&self.asked).enumerate() {
            if (s.size, s.ty) != (a.size, a.ty) {
                return self.refuse_because(format!("segment {i} is {s:?}, asked {a:?}"));
            }
            let provided = !self.ath12k || self.cnss || matches!(a.ty, 1 | 3 | 4 | 8 | 9 | 0xb);
            if provided && (s.addr == 0 || s.addr % align != 0) {
                return self.refuse_because(format!("segment {i} at {:#x}", s.addr));
            }
            for t in &g[..i] {
                let (a0, a1) = (s.addr, s.addr + u64::from(s.size));
                if s.addr != 0 && t.addr != 0 && a0 < t.addr + u64::from(t.size) && t.addr < a1 {
                    return self.refuse_because(format!("segment {i} overlaps"));
                }
            }
        }
        self.mem = g.to_vec();
        self.mem_check = true;
        None
    }

    fn on_bdf(&mut self, m: &Message<'_>) -> Option<u16> {
        let Ok(s) = q::BdfSegment::decode(m) else {
            return Some(qmi_err::MALFORMED);
        };
        if !self.cap_sent {
            return self.refuse_because("BDF_DOWNLOAD before CAP");
        }
        if s.file_id != self.expect.cap.board_id {
            return self.refuse_because(format!("file_id {:#x}", s.file_id));
        }
        let f = self.files.entry(s.bdf_type).or_default();
        let why = if s.seg_id != f.next_seg || f.done {
            Some(format!(
                "type {} segment {} out of order",
                s.bdf_type, s.seg_id
            ))
        } else if let Some(d) = s.data {
            // `total_size` is what remains, this segment included.
            if f.next_seg == 0 {
                f.total = s.total_size;
            }
            if s.total_size as usize + f.data.len() == f.total as usize {
                f.data.extend_from_slice(d);
                None
            } else {
                Some(format!(
                    "total_size {} after {} bytes",
                    s.total_size,
                    f.data.len()
                ))
            }
        } else {
            f.eeprom = s.bdf_type == q::bdf_type::EEPROM;
            None
        };
        if let Some(why) = why {
            return self.refuse_because(why);
        }
        let f = self.files.entry(s.bdf_type).or_default();
        f.next_seg += 1;
        f.file_id = s.file_id;
        f.done = s.end;
        None
    }
}

impl Firmware for Wlfw {
    fn on_start(&mut self, chan: u32, dl: &mut Downlink) {
        if chan == IPCR_UL {
            // A (re)started uplink is a new host session: the whole boot
            // exchange again.
            let keep = Self {
                instance: self.instance,
                ath12k: self.ath12k,
                cnss: self.cnss,
                expect: self.expect.clone(),
                ready_after: self.ready_after,
                refuse: self.refuse,
                bad_packets: self.bad_packets,
                flood: self.flood,
                bad_answer: self.bad_answer,
                requests: core::mem::take(&mut self.requests),
                ..Self::default()
            };
            *self = keep;
            self.started = [true, false];
        }
        if chan == IPCR_DL {
            self.started[1] = true;
        }
        self.announce(dl);
    }

    #[allow(clippy::many_single_char_names)]
    fn on_ul(&mut self, chan: u32, bytes: &[u8], dl: &mut Downlink) {
        if chan != IPCR_UL {
            return;
        }
        let Ok(f) = qrtr::Frame::parse(bytes) else {
            return;
        };
        let h = f.header;
        if h.kind == Kind::ResumeTx && h.destination.port == WLFW_PORT {
            self.resumes += 1;
            self.awaiting_resume = false;
            while !self.awaiting_resume
                && let Some(p) = self.held.pop_front()
            {
                self.send_data(dl, &p);
            }
            return;
        }
        if h.kind != Kind::Data || h.destination.port != WLFW_PORT {
            return;
        }
        let Ok(m) = Message::parse(f.payload) else {
            return;
        };
        if m.header.kind != qmi::Kind::Request {
            return;
        }
        let (txn, id) = (m.header.transaction, m.header.id);
        self.requests.push(id);
        if self.refuse == Some(id) {
            self.respond(dl, txn, id, Some(qmi_err::OUT_OF_ORDER));
            return;
        }
        if self.bad_answer == Some(id) {
            let mut b = [0u8; 16];
            let n = QmiHeader::request(txn, id)
                .response()
                .encode(&mut b, &[2, 4, 0, 0, 0])
                .expect("room");
            self.send_data(dl, &b[..n]);
            return;
        }
        let err = match id {
            q::msg::IND_REGISTER => {
                self.fw_ready_enable = m.u8(0x10) == Ok(1);
                self.mem_indications = m.u8(0x16) == Ok(1) && m.u8(0x17) == Ok(1);
                None
            }
            q::msg::PHY_CAP => match self.expect.phy_cap {
                Some(p) => {
                    let mut b = [0u8; 64];
                    let n = p.encode(&mut b, txn).expect("room");
                    self.send_data(dl, &b[..n]);
                    return;
                }
                None => Some(qmi_err::OUT_OF_ORDER),
            },
            q::msg::HOST_CAP => match HostCap::decode(&m) {
                Ok(c) if c.bdf_support == Some(1) && c.m3_support == Some(1) => {
                    self.host_cap = Some(c);
                    if let Ok(p) = q::Platform::decode(&m) {
                        self.platform = (p.wake_msi, p.name.map(Into::into), p.build_type);
                    }
                    self.respond(dl, txn, id, None);
                    if self.mem_indications {
                        let segs = self.expect.mem_request.clone();
                        self.request_mem(dl, segs);
                    } else {
                        self.refusals
                            .push("no memory indications registered".into());
                    }
                    return;
                }
                Ok(c) => self.refuse_because(format!("host cap {c:?}")),
                Err(_) => Some(qmi_err::MALFORMED),
            },
            q::msg::RESPOND_MEM => {
                let e = self.on_mem(&m);
                self.respond(dl, txn, id, e);
                if e == Some(0) {
                    let segs = self.expect.mem_fallback.clone();
                    if !segs.is_empty() {
                        self.request_mem(dl, segs);
                    }
                }
                return;
            }
            q::msg::CAP if self.mem_ready_sent => {
                let mut b = vec![0u8; 512];
                let mut n = self.expect.cap.encode(&mut b, txn).expect("room");
                if self.expect.aux_uc.is_some() {
                    // `fw_caps` after the TLVs `TargetCap` knows.
                    b[n..n + 3].copy_from_slice(&[0x1a, 8, 0]);
                    b[n + 3..n + 11].copy_from_slice(&q::FW_CAP_AUX_UC.to_le_bytes());
                    n += 11;
                    let len = (n - q::HDR_LEN) as u16;
                    b[5..7].copy_from_slice(&len.to_le_bytes());
                }
                self.cap_sent = true;
                self.send_data(dl, &b[..n]);
                return;
            }
            q::msg::BDF_DOWNLOAD => self.on_bdf(&m),
            q::msg::M3_INFO => match q::decode_m3_info(&m) {
                Ok(v) => {
                    self.m3 = Some(v);
                    self.m3_ok = None;
                    None
                }
                Err(_) => Some(qmi_err::MALFORMED),
            },
            q::msg::AUX_UC_INFO if self.m3.is_none() => {
                self.refuse_because("AUX_UC_INFO before M3_INFO")
            }
            q::msg::AUX_UC_INFO => match q::decode_aux_uc_info(&m) {
                Ok(v) => {
                    self.aux_uc = Some(v);
                    self.aux_uc_ok = None;
                    None
                }
                Err(_) => Some(qmi_err::MALFORMED),
            },
            q::msg::QDSS_CONFIG => match (m.get(0x11), m.get(0x12)) {
                (Ok(Some(seg)), Ok(Some(data))) if data.len() >= 2 => {
                    if seg == [0; 4] {
                        self.qdss.clear();
                    }
                    self.qdss.extend_from_slice(&data[2..]);
                    None
                }
                _ => Some(qmi_err::MALFORMED),
            },
            q::msg::WLAN_INI => {
                self.wlan_ini = true;
                None
            }
            q::msg::WLAN_CFG if self.ready => {
                if let Ok(Some(v)) = m.get(0x11) {
                    self.pipes = v.first().copied().unwrap_or(0) as usize;
                }
                let shadow = if self.ath12k { 0x17 } else { 0x14 };
                if let Ok(Some(v)) = m.get(shadow) {
                    self.shadow = v[1..]
                        .as_chunks::<4>()
                        .0
                        .iter()
                        .map(|c| u32::from_le_bytes(*c))
                        .collect();
                }
                None
            }
            q::msg::WLAN_MODE if self.ready && m.u32(0x01) == Ok(q::mode::COLD_BOOT) => {
                self.calibrated = true;
                None
            }
            q::msg::WLAN_MODE if self.ready && m.u32(0x01) == Ok(q::mode::OFF) => None,
            q::msg::WLAN_MODE if self.ready && self.pipes != 0 => {
                if m.u32(0x01) == Ok(q::mode::NORMAL) {
                    self.mode_on = true;
                }
                None
            }
            q::msg::CAP | q::msg::WLAN_CFG | q::msg::WLAN_MODE => {
                self.refuse_because(format!("message {id:#x} out of order"))
            }
            _ => None,
        };
        self.respond(dl, txn, id, err);
        if id == q::msg::WLAN_MODE && core::mem::take(&mut self.calibrated) {
            self.indicate(dl, q::msg::COLD_BOOT_CAL_DONE_IND);
        }
    }

    fn poll(&mut self, now: Instant, dl: &mut Downlink) -> Option<Instant> {
        while self.flood && dl.len() < 64 {
            dl.push(IPCR_DL, [9u8; 32]);
        }
        if !self.mem.is_empty() && !self.mem_check && !self.mem_ready_sent {
            self.mem_ready_sent = true;
            self.indicate(dl, q::msg::FW_MEM_READY_IND);
        }
        if self.ready || !self.boot_complete() {
            return None;
        }
        let at = *self.ready_at.get_or_insert(now + self.ready_after);
        if now < at {
            return Some(at);
        }
        self.ready = true;
        if self.fw_ready_enable {
            self.indicate(dl, q::msg::FW_READY_IND);
        }
        self.indicate(dl, q::msg::FW_INIT_DONE_IND);
        None
    }
}

// ---------------------------------------------------------------------
// Copy Engine hardware.
// ---------------------------------------------------------------------

/// One SRNG as the device sees it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Srng {
    base: u64,
    /// Ring size in dwords.
    size: u32,
    entry: u32,
    /// The host's pointer-word address (`TP_ADDR`/`HP_ADDR`).
    ptr_addr: u64,
    enabled: bool,
    /// Host-moved pointer (source rings: hp; destination rings: tp).
    host: u32,
    /// Device-moved pointer.
    dev: u32,
    max_len: u32,
}

impl Srng {
    fn next(&self, p: u32) -> u32 {
        (p + self.entry) % self.size.max(1)
    }
    fn slot(&self, p: u32) -> BusAddr {
        BusAddr(self.base + u64::from(p) * 4)
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct CePipe {
    src: Srng,
    dst: Srng,
    status: Srng,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Ring {
    Src,
    Dst,
    Status,
}

// ---------------------------------------------------------------------
// The HTC/WMI target.
// ---------------------------------------------------------------------

/// The firmware's HTC/WMI side.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Target {
    ready_sent: bool,
    /// Connected endpoints: `(eid, service)`.
    pub endpoints: Vec<(u8, u16)>,
    /// `SETUP_COMPLETE_EX` arrived.
    pub started: bool,
    /// WMI commands seen, by id.
    pub wmi_cmds: Vec<u32>,
    /// HTT frames echoed.
    pub htt_echoed: usize,
    /// Refuse connects of this service.
    pub refuse: Option<u16>,
    /// Never send `READY`.
    pub mute: bool,
}

/// Faults only the device can express.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The firmware crashes: MHI SYS_ERR (into RDDM when configured), the
    /// Copy Engines stop.
    Crash,
    /// The next status descriptor reports length zero.
    ZeroLength,
    /// The next pointer word written is out of range.
    BadPointer,
    /// HTC `READY` is never sent.
    NoHtcReady,
    /// Refuse HTC connects of this service.
    RefuseService(u16),
    /// Refuse QMI requests with this id.
    RefuseQmi(u16),
    /// Packets Linux drops or skips come before every message
    /// ([`bad_packets`]).
    BadPackets,
    /// Packets of an unknown version come without end, and nothing else.
    PacketFlood,
    /// The answer to QMI requests with this id does not decode.
    BadAnswer(u16),
    /// Leave the bus once the first board-data segment arrived.
    VanishInBoardDownload,
}

/// The device.
#[derive(Debug)]
pub struct Ath11kModel {
    cfg: ModelConfig,
    chip: &'static Chip,
    presence: Presence,
    window: u32,
    bar: BTreeMap<usize, u32>,
    soc: BTreeMap<u32, u32>,
    shadow: [u32; 40],
    mhi: MhiEngine<Wlfw>,
    ces: Vec<CePipe>,
    /// Messages waiting for a receive buffer: `(pipe, bytes, meta)`.
    pending: VecDeque<(u8, Vec<u8>, u16)>,
    target: Target,
    crashed: bool,
    zero_len: bool,
    bad_ptr: bool,
    vanish_in_bdf: bool,
    /// Global resets seen.
    pub global_resets: u32,
}

impl Ath11kModel {
    /// A powered-on device in PBL.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let chip = cfg.chip();
        let fw = Wlfw {
            instance: chip.qmi_service_ins_id,
            ath12k: chip.family.is_be(),
            cnss: chip.family == Family::Cnss,
            expect: cfg.expect.clone(),
            ready_after: cfg.fw_ready_latency,
            ..Wlfw::default()
        };
        Self {
            mhi: MhiEngine::new(cfg.mhi.clone(), fw),
            chip,
            presence: Presence::new(regs::BAR_LEN),
            window: 0,
            bar: BTreeMap::new(),
            soc: BTreeMap::new(),
            shadow: [0; 40],
            ces: vec![CePipe::default(); chip.ce_count()],
            pending: VecDeque::new(),
            target: Target::default(),
            crashed: false,
            zero_len: false,
            bad_ptr: false,
            vanish_in_bdf: false,
            global_resets: 0,
            cfg,
        }
    }

    /// The configuration.
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// The MHI engine.
    pub fn mhi(&self) -> &MhiEngine<Wlfw> {
        &self.mhi
    }
    /// The WLFW firmware.
    pub fn wlfw(&self) -> &Wlfw {
        self.mhi.firmware()
    }
    /// The HTC/WMI target.
    pub fn target(&self) -> &Target {
        &self.target
    }
    /// The window register.
    pub const fn window(&self) -> u32 {
        self.window
    }
    /// The SoC register file.
    pub fn soc(&self, addr: u32) -> u32 {
        self.soc.get(&addr).copied().unwrap_or(0)
    }

    /// Inject a fault.
    pub fn inject(&mut self, cx: &mut Ctx, f: Fault) {
        match f {
            Fault::Crash => {
                self.crashed = true;
                self.mhi.inject(cx, mhi_model::Fault::SysErr);
            }
            Fault::ZeroLength => self.zero_len = true,
            Fault::BadPointer => self.bad_ptr = true,
            Fault::NoHtcReady => self.target.mute = true,
            Fault::RefuseService(s) => self.target.refuse = Some(s),
            Fault::BadPackets => self.mhi.firmware_mut().bad_packets = true,
            Fault::PacketFlood => self.mhi.firmware_mut().flood = true,
            Fault::BadAnswer(m) => self.mhi.firmware_mut().bad_answer = Some(m),
            Fault::RefuseQmi(m) => self.mhi.firmware_mut().refuse = Some(m),
            Fault::VanishInBoardDownload => self.vanish_in_bdf = true,
        }
    }

    /// The board drops WLAN_EN and raises it again: a chip fresh in PBL.
    /// Faults that describe the firmware stay.
    pub fn power_cycle(&mut self) {
        let (refuse, mute) = (self.target.refuse, self.target.mute);
        *self = Self::new(self.cfg.clone());
        self.target.refuse = refuse;
        self.target.mute = mute;
    }

    /// The device leaves the bus: every read is all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.mhi.vanish();
    }

    /// The firmware's own use of host memory: it stamps every segment it
    /// was granted ([`FW_MEM_STAMP`]) and reads the M3 image back.
    fn firmware_dma(&mut self, cx: &mut Ctx) {
        let expect_m3 = self.cfg.expect.m3.clone();
        let fw = self.mhi.firmware_mut();
        if fw.mem_check {
            fw.mem_check = false;
            for g in fw.mem.clone() {
                if g.addr != 0 && g.size as usize >= FW_MEM_STAMP.len() {
                    cx.write(BusAddr(g.addr), FW_MEM_STAMP);
                }
            }
        }
        if let (Some((addr, size)), None) = (fw.m3, fw.m3_ok) {
            let mut got = vec![0u8; size as usize];
            if addr != 0 {
                cx.read(BusAddr(addr), &mut got);
            }
            let ok = addr != 0 && got == expect_m3;
            if !ok {
                fw.refusals
                    .push(format!("M3 at {addr:#x} ({size} bytes) is not the image"));
            }
            fw.m3_ok = Some(ok);
        }
        if let (Some((addr, size)), None, Some(want)) =
            (fw.aux_uc, fw.aux_uc_ok, &self.cfg.expect.aux_uc)
        {
            let mut got = vec![0u8; size as usize];
            cx.read(BusAddr(addr), &mut got);
            let ok = got == *want;
            if !ok {
                fw.refusals.push(format!(
                    "auxiliary microcode at {addr:#x} ({size} bytes) is not the image"
                ));
            }
            fw.aux_uc_ok = Some(ok);
        }
    }

    /// Queue a message from the target on pipe `pipe`.
    pub fn send_to_host(&mut self, cx: &mut Ctx, pipe: u8, bytes: Vec<u8>, meta: u16) {
        self.pending.push_back((pipe, bytes, meta));
        self.deliver(cx);
    }

    // --- addressing ---------------------------------------------------

    fn soc_of(&self, bar: usize) -> Option<u32> {
        let off = bar as u32 & WINDOW_RANGE_MASK;
        let page = match bar as u32 / WINDOW_START {
            1 => self.window & 0x3f,
            2 => (self.window >> 6) & 0x3f,
            3 => (self.window >> 12) & 0x3f,
            _ => return None,
        };
        Some(page << 19 | off)
    }

    /// Which CE ring register an SoC address is: `(pipe, ring, group-2?, offset)`.
    fn ce_reg(&self, a: u32) -> Option<(usize, Ring, bool, u32)> {
        let r = self.chip.regs;
        let stride = r.ce_stride();
        for (block, is_dst) in [(r.ce0_src, false), (r.ce0_dst, true)] {
            if a < block {
                continue;
            }
            let rel = a - block;
            let pipe = (rel / stride) as usize;
            let off = rel % stride;
            if pipe >= self.ces.len() || off >= 0x1000 {
                continue;
            }
            return Some(match (is_dst, off) {
                (false, o) if o >= 0x400 => (pipe, Ring::Src, true, o - 0x400),
                (false, o) => (pipe, Ring::Src, false, o),
                (true, o) if o >= 0x408 => (pipe, Ring::Status, true, o - 0x408),
                (true, o) if o >= 0x400 => (pipe, Ring::Dst, true, o - 0x400),
                (true, o) if (0x58..0xb0).contains(&o) => (pipe, Ring::Status, false, o - 0x58),
                (true, o) => (pipe, Ring::Dst, false, o),
            });
        }
        None
    }

    fn ring(&mut self, pipe: usize, r: Ring) -> &mut Srng {
        let p = &mut self.ces[pipe];
        match r {
            Ring::Src => &mut p.src,
            Ring::Dst => &mut p.dst,
            Ring::Status => &mut p.status,
        }
    }

    fn soc_read(&mut self, a: u32) -> u32 {
        if let Some((pipe, r, g2, off)) = self.ce_reg(a) {
            let s = *self.ring(pipe, r);
            return match (g2, off) {
                (true, 0) => {
                    if r == Ring::Status {
                        s.dev
                    } else {
                        s.host
                    }
                }
                (true, 4) => {
                    if r == Ring::Status {
                        s.host
                    } else {
                        s.dev
                    }
                }
                _ => self.soc(a),
            };
        }
        match a {
            soc::TCSR_SOC_HW_SUB_VER => self.cfg.sub_version,
            _ => self.soc(a),
        }
    }

    fn soc_write(&mut self, cx: &mut Ctx, a: u32, v: u32) {
        if let Some((pipe, r, g2, off)) = self.ce_reg(a) {
            self.ce_write(cx, pipe, r, g2, off, v);
            return;
        }
        self.soc.insert(a, v);
    }

    fn ce_write(&mut self, cx: &mut Ctx, pipe: usize, r: Ring, g2: bool, off: u32, v: u32) {
        let s = self.ring(pipe, r);
        if g2 {
            match (r, off) {
                (Ring::Status, 4) | (Ring::Src | Ring::Dst, 0) => s.host = v,
                _ => s.dev = v,
            }
            match r {
                Ring::Src => self.consume(cx, pipe),
                Ring::Dst | Ring::Status => self.deliver(cx),
            }
            return;
        }
        let producer = r != Ring::Status;
        match off {
            0x00 => s.base = (s.base & !0xffff_ffff) | u64::from(v),
            0x04 => {
                s.base = (s.base & 0xffff_ffff) | u64::from(v & 0xff) << 32;
                s.size = (v >> 8) & 0xf_ffff;
            }
            0x08 => s.entry = v & 0xff,
            0x10 => s.enabled = v & regs::srng::misc::SRNG_ENABLE != 0,
            0x1c if producer => s.ptr_addr = (s.ptr_addr & !0xffff_ffff) | u64::from(v),
            0x20 if producer => s.ptr_addr = (s.ptr_addr & 0xffff_ffff) | u64::from(v) << 32,
            0x14 if !producer => s.ptr_addr = (s.ptr_addr & !0xffff_ffff) | u64::from(v),
            0x18 if !producer => s.ptr_addr = (s.ptr_addr & 0xffff_ffff) | u64::from(v) << 32,
            0xb0 if r == Ring::Dst => s.max_len = v & 0xffff,
            _ => {}
        }
    }

    fn write_ptr(&mut self, cx: &mut Ctx, pipe: usize, r: Ring) {
        let bad = std::mem::take(&mut self.bad_ptr);
        let s = *self.ring(pipe, r);
        let v = if bad { s.size + 1 } else { s.dev };
        cx.write_u32_le(BusAddr(s.ptr_addr), v);
    }

    /// Consume host → target descriptors on `pipe`.
    fn consume(&mut self, cx: &mut Ctx, pipe: usize) {
        if self.crashed {
            return;
        }
        loop {
            let s = self.ces[pipe].src;
            if !s.enabled || s.size == 0 || s.dev == s.host {
                return;
            }
            let mut raw = [0u8; 16];
            cx.read(s.slot(s.dev), &mut raw);
            let d = SrcDesc::decode(&raw);
            let mut bytes = vec![0u8; d.len as usize];
            cx.read(BusAddr(d.addr), &mut bytes);
            self.ces[pipe].src.dev = s.next(s.dev);
            self.write_ptr(cx, pipe, Ring::Src);
            self.on_frame(cx, pipe as u8, &bytes);
        }
    }

    /// Put waiting messages into posted receive buffers.
    fn deliver(&mut self, cx: &mut Ctx) {
        let mut keep = VecDeque::new();
        while let Some((pipe, bytes, meta)) = self.pending.pop_front() {
            let p = pipe as usize;
            let Some(c) = self.ces.get(p).copied() else {
                continue;
            };
            let (d, st) = (c.dst, c.status);
            let posted = d.enabled && st.enabled && d.size != 0 && d.dev != d.host;
            if !posted || self.crashed {
                keep.push_back((pipe, bytes, meta));
                continue;
            }
            let mut raw = [0u8; 8];
            cx.read(d.slot(d.dev), &mut raw);
            let buf = DstDesc::decode(&raw);
            let len = bytes.len().min(d.max_len.max(1) as usize);
            cx.write(BusAddr(buf.addr), &bytes[..len]);
            let len = if std::mem::take(&mut self.zero_len) {
                0
            } else {
                len as u16
            };
            let sd = StatusDesc {
                len,
                meta,
                ring_id: 80 + pipe,
                loop_cnt: 1,
                byte_swap: false,
            };
            cx.write(st.slot(st.dev), &sd.encode());
            self.ces[p].dst.dev = d.next(d.dev);
            self.ces[p].status.dev = st.next(st.dev);
            self.write_ptr(cx, p, Ring::Dst);
            self.write_ptr(cx, p, Ring::Status);
        }
        self.pending = keep;
    }

    // --- the HTC/WMI target ---------------------------------------------

    fn dl_pipe(&self, service: u16) -> u8 {
        self.chip.service_pipes(service).map_or(1, |(_, dl)| dl)
    }

    fn htc_send(
        &mut self,
        cx: &mut Ctx,
        eid: u8,
        service: u16,
        payload: &[u8],
        credit: Option<u8>,
    ) {
        let trailer: Vec<u8> = credit.map_or(Vec::new(), |e| {
            vec![htc::RECORD_CREDITS, 4, 0, 0, e, 1, 0, 0]
        });
        let h = Header {
            eid,
            flags: if trailer.is_empty() {
                0
            } else {
                htc::FLAG_TRAILER_PRESENT
            },
            payload_len: (payload.len() + trailer.len()) as u16,
            ctrl0: trailer.len() as u8,
            ctrl1: 0,
        };
        let mut f = h.encode().to_vec();
        f.extend_from_slice(payload);
        f.extend_from_slice(&trailer);
        let pipe = self.dl_pipe(service);
        self.send_to_host(cx, pipe, f, u16::from(eid));
    }

    fn maybe_ready(&mut self, cx: &mut Ctx) {
        if self.target.ready_sent
            || self.target.mute
            || self.crashed
            || !self.mhi.firmware().mode_on
        {
            return;
        }
        self.target.ready_sent = true;
        let r = Ready {
            credit_count: self.cfg.credits,
            credit_size: self.cfg.credit_size,
            max_endpoints: 8,
        };
        self.htc_send(cx, 0, svc::RSVD_CTRL, &r.encode(), None);
    }

    fn service_of(&self, eid: u8) -> Option<u16> {
        self.target
            .endpoints
            .iter()
            .find(|e| e.0 == eid)
            .map(|e| e.1)
    }

    fn on_frame(&mut self, cx: &mut Ctx, _pipe: u8, frame: &[u8]) {
        let Ok(f) = Frame::parse(frame) else { return };
        let p = &frame[f.payload.0..f.payload.1];
        let eid = f.hdr.eid;
        if eid == 0 {
            if let Ok(c) = ConnectService::decode(p) {
                let refused = self.target.refuse == Some(c.service)
                    || self.chip.service_pipes(c.service).is_none();
                let new = self.target.endpoints.len() as u8 + 1;
                let resp = ConnectResponse {
                    service: c.service,
                    status: if refused {
                        htc::status::NOT_FOUND
                    } else {
                        htc::status::SUCCESS
                    },
                    eid: new,
                    max_msg_size: 2048,
                };
                if !refused {
                    self.target.endpoints.push((new, c.service));
                }
                self.htc_send(cx, 0, svc::RSVD_CTRL, &resp.encode(), None);
            } else if htc::message_id(p) == Ok(htc::msg::SETUP_COMPLETE_EX) {
                self.target.started = true;
                if let Some(&(e, s)) = self
                    .target
                    .endpoints
                    .iter()
                    .find(|e| e.1 == svc::WMI_CONTROL)
                {
                    let mut out = [0u8; 256];
                    let body = [0u8; wmi::SERVICE_READY_EVENT_LEN];
                    let n = wmi::build(
                        &mut out,
                        wmi::id::SERVICE_READY_EVENT,
                        &[(wmi::tag::SERVICE_READY_EVENT, &body)],
                    )
                    .unwrap();
                    self.htc_send(cx, e, s, &out[..n], None);
                }
            }
            return;
        }
        let Some(service) = self.service_of(eid) else {
            return;
        };
        let credit = if self.chip.credit_flow && svc::is_wmi_control(service) {
            Some(eid)
        } else {
            None
        };
        match service {
            s if svc::is_wmi_control(s) => {
                let Ok((id, body)) = wmi::split(p) else {
                    return;
                };
                self.target.wmi_cmds.push(id);
                let mut out = [0u8; 2048];
                let n = if id == wmi::id::INIT_CMD {
                    let r = ReadyEvent {
                        abi_version: 1,
                        mac_addr: self.cfg.mac,
                        status: 0,
                        num_total_peers: 33,
                        num_extra_peers: 0,
                    };
                    wmi::build(
                        &mut out,
                        wmi::id::READY_EVENT,
                        &[(wmi::tag::READY_EVENT, &r.encode())],
                    )
                    .unwrap()
                } else {
                    out[..4].copy_from_slice(&wmi::cmd_header(id));
                    out[4..4 + body.len()].copy_from_slice(body);
                    4 + body.len()
                };
                self.htc_send(cx, eid, s, &out[..n], credit);
            }
            svc::HTT_DATA_MSG => {
                self.target.htt_echoed += 1;
                self.htc_send(cx, eid, service, p, None);
            }
            _ => {}
        }
    }

    // --- BAR access -----------------------------------------------------

    fn read32(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        if self.mhi.serves(offset) {
            return self.mhi.mmio_read(cx, offset, Width::W32) as u32;
        }
        let shadow = self.chip.regs.shadow_base as usize;
        if shadow != 0 && (shadow..shadow + 40 * 4).contains(&offset) {
            return self.shadow[(offset - shadow) / 4];
        }
        match offset {
            o if o == regs::TCSR_SOC_HW_VERSION.offset => self.cfg.soc_version,
            o if o == self.chip.window_reg => self.window | regs::WINDOW_ENABLE_BIT,
            o if o < WINDOW_START as usize => self.bar.get(&o).copied().unwrap_or(0),
            o => match self.soc_of(o) {
                Some(a) => self.soc_read(a),
                None => 0,
            },
        }
    }

    fn write32(&mut self, cx: &mut Ctx, offset: usize, v: u32) {
        if self.mhi.serves(offset) {
            self.mhi.mmio_write(cx, offset, Width::W32, u64::from(v));
            if self.mhi.firmware().flood
                && let Some(at) = self.mhi.tick(cx)
            {
                // Faster than the host: a slot is filled as it is handed
                // back, before the host looks again.
                cx.wake_at(at);
            }
            return;
        }
        let shadow = self.chip.regs.shadow_base as usize;
        if shadow != 0 && (shadow..shadow + 40 * 4).contains(&offset) {
            let i = (offset - shadow) / 4;
            self.shadow[i] = v;
            if let Some(&target) = self.mhi.firmware().shadow.get(i)
                && let Some((pipe, r, true, off)) = self.ce_reg(target)
            {
                self.ce_write(cx, pipe, r, true, off, v);
            }
            return;
        }
        match offset {
            o if o == self.chip.window_reg => self.window = v & !regs::WINDOW_ENABLE_BIT,
            o if o == regs::PCIE_SOC_GLOBAL_RESET.offset => {
                let was = self.bar.get(&o).copied().unwrap_or(0);
                if was & 1 != 0 && v & 1 == 0 {
                    // Out of global reset: the window register is cleared.
                    self.window = 0;
                    self.global_resets += 1;
                    // The SoC restarts: the Copy Engines and the target forget.
                    self.ces = vec![CePipe::default(); self.chip.ce_count()];
                    self.pending.clear();
                    self.target = Target {
                        refuse: self.target.refuse,
                        mute: self.target.mute,
                        ..Target::default()
                    };
                    self.crashed = false;
                }
                self.bar.insert(o, v);
            }
            o if o < WINDOW_START as usize => {
                self.bar.insert(o, v);
            }
            o => {
                if let Some(a) = self.soc_of(o) {
                    self.soc_write(cx, a, v);
                }
            }
        }
    }
}

impl Device for Ath11kModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        match width {
            Width::W32 => u64::from(self.read32(cx, offset)),
            Width::W64 => {
                u64::from(self.read32(cx, offset)) | u64::from(self.read32(cx, offset + 4)) << 32
            }
            _ => {
                let w = self.read32(cx, offset & !3);
                u64::from(w >> ((offset & 3) * 8)) & width.mask()
            }
        }
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        match width {
            Width::W64 => {
                self.write32(cx, offset, value as u32);
                self.write32(cx, offset + 4, (value >> 32) as u32);
            }
            _ => self.write32(cx, offset, value as u32),
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        self.firmware_dma(cx);
        let t = self.cfg.expect.board.0;
        if self.vanish_in_bdf && self.mhi.firmware().files.contains_key(&t) {
            self.vanish();
            return None;
        }
        let next = self.mhi.tick(cx);
        self.maybe_ready(cx);
        self.deliver(cx);
        next
    }

    fn irq_asserted(&self) -> bool {
        !self.mhi.asserted_vectors().is_empty()
    }

    fn asserted_vectors(&self) -> Vec<u16> {
        self.mhi.asserted_vectors()
    }
}

/// The SBL and AMSS bytes a model expects for an image of `len` bytes
/// built by [`image`]: the first `sbl_size` bytes go over BHI, the rest
/// over BHIe (`mhi_fw_load_handler()` with `fbc_download`).
#[must_use]
pub fn image(len: usize) -> Vec<u8> {
    (0..len).map(|i| (i * 7 + i / 251) as u8).collect()
}

/// A model configuration that checks the image `fw` is delivered (the
/// first `sbl_size` bytes by BHI, the whole image by BHIe, as ath11k's
/// `fbc_download` does).
#[must_use]
pub fn with_image(mut cfg: ModelConfig, fw: &[u8], sbl_size: usize) -> ModelConfig {
    cfg.mhi.sbl = Some(fw[..sbl_size.min(fw.len())].to_vec());
    cfg.mhi.amss = Some(fw.to_vec());
    cfg
}
