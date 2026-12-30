//! The QMI exchange that takes the firmware from MHI mission mode to
//! running (`qmi.c` of ath11k and ath12k): [`Controller::qmi_bring_up`]
//! over a [`QmiLink`], with the files the caller loaded ([`FwFiles`]) and
//! the firmware-memory pool ([`FwMem`]).
//!
//! | Step | Here | Linux |
//! |------|------|-------|
//! | server | `wait_server` | `ath11k_qmi_ops_new_server()` |
//! | PHY caps (ath12k) | `PHY_CAP`, failure ignored | `ath12k_qmi_phy_cap_send()` |
//! | indications | `IND_REGISTER` (memory indications on) | `ath11k_qmi_fw_ind_register_send()` |
//! | host caps | `HOST_CAP` from [`host_cap`] | `ath11k_qmi_host_cap_send()`, `ath12k_host_cap_parse_mlo()` |
//! | memory | `REQUEST_MEM_IND` → [`FwMem::assign`] → `RESPOND_MEM` (delayed answers retried) | `ath11k_qmi_msg_mem_request_cb()`, `ath11k_qmi_respond_fw_mem_request()` |
//! | memory ready | `FW_MEM_READY_IND` | `ATH11K_QMI_EVENT_FW_MEM_READY` |
//! | target caps | `CAP` → [`Detected::target`](crate::Detected) | `ath11k_qmi_request_target_cap()` |
//! | regdb | `BDF_DOWNLOAD` type 4 (ath11k `supports_regdb`, failure ignored; ath12k always) | `ath11k_qmi_load_bdf_qmi(ab, true)` |
//! | board data | [`board::select`] → `BDF_DOWNLOAD` in 6 KiB segments | `ath11k_core_fetch_bdf()`, `ath11k_qmi_load_file_target_mem()` |
//! | calibration | EEPROM request or `caldata` (per [`CalData`]) | `ath11k_qmi_load_bdf_qmi()` |
//! | M3, auxiliary microcode | `M3_INFO` with the caller's `m3.bin` buffer; `AUX_UC_INFO` with [`FwMem::aux_uc`] where the chip takes it | `ath11k_qmi_wlanfw_m3_info_send()`, `ath12k_qmi_wlanfw_aux_uc_info_send()` |
//! | ready | `FW_READY` (or `FW_INIT_DONE`) | `ATH11K_QMI_EVENT_FW_READY` / `_FW_INIT_DONE` |
//! | start | `WLAN_INI`, `WLAN_CFG` (CE pipes, services, shadow registers), `WLAN_MODE` | `ath11k_qmi_firmware_start()` |
//!
//! Peach follows `cnss2` where it differs ([`Family::Cnss`]): no `PHY_CAP`
//! (one chip of two links is fixed), its own indications and platform
//! fields, a regulatory database whose failure is ignored.
//!
//! Linux runs these from a workqueue fed by indication callbacks; here
//! they are one sequence, with indications that arrive early held in the
//! link's [`Latch`](crate::qmi_link::Latch).

use hw::wait::Bound;
use hw::{DmaBuffer, Hal, Mmio, lifecycle, log};
use qmi::Message;

use crate::ctrl::{Config, Controller, State};
use crate::error::{Error, Fault, Invalid, Result, Wait, from_qmi};
use crate::fwmem::{FwMem, Placement, Rules};
use crate::hal::ShadowPlan;
use crate::qmi_link::{QmiLink, SCRATCH};
use crate::quirks::{AuxUc, CalData, Chip, Family};
use crate::wire::board::{self, BoardId, Ie};
use crate::wire::qmi::{
    self as q, BdfSegment, HostCap, Indication, MAX_NUM_MLO_CHIPS, MAX_NUM_MLO_LINKS_PER_CHIP, Mlo,
    MloChip, PhyCap, PmuParam, ShadowTlv, TargetCap, bdf_type,
};

/// Takes the voltages that the firmware asks for as soon as it has said
/// them, before it gets its board data. The regulators behind the chip's
/// inputs are the board's. linux: `cnss_aop_ol_cpr_cfg_setup()`
pub struct PmuSink<'a>(pub &'a mut (dyn FnMut(&[PmuParam]) + Send + Sync));
impl core::fmt::Debug for PmuSink<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("PmuSink")
    }
}

/// What the caller loaded from `/lib/firmware/<ath11k|ath12k>/<fw_dir>/`
/// for the firmware's boot, and the firmware-memory pool. Every file is
/// optional where Linux tolerates its absence.
#[derive(Debug)]
pub struct FwFiles<'a, D, const N: usize> {
    /// `board-2.bin` (`ATH11K_BOARD_API2_FILE`).
    pub board2: Option<&'a [u8]>,
    /// `board.bin` (`ATH11K_DEFAULT_BOARD_FILE`, the API-1 fallback).
    pub board: Option<&'a [u8]>,
    /// `regdb.bin` (`ATH11K_REGDB_FILE_NAME`, when `board-2.bin` has none).
    pub regdb: Option<&'a [u8]>,
    /// `cal-pci-<dev>.bin` or `caldata.bin` (QCN9074, QCN9274).
    pub caldata: Option<&'a [u8]>,
    /// `qdss_trace_config_v2.cfg` (Peach): the last file, and its firmware is
    /// not ready without it unless the host claims `CNSS_QDSS_CFG_MISS_V01`.
    pub qdss: Option<&'a [u8]>,
    /// `bdf_ext`: the board variant from SMBIOS, DT or ACPI ("" if none).
    pub variant: &'a str,
    /// `m3.bin` in DMA memory and its length (`ath11k_qmi_m3_load()`);
    /// the firmware reads it from there, so it stays until power-down.
    pub m3: Option<(&'a D, usize)>,
    /// The firmware-memory pool.
    pub mem: &'a mut FwMem<D, N>,
    /// Who sets the chip's voltages (Peach; `None` leaves them).
    pub pmu: Option<PmuSink<'a>>,
}

/// `ab->qmi.num_radios` on ath12k: `PHY_CAP`'s `num_phy`, or the row's
/// `def_num_link` (`ath12k_qmi_phy_cap_send()`).
#[must_use]
pub fn num_radios(chip: &Chip, phy: Option<&PhyCap>) -> u8 {
    phy.and_then(|p| p.num_phy)
        .unwrap_or(chip.boot.def_num_link)
}

/// Does `HOST_CAP` advertise MLO (`ath12k_core_hw_group_set_mlo_capable()`
/// for a single device, then `ath12k_host_cap_parse_mlo()`'s radio check)?
#[must_use]
pub fn mlo_capable(chip: &Chip, cfg: &Config, phy: Option<&PhyCap>) -> bool {
    match chip.family {
        Family::Ath11k => return false,
        // cnss_wlfw_host_cap_parse_mlo()
        Family::Cnss => return true,
        Family::Ath12k => {}
    }
    // QCN9274 learns it from firmware-N.bin, WCN7850 from PHY_CAP.
    let capable = if cfg.fw_mlo {
        true
    } else {
        phy.and_then(|p| p.single_chip_mlo_support) == Some(1)
    };
    let radios = num_radios(chip, phy);
    capable && radios != 0 && radios != u8::MAX
}

/// One device, chip 0 of `group_id`, its hardware links numbered from 0.
fn single_chip_mlo(chip: &Chip, phy: Option<&PhyCap>, group_id: u8) -> Mlo {
    let links = num_radios(chip, phy).min(MAX_NUM_MLO_LINKS_PER_CHIP as u8);
    let mut chips = [MloChip::default(); MAX_NUM_MLO_CHIPS];
    chips[0].num_local_links = links;
    for j in 0..links as usize {
        chips[0].hw_link_id[j] = j as u8;
        chips[0].valid_mlo_link_id[j] = 1;
    }
    Mlo {
        chip_id: 0,
        group_id,
        max_peer: chip.boot.max_mlo_peer,
        num_chips: 1,
        chips,
    }
}

/// The `HOST_CAP` Linux sends for `chip` (`ath11k_qmi_host_cap_send()`,
/// `ath12k_qmi_host_cap_send()`, `cnss_wlfw_host_cap_send_sync()` without
/// its [`Platform`](q::Platform) fields), pure.
#[must_use]
pub fn host_cap(chip: &Chip, cfg: &Config, cal_done: bool, phy: Option<&PhyCap>) -> HostCap {
    let b = &chip.boot;
    let sleep = q::HOST_CSTATE_BIT | q::SLEEP_CLOCK_SELECT_INTERNAL_BIT;
    let mut c = HostCap {
        num_clients: Some(1),
        bdf_support: Some(1),
        cal_done: Some(u8::from(cal_done)),
        ..HostCap::default()
    };
    if chip.m3_fw_support {
        c.m3_support = Some(1);
        c.m3_cache_support = Some(1);
    }
    match chip.family {
        Family::Ath11k => {
            c.mem_cfg_mode = Some(b.fw_mem_mode);
            // `nm_modem` is built either way but only valid with the
            // internal sleep clock.
            if chip.internal_sleep_clock {
                let mut m = sleep | q::PLATFORM_CAP_PCIE_PME_D3COLD;
                if b.global_reset {
                    m |= q::PLATFORM_CAP_PCIE_GLOBAL_RESET;
                }
                c.nm_modem = Some(m);
            }
        }
        Family::Ath12k => {
            // ATH12K_QMI_MEMORY_MODE_LOW_512_M (QCN9274 only, a small host).
            let low = cfg.low_mem && chip.rev != crate::quirks::HwRev::Wcn7850Hw20;
            c.mem_cfg_mode = Some(if low { 1 } else { b.fw_mem_mode });
            if b.feature_list != 0 {
                c.feature_list = Some(b.feature_list);
            }
            if chip.internal_sleep_clock {
                c.nm_modem = Some(sleep | q::PLATFORM_CAP_PCIE_GLOBAL_RESET);
            }
            if mlo_capable(chip, cfg, phy) {
                // ATH12K_INVALID_GROUP_ID
                c.mlo = Some(single_chip_mlo(chip, phy, 0xff));
            }
            if phy.and_then(|p| p.dynamic_ddr_support) == Some(1) {
                c.dynamic_mem_support = Some(1);
            }
        }
        Family::Cnss => {
            c.feature_list = Some(b.feature_list);
            if chip.internal_sleep_clock {
                c.nm_modem = Some(q::SLEEP_CLOCK_SELECT_INTERNAL_BIT);
            }
            c.mlo = Some(single_chip_mlo(chip, phy, 0));
        }
    }
    c
}

/// Hand a file in DMA memory to the device (synced, fenced): its address
/// and size.
fn image<H: Hal + ?Sized, D: DmaBuffer>(hal: &H, (buf, len): (&D, usize)) -> Result<(u64, u32)> {
    if len == 0 || len > buf.len() || len > u32::MAX as usize {
        return Err(Invalid::BufferTooSmall {
            need: len,
            have: buf.len(),
        }
        .into());
    }
    buf.sync_for_device(0, len);
    hal.fence(hw::Fence::DmaWrite);
    Ok((buf.bus_addr().0, len as u32))
}

/// An ignored result's error, unless the device is gone (which every
/// later step would find anyway).
fn ignore_unless_gone<H: Hal + ?Sized>(hal: &H, what: Wait, r: Result<()>) -> Result<()> {
    match r {
        Err(Error::Gone) => Err(Error::Gone),
        r => {
            hw::ignore(hal, what, r);
            Ok(())
        }
    }
}

impl<M: Mmio + Clone, D: DmaBuffer, const E: usize> Controller<M, D, E> {
    /// The QMI exchange from mission mode to a running firmware (see the
    /// module table): `link` carries it, `files` are the caller's,
    /// `scratch` at least [`SCRATCH`] bytes. On return the firmware has the
    /// Copy Engine layout and is in mission mode; set up the pipes and
    /// bring HTC up next.
    pub async fn qmi_bring_up<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut QmiLink<D2>,
        files: &mut FwFiles<'_, D2, N>,
        scratch: &mut [u8],
    ) -> Result<()> {
        let r = self.qmi_inner(hal, link, files, scratch, false).await;
        let to = if r.is_ok() {
            State::FwReady
        } else {
            State::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    /// The cold-boot calibration (`cnss_cold_boot_cal_start_hdlr()`): the
    /// same boot as [`qmi_bring_up`](Self::qmi_bring_up), but the firmware
    /// measures the radio, leaves the result in its calibration memory
    /// ([`mem_type::CALDB`](crate::wire::qmi::mem_type::CALDB)) and goes
    /// off. [`power_down`](Self::power_down) comes next; the bring-up after
    /// that says that it is done, and has to give the firmware the same
    /// [`FwMem`](crate::fwmem::FwMem), untouched.
    pub async fn qmi_calibrate<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut QmiLink<D2>,
        files: &mut FwFiles<'_, D2, N>,
        scratch: &mut [u8],
    ) -> Result<()> {
        self.detected.cal_done = false;
        let r = self.qmi_inner(hal, link, files, scratch, true).await;
        self.detected.cal_done = r.is_ok();
        let to = if r.is_ok() {
            State::FwReady
        } else {
            State::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    async fn qmi_inner<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut QmiLink<D2>,
        files: &mut FwFiles<'_, D2, N>,
        scratch: &mut [u8],
        calibrate: bool,
    ) -> Result<()> {
        let chip = self.chip_or()?;
        let t = self.cfg.timeouts;
        if scratch.len() < SCRATCH {
            return Err(Invalid::BufferTooSmall {
                need: SCRATCH,
                have: scratch.len(),
            }
            .into());
        }
        link.start(hal, &mut self.mhi).await?;
        link.wait_server(hal, &mut self.mhi, t.qmi, scratch).await?;

        // ATH11K_QMI_EVENT_SERVER_ARRIVE.
        let phy = if chip.family == Family::Ath12k {
            self.phy_cap(hal, link, t.qmi, scratch).await?
        } else {
            None
        };
        self.detected.phy = phy;
        self.detected.num_radios = num_radios(chip, phy.as_ref());
        link.request(
            hal,
            &mut self.mhi,
            q::msg::IND_REGISTER,
            |b, txn| match chip.family {
                Family::Cnss => q::ind_register_cnss(b, txn),
                _ => q::ind_register(b, txn, true),
            },
            t.qmi,
            scratch,
        )
        .await?;
        let hc = host_cap(chip, &self.cfg, self.detected.cal_done, phy.as_ref());
        self.detected.mlo = hc.mlo.is_some();
        let platform = match chip.family {
            // cnss_wlfw_host_cap_send_sync(): the IOVA region it gave MHI, if there is one.
            Family::Cnss => q::Platform {
                memory: Some((self.cfg.mhi.iova_start, self.cfg.mhi.iova_stop))
                    .filter(|&(start, _)| start != 0)
                    .map(|(start, stop)| (start, stop - start)),
                ..self.cfg.platform
            },
            _ => q::Platform::default(),
        };
        link.request(
            hal,
            &mut self.mhi,
            q::msg::HOST_CAP,
            |b, txn| hc.encode_with(b, txn, &platform),
            t.qmi,
            scratch,
        )
        .await?;

        // ATH11K_QMI_EVENT_REQUEST_MEM, then _FW_MEM_READY.
        self.fw_memory(hal, link, files.mem, t.qmi, scratch).await?;
        link.wait_indication(
            hal,
            &mut self.mhi,
            Indication::FwMemReady,
            Wait::MemReady,
            t.qmi,
            scratch,
        )
        .await?;

        // ath11k_qmi_event_load_bdf(), then the M3 info.
        let at = link
            .request(
                hal,
                &mut self.mhi,
                q::msg::CAP,
                |b, txn| q::empty_request(b, txn, q::msg::CAP),
                t.qmi,
                scratch,
            )
            .await?;
        let m = Message::parse(&scratch[at.0..at.1]).map_err(from_qmi)?;
        let cap = TargetCap::decode(&m).map_err(from_qmi)?;
        self.detected.fw_caps = q::fw_caps(&m).map_err(from_qmi)?;
        if chip.family == Family::Cnss
            && let Some(PmuSink(set)) = &mut files.pmu
        {
            let mut all = [PmuParam::default(); q::PMU_PARAMS_MAX];
            let n = q::ol_cpr_cfg(&m, &mut all).map_err(from_qmi)?;
            if n != 0 {
                set(&all[..n]);
            }
        }
        self.detected.target = cap;
        log!(
            hal,
            Info,
            "chip_id {:#x} chip_family {:#x} board_id {:#x} soc_id {:#x} fw_version {:#x} {}",
            cap.chip_id,
            cap.chip_family,
            cap.board_id,
            cap.soc_id,
            cap.fw_version,
            cap.fw_build_id.as_str()
        );
        self.load_board(hal, link, files, t.qmi, scratch).await?;
        self.m3_info(hal, link, files.m3, t.qmi, scratch).await?;
        let aux = match chip.boot.aux_uc {
            AuxUc::Never => false,
            AuxUc::Always => true,
            AuxUc::WhenCapable => self.detected.fw_caps & q::FW_CAP_AUX_UC != 0,
        };
        if aux {
            let (addr, size) = image(hal, files.mem.aux_uc().ok_or(Invalid::NoAuxUc)?)?;
            link.request(
                hal,
                &mut self.mhi,
                q::msg::AUX_UC_INFO,
                |b, txn| q::aux_uc_info(b, txn, addr, size),
                t.qmi,
                scratch,
            )
            .await?;
        }

        // linux: cnss_wlfw_qdss_dnld_send_sync()
        if chip.family == Family::Cnss
            && let Some(file) = files.qdss
        {
            for seg in BdfSegment::chunks(0, 0, file) {
                link.request(
                    hal,
                    &mut self.mhi,
                    q::msg::QDSS_CONFIG,
                    |b, txn| q::qdss_config(b, txn, &seg),
                    t.qmi,
                    scratch,
                )
                .await?;
            }
        }

        // ATH11K_QMI_EVENT_FW_READY (or _FW_INIT_DONE on chips that
        // restart after cold-boot calibration).
        let ind = if chip.boot.cbcal_restart_fw {
            link.wait_indication(
                hal,
                &mut self.mhi,
                Indication::FwInitDone,
                Wait::FwReady,
                t.fw_ready,
                scratch,
            )
            .await?;
            Indication::FwInitDone
        } else {
            link.wait_either(
                hal,
                &mut self.mhi,
                (Indication::FwReady, Indication::FwInitDone),
                Wait::FwReady,
                t.fw_ready,
                scratch,
            )
            .await?
        };
        // ath11k_qmi_msg_fw_ready_cb(): cal_done once FW_READY came.
        if ind == Indication::FwReady || link.latch().has(Indication::FwReady) {
            self.detected.cal_done = true;
        }

        if calibrate {
            return self.calibration(hal, link, scratch).await;
        }

        // ath11k_core_start_firmware() → ath11k_qmi_firmware_start().
        if chip.boot.wlan_ini {
            link.request(
                hal,
                &mut self.mhi,
                q::msg::WLAN_INI,
                |b, txn| q::wlan_ini(b, txn, true),
                t.qmi,
                scratch,
            )
            .await?;
        }
        let shadow = self.shadow.as_ref().map_or(&[][..], ShadowPlan::addrs);
        let mut sh = [0u32; crate::hal::SHADOW_NUM_REGS_MAX];
        sh[..shadow.len()].copy_from_slice(shadow);
        let n = shadow.len();
        let hv = self.cfg.host_version;
        let tlv = match chip.family {
            Family::Ath11k => ShadowTlv::V2,
            Family::Ath12k | Family::Cnss => ShadowTlv::V3,
        };
        link.request(
            hal,
            &mut self.mhi,
            q::msg::WLAN_CFG,
            |b, txn| q::wlan_cfg(b, txn, hv, chip.target_ce, chip.svc_map, &sh[..n], tlv),
            t.qmi,
            scratch,
        )
        .await?;
        link.request(
            hal,
            &mut self.mhi,
            q::msg::WLAN_MODE,
            |b, txn| q::wlan_mode(b, txn, q::mode::NORMAL),
            t.qmi,
            scratch,
        )
        .await?;
        self.init_done = true;
        Ok(())
    }

    /// `cnss_fw_ready_hdlr()` in the cold-boot calibration, then
    /// `cnss_cold_boot_cal_done_hdlr()`.
    async fn calibration<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        link: &mut QmiLink<D2>,
        scratch: &mut [u8],
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        // linux: its result is ignored
        let r = link
            .request(
                hal,
                &mut self.mhi,
                q::msg::CAL_REPORT,
                |b, txn| q::cal_report(b, txn, 0),
                t.qmi,
                scratch,
            )
            .await;
        ignore_unless_gone(hal, Wait::Calibration, r.map(drop))?;
        link.request(
            hal,
            &mut self.mhi,
            q::msg::WLAN_MODE,
            |b, txn| q::wlan_mode(b, txn, q::mode::COLD_BOOT),
            t.qmi,
            scratch,
        )
        .await?;
        link.wait_indication(
            hal,
            &mut self.mhi,
            Indication::ColdBootCalDone,
            Wait::Calibration,
            t.calibration,
            scratch,
        )
        .await?;
        // linux: its result is ignored
        let r = link
            .request(
                hal,
                &mut self.mhi,
                q::msg::WLAN_MODE,
                |b, txn| q::wlan_mode(b, txn, q::mode::OFF),
                t.qmi,
                scratch,
            )
            .await;
        ignore_unless_gone(hal, Wait::Calibration, r.map(drop))
    }

    /// `ath12k_qmi_phy_cap_send()`: a failed or malformed answer leaves
    /// the defaults (its error is ignored).
    async fn phy_cap<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        link: &mut QmiLink<D2>,
        bound: Bound,
        scratch: &mut [u8],
    ) -> Result<Option<PhyCap>> {
        let r = link
            .request(
                hal,
                &mut self.mhi,
                q::msg::PHY_CAP,
                |b, txn| q::empty_request(b, txn, q::msg::PHY_CAP),
                bound,
                scratch,
            )
            .await
            .and_then(|at| {
                let m = Message::parse(&scratch[at.0..at.1]).map_err(from_qmi)?;
                PhyCap::decode(&m).map_err(from_qmi)
            });
        match r {
            Ok(p) => Ok(Some(p)),
            Err(e) => {
                ignore_unless_gone(hal, Wait::PhyCap, Err(e))?;
                Ok(None)
            }
        }
    }

    /// `REQUEST_MEM_IND` → place → `RESPOND_MEM`, again after a "delayed"
    /// answer (which the firmware refuses with error 0).
    async fn fw_memory<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut QmiLink<D2>,
        mem: &mut FwMem<D2, N>,
        bound: Bound,
        scratch: &mut [u8],
    ) -> Result<()> {
        let chip = self.chip_or()?;
        let rules = Rules::for_chip(chip);
        self.detected.mem_delays = 0;
        for _ in 0..self.cfg.retries.mem_requests {
            let req = link
                .wait_mem_request(hal, &mut self.mhi, bound, scratch)
                .await?;
            let placed = mem.assign(hal, &req, &rules)?;
            let grants = mem.grants();
            let (r, _) = link
                .request_raw(
                    hal,
                    &mut self.mhi,
                    q::msg::RESPOND_MEM,
                    |b, txn| q::respond_mem(b, txn, grants),
                    bound,
                    scratch,
                )
                .await?;
            match (placed, r) {
                (Placement::Placed, Ok(())) => {
                    log!(hal, Debug, "firmware memory: {} segments", grants.len());
                    return Ok(());
                }
                // "the error response is expected when target_mem_delayed".
                (Placement::Delayed, Ok(()) | Err((_, 0))) => {
                    self.detected.mem_delays += 1;
                }
                (_, Err((result, error))) => {
                    return Err(Fault::QmiResult {
                        msg: q::msg::RESPOND_MEM,
                        result,
                        error,
                    }
                    .into());
                }
            }
        }
        Err(Fault::MemRequests(self.cfg.retries.mem_requests).into())
    }

    /// One file to the firmware in `BDF_DOWNLOAD` segments
    /// (`ath11k_qmi_load_file_target_mem()`).
    async fn download<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        link: &mut QmiLink<D2>,
        ty: u8,
        data: &[u8],
        bound: Bound,
        scratch: &mut [u8],
    ) -> Result<()> {
        let file_id = self.detected.target.board_id;
        for seg in BdfSegment::chunks(file_id, ty, data) {
            link.request(
                hal,
                &mut self.mhi,
                q::msg::BDF_DOWNLOAD,
                |b, txn| seg.encode(b, txn),
                bound,
                scratch,
            )
            .await?;
        }
        Ok(())
    }

    /// The regulatory database, the board data, the calibration data
    /// (`ath11k_qmi_event_load_bdf()` after `CAP`).
    async fn load_board<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut QmiLink<D2>,
        files: &FwFiles<'_, D2, N>,
        bound: Bound,
        scratch: &mut [u8],
    ) -> Result<()> {
        let chip = self.chip_or()?;
        let fam = chip.family;
        let cap = self.detected.target;
        let k = self.cfg.key;
        let id = BoardId {
            search: chip.boot.bdf_search,
            pci: [
                k.id.vendor,
                k.id.device,
                k.subsystem.vendor,
                k.subsystem.device,
            ],
            chip_id: cap.chip_id,
            board_id: cap.board_id,
            variant: files.variant,
        };
        let cut = |d: &'_ [u8]| -> usize { d.len().min(chip.boot.board_size as usize) };

        // The regulatory database: ath11k only where supported and never
        // fatal, cnss2 always and never; ath12k always and fatal.
        if chip.boot.supports_regdb {
            let r = match board::select(fam, Ie::Regdb, &id, files.board2, files.regdb) {
                Ok((d, _)) => {
                    let d = &d[..cut(d)];
                    self.download(hal, link, bdf_type::REGDB, d, bound, scratch)
                        .await
                }
                Err(e) => Err(Invalid::Board(e).into()),
            };
            match fam {
                Family::Ath11k | Family::Cnss => ignore_unless_gone(hal, Wait::Regdb, r)?,
                Family::Ath12k => r?,
            }
        }

        // The board data.
        let (bd, src) = board::select(fam, Ie::Board, &id, files.board2, files.board)
            .map_err(Invalid::Board)?;
        self.detected.board = Some(src);
        let ty = board::bdf_type_of(bd);
        let bd = &bd[..cut(bd)];
        self.download(hal, link, ty, bd, bound, scratch).await?;

        // The calibration data.
        let wanted = match chip.boot.caldata {
            CalData::WhenBin => ty == bdf_type::BIN,
            CalData::Optional => true,
            CalData::Never => false,
        };
        if wanted {
            let r = if cap.eeprom_caldata != 0 {
                self.download(hal, link, bdf_type::EEPROM, &[], bound, scratch)
                    .await
            } else if let Some(c) = files.caldata {
                let c = &c[..cut(c)];
                self.download(hal, link, bdf_type::CALDATA, c, bound, scratch)
                    .await
            } else {
                Err(Invalid::NoCaldata.into())
            };
            match chip.boot.caldata {
                CalData::Optional => ignore_unless_gone(hal, Wait::Caldata, r)?,
                _ => r?,
            }
        }
        Ok(())
    }

    /// `ath11k_qmi_wlanfw_m3_info_send()`: the M3 image is handed to the
    /// device (synced, fenced) and its address sent; chips without M3
    /// support send zeroes.
    async fn m3_info<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        link: &mut QmiLink<D2>,
        m3: Option<(&D2, usize)>,
        bound: Bound,
        scratch: &mut [u8],
    ) -> Result<()> {
        let chip = self.chip_or()?;
        let (addr, size) = match m3 {
            _ if !chip.m3_fw_support => (0, 0),
            None => return Err(Invalid::NoM3.into()),
            Some(m3) => image(hal, m3)?,
        };
        link.request(
            hal,
            &mut self.mhi,
            q::msg::M3_INFO,
            |b, txn| q::m3_info(b, txn, addr, size),
            bound,
            scratch,
        )
        .await?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::{HwRev, chip};
    use hw::pci::{PciId, PciKey, vendor};

    fn cfg(rev: HwRev) -> Config {
        let dev = match rev {
            HwRev::Qcn9074Hw10 => crate::quirks::device::QCN9074,
            HwRev::Wcn6855Hw21 => crate::quirks::device::WCN6855,
            HwRev::Wcn7850Hw20 => crate::quirks::device::WCN7850,
            HwRev::Qcn9274Hw20 => crate::quirks::device::QCN9274,
            _ => crate::quirks::device::QCA6390,
        };
        Config::for_pci(PciKey::new(PciId::new(vendor::QCOM, dev))).unwrap()
    }

    #[test]
    fn peach_host_cap_matches_cnss2() {
        let c = chip(HwRev::PeachHw20);
        let k = PciKey::new(PciId::new(vendor::QCOM, crate::quirks::device::PEACH));
        let k = Config::for_pci(k).unwrap();
        let h = host_cap(c, &k, false, None);
        // cnss_wlfw_host_cap_send_sync(): no `mem_cfg_mode`, no `nm_modem`
        // without the sleep clock; WLAN_EN and AUX_UC as features.
        assert_eq!((h.mem_cfg_mode, h.nm_modem), (None, None));
        assert_eq!(h.feature_list, Some(1 << 2 | 1 << 6));
        let m = h.mlo.unwrap();
        assert_eq!(
            (m.chip_id, m.group_id, m.max_peer, m.num_chips),
            (0, 0, 32, 1)
        );
        assert_eq!(m.chips[0].num_local_links, 2);
        assert_eq!(m.chips[0].hw_link_id, [0, 1]);
        assert_eq!(m.chips[0].valid_mlo_link_id, [1, 1]);
        // QCC2072 is WCN7850 plus the auxiliary microcode.
        let c = chip(HwRev::Qcc2072Hw10);
        assert_eq!(host_cap(c, &k, false, None).feature_list, Some(0x58));
    }

    #[test]
    fn host_caps_match_linux() {
        // QCA6390: internal sleep clock, global reset, D3cold.
        let c = chip(HwRev::Qca6390Hw20);
        let h = host_cap(c, &cfg(HwRev::Qca6390Hw20), false, None);
        assert_eq!(h.nm_modem, Some(0x04 | 0x02 | 0x08 | 0x10));
        assert_eq!(h.mem_cfg_mode, Some(0));
        assert_eq!((h.m3_support, h.m3_cache_support), (Some(1), Some(1)));
        assert_eq!(h.cal_done, Some(0));
        assert_eq!(h.mlo, None);
        // QCN9074: no nm_modem, mem mode 2.
        let c = chip(HwRev::Qcn9074Hw10);
        let h = host_cap(c, &cfg(HwRev::Qcn9074Hw10), true, None);
        assert_eq!(h.nm_modem, None);
        assert_eq!(h.mem_cfg_mode, Some(2));
        assert_eq!(h.cal_done, Some(1));
        // WCN7850: feature list, MLO from PHY_CAP over two links.
        let c = chip(HwRev::Wcn7850Hw20);
        let phy = PhyCap {
            num_phy: None,
            board_id: None,
            single_chip_mlo_support: Some(1),
            dynamic_ddr_support: Some(1),
        };
        let h = host_cap(c, &cfg(HwRev::Wcn7850Hw20), false, Some(&phy));
        assert_eq!(h.feature_list, Some(0x18));
        assert_eq!(h.nm_modem, Some(0x04 | 0x02 | 0x08));
        assert_eq!(h.dynamic_mem_support, Some(1));
        let m = h.mlo.unwrap();
        assert_eq!(
            (m.chip_id, m.group_id, m.max_peer, m.num_chips),
            (0, 0xff, 32, 1)
        );
        assert_eq!(m.chips[0].hw_link_id, [0, 1]);
        assert_eq!(m.chips[0].valid_mlo_link_id, [1, 1]);
        // Without PHY_CAP: no MLO, two radios by default.
        let h = host_cap(c, &cfg(HwRev::Wcn7850Hw20), false, None);
        assert_eq!(h.mlo, None);
        assert_eq!(num_radios(c, None), 2);
        // QCN9274: low-memory mode on request, MLO from firmware features.
        let c = chip(HwRev::Qcn9274Hw20);
        let mut k = cfg(HwRev::Qcn9274Hw20);
        k.low_mem = true;
        let h = host_cap(c, &k, false, None);
        assert_eq!(
            (h.mem_cfg_mode, h.feature_list, h.nm_modem),
            (Some(1), Some(0x8), None)
        );
        assert_eq!(h.mlo, None, "def_num_link 0: no radios to link");
        k.fw_mlo = true;
        let phy = PhyCap {
            num_phy: Some(1),
            ..PhyCap::default()
        };
        assert_eq!(
            host_cap(c, &k, false, Some(&phy)).mlo.unwrap().chips[0].num_local_links,
            1
        );
    }
}
