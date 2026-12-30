//! The WLFW messages bring-up sends (`ath11k/qmi.h`, `qmi.c`), laid out
//! with `spec/qmi`'s framing.
//!
//! The `*_ei` element tables Linux interprets become fixed encoders here:
//! optional values are a TLV present or absent, variable arrays carry a
//! one-byte count (`QMI_DATA_LEN` with `elem_size = 1`) before their
//! elements. Only the messages the transport needs are encoded.

use super::ce::{CePipeConfig, ServiceToPipe};
use qmi::wlfw::{CLIENT, SERVICE, VERSION};
use qmi::{Builder, Error, Header, Message, ServiceError, ServiceResult, Status};

/// `sizeof(struct qmi_header)`.
pub const HDR_LEN: usize = qmi::HEADER;

/// The WLFW service on a chip (`qmi_add_lookup(..,
/// ATH11K_QMI_WLFW_SERVICE_VERS_V01, ab->qmi.service_ins_id)`).
#[must_use]
pub const fn wlfw_service(service_ins_id: u8) -> qrtr::Service {
    qrtr::Service {
        id: SERVICE,
        instance: VERSION as u32 | (service_ins_id as u32) << 8,
    }
}

/// WLFW message ids (`qmi.h`).
pub mod msg {
    /// `QMI_WLANFW_IND_REGISTER_REQ_V01` / `_RESP_V01`.
    pub const IND_REGISTER: u16 = 0x0020;
    /// `QMI_WLFW_FW_READY_IND_V01`.
    pub const FW_READY_IND: u16 = 0x0021;
    /// `QMI_WLANFW_WLAN_MODE_REQ_V01`.
    pub const WLAN_MODE: u16 = 0x0022;
    /// `QMI_WLANFW_WLAN_CFG_REQ_V01`.
    pub const WLAN_CFG: u16 = 0x0023;
    /// `QMI_WLANFW_CAP_REQ_V01`.
    pub const CAP: u16 = 0x0024;
    /// `QMI_WLANFW_BDF_DOWNLOAD_REQ_V01`.
    pub const BDF_DOWNLOAD: u16 = 0x0025;
    /// `QMI_WLFW_CAL_REPORT_REQ_V01`.
    pub const CAL_REPORT: u16 = 0x0026;
    /// `QMI_WLANFW_HOST_CAP_REQ_V01`.
    pub const HOST_CAP: u16 = 0x0034;
    /// `QMI_WLFW_REQUEST_MEM_IND_V01`.
    pub const REQUEST_MEM_IND: u16 = 0x0035;
    /// `QMI_WLANFW_RESPOND_MEM_REQ_V01`.
    pub const RESPOND_MEM: u16 = 0x0036;
    /// `QMI_WLFW_FW_MEM_READY_IND_V01`.
    pub const FW_MEM_READY_IND: u16 = 0x0037;
    /// `QMI_WLFW_FW_INIT_DONE_IND_V01`.
    pub const FW_INIT_DONE_IND: u16 = 0x0038;
    /// `QMI_WLANFW_M3_INFO_REQ_V01`.
    pub const M3_INFO: u16 = 0x003c;
    /// `QMI_WLFW_COLD_BOOT_CAL_DONE_IND_V01`.
    pub const COLD_BOOT_CAL_DONE_IND: u16 = 0x003e;
    /// `QMI_WLANFW_WLAN_INI_REQ_V01`.
    pub const WLAN_INI: u16 = 0x002f;
    /// `QMI_WLANFW_DEVICE_INFO_REQ_V01` (hybrid-bus chips only; not sent here).
    pub const DEVICE_INFO: u16 = 0x004c;
    /// `QMI_WLANFW_PHY_CAP_REQ_V01` (ath12k).
    pub const PHY_CAP: u16 = 0x0057;
    /// `QMI_WLFW_QDSS_TRACE_CONFIG_DOWNLOAD_REQ_V01`.
    pub const QDSS_CONFIG: u16 = 0x0044;
    /// `QMI_WLANFW_AUX_UC_INFO_REQ_V01` (ath12k QCC2072; not sent here).
    pub const AUX_UC_INFO: u16 = 0x005a;
}

/// `enum ath11k_qmi_wlan_mode` / `wlfw_driver_mode`: `ATH11K_FIRMWARE_MODE_NORMAL` etc.
pub mod mode {
    /// `ATH11K_FIRMWARE_MODE_NORMAL`.
    pub const NORMAL: u32 = 0;
    /// `ATH11K_FIRMWARE_MODE_FTM`.
    pub const FTM: u32 = 1;
    /// `ATH11K_FIRMWARE_MODE_COLD_BOOT`.
    pub const COLD_BOOT: u32 = 7;
    /// `QMI_WLFW_OFF_V01`: firmware off.
    pub const OFF: u32 = 4;
}

/// `qmi_wlanfw_ind_register_req_msg_v01` as `ath11k_qmi_fw_ind_register_send()`
/// fills it: client id, firmware ready, cold-boot calibration done and
/// init done; plus the memory request and memory ready indications when
/// the host hands the firmware its memory.
pub fn ind_register(out: &mut [u8], txn: u16, mem_indications: bool) -> ServiceResult<usize> {
    let mut w = Builder::new(out, Header::request(txn, msg::IND_REGISTER))?;
    w.u8(0x10, 1)?; // fw_ready_enable
    w.u32(0x15, CLIENT)?; // client_id
    if mem_indications {
        w.u8(0x16, 1)?; // request_mem_enable
        w.u8(0x17, 1)?; // fw_mem_ready_enable
    }
    w.u8(0x18, 1)?; // fw_init_done_enable
    w.u8(0x1b, 1)?; // cal_done_enable
    Ok(w.finish()?)
}

/// `wlfw_ind_register_req_msg_v01` as `cnss_wlfw_ind_register_send_sync()`
/// fills it, for the indications this driver handles: `FW_READY` is not
/// asked for ("fw_ready indication is replaced by fw_init_done").
pub fn ind_register_cnss(out: &mut [u8], txn: u16) -> ServiceResult<usize> {
    let mut w = Builder::new(out, Header::request(txn, msg::IND_REGISTER))?;
    w.u8(0x14, 1)?; // pin_connect_result_enable
    w.u32(0x15, CLIENT)?; // client_id
    w.u8(0x16, 1)?; // request_mem_enable
    w.u8(0x17, 1)?; // fw_mem_ready_enable
    w.u8(0x18, 1)?; // fw_init_done_enable
    w.u8(0x1b, 1)?; // cal_done_enable
    w.u8(0x1c, 1)?; // qdss_trace_req_mem_enable
    w.u8(0x1d, 1)?; // qdss_trace_save_enable
    w.u8(0x1e, 1)?; // qdss_trace_free_enable
    w.u8(0x1f, 1)?; // respond_get_info_enable
    w.u8(0x21, 1)?; // wfc_call_twt_config_enable
    w.u8(0x25, 1)?; // async_data_enable
    Ok(w.finish()?)
}

/// `qmi_wlanfw_wlan_mode_req_msg_v01` (`ath11k_qmi_wlanfw_mode_send()`):
/// mode TLV 0x01, `hw_debug` TLV 0x10 (zero).
pub fn wlan_mode(out: &mut [u8], txn: u16, mode: u32) -> ServiceResult<usize> {
    let mut w = Builder::new(out, Header::request(txn, msg::WLAN_MODE))?;
    w.u32(0x01, mode)?;
    w.u8(0x10, 0)?;
    Ok(w.finish()?)
}

/// `QMI_WLANFW_MAX_NUM_CE_V01`.
pub const MAX_NUM_CE: usize = 12;
/// `QMI_WLANFW_MAX_NUM_SVC_V01`.
pub const MAX_NUM_SVC: usize = 24;
/// `QMI_WLANFW_MAX_NUM_SHADOW_REG_V2_V01`.
pub const MAX_NUM_SHADOW_REG_V2: usize = 36;
/// `QMI_WLANFW_MAX_STR_LEN_V01`.
pub const MAX_STR_LEN: usize = 16;
/// `QMI_WLANFW_MAX_NUM_SHADOW_REG_V3_V01` (ath12k).
pub const MAX_NUM_SHADOW_REG_V3: usize = 60;

/// Which shadow-register TLV `WLAN_CFG` carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShadowTlv {
    /// ath11k `shadow_reg_v2` (TLV 0x14, at most 36).
    V2,
    /// ath12k `shadow_reg_v3` (TLV 0x17, at most 60).
    V3,
}

impl ShadowTlv {
    /// `(TLV type, most entries)`.
    #[must_use]
    pub const fn tlv(self) -> (u8, usize) {
        match self {
            Self::V2 => (0x14, MAX_NUM_SHADOW_REG_V2),
            Self::V3 => (0x17, MAX_NUM_SHADOW_REG_V3),
        }
    }
}

/// `qmi_wlanfw_wlan_cfg_req_msg_v01` (`ath11k_qmi_wlanfw_wlan_cfg_send()`):
/// host version (0x10), the target CE pipes (0x11), the service-to-pipe
/// map (0x12; the zero terminator row is not sent), and the shadow
/// register addresses (`shadow_reg_v2`, 0x14; ath12k's `shadow_reg_v3`,
/// 0x17) when the chip uses them.
pub fn wlan_cfg(
    out: &mut [u8],
    txn: u16,
    host_version: &str,
    pipes: &[CePipeConfig],
    services: &[ServiceToPipe],
    shadow: &[u32],
    shadow_tlv: ShadowTlv,
) -> ServiceResult<usize> {
    if pipes.len() > MAX_NUM_CE {
        return Err(ServiceError::Value(0x11));
    }
    if services.len() > MAX_NUM_SVC {
        return Err(ServiceError::Value(0x12));
    }
    let (shadow_ty, shadow_max) = shadow_tlv.tlv();
    if shadow.len() > shadow_max {
        return Err(ServiceError::Value(shadow_ty));
    }
    let v = host_version.as_bytes();
    let v = &v[..v.len().min(MAX_STR_LEN)];
    let mut w = Builder::new(out, Header::request(txn, msg::WLAN_CFG))?;
    w.bytes(0x10, v)?;
    let out = array(&mut w, 0x11, pipes.len(), CePipeConfig::QMI_SIZE)?;
    for (e, p) in out.as_chunks_mut().0.iter_mut().zip(pipes) {
        *e = p.encode_qmi();
    }
    let out = array(&mut w, 0x12, services.len(), ServiceToPipe::QMI_SIZE)?;
    for (e, s) in out.as_chunks_mut().0.iter_mut().zip(services) {
        *e = s.encode_qmi();
    }
    if !shadow.is_empty() {
        let out = array(&mut w, shadow_ty, shadow.len(), 4)?;
        for (e, r) in out.as_chunks_mut::<4>().0.iter_mut().zip(shadow) {
            *e = r.to_le_bytes();
        }
    }
    Ok(w.finish()?)
}

/// Reserve TLV `ty` for a one-byte count and `n` elements of `size` bytes;
/// returns the elements.
fn array<'a>(w: &'a mut Builder<'_>, ty: u8, n: usize, size: usize) -> ServiceResult<&'a mut [u8]> {
    let v = w.reserve(ty, 1 + n * size)?;
    v[0] = u8::try_from(n).map_err(|_| ServiceError::Value(ty))?;
    Ok(&mut v[1..])
}

/// A fixed-size TLV from the firmware, the last of repeated ones as in
/// `qmi_decode()`.
fn last<const N: usize>(m: &Message<'_>, ty: u8) -> ServiceResult<Option<[u8; N]>> {
    let v = m.last(ty)?.map(<[u8; N]>::try_from).transpose();
    Ok(v.map_err(|_| Error::Width(ty))?)
}

/// `qmi_response_type_v01`, which every answer carries.
pub fn status(m: &Message<'_>) -> ServiceResult<Status> {
    let [r0, r1, e0, e1] = last(m, qmi::RESPONSE)?.ok_or(Error::Missing(qmi::RESPONSE))?;
    Ok(Status {
        result: u16::from_le_bytes([r0, r1]),
        error: u16::from_le_bytes([e0, e1]),
    })
}

fn le32(v: &[u8], at: usize, ty: u8) -> ServiceResult<u32> {
    let b = v.get(at..at + 4).and_then(|b| b.first_chunk());
    Ok(u32::from_le_bytes(*b.ok_or(Error::Width(ty))?))
}

/// A NUL-free string of at most `N` bytes (`QMI_STRING` with
/// `elem_len = N + 1`), as the decoder copies it (`strscpy`).
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct QmiStr<const N: usize> {
    bytes: [u8; N],
    len: usize,
}

impl<const N: usize> QmiStr<N> {
    /// The empty string.
    pub const EMPTY: Self = Self {
        bytes: [0; N],
        len: 0,
    };

    /// `b` cut at its first NUL and at `N` bytes.
    #[must_use]
    pub fn new(b: &[u8]) -> Self {
        let b = &b[..b.iter().position(|&c| c == 0).unwrap_or(b.len())];
        let len = b.len().min(N);
        let mut s = Self::EMPTY;
        s.bytes[..len].copy_from_slice(&b[..len]);
        s.len = len;
        s
    }
    /// The bytes.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
    /// The text, if UTF-8.
    #[must_use]
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(self.as_bytes()).unwrap_or("")
    }
}

impl<const N: usize> Default for QmiStr<N> {
    fn default() -> Self {
        Self::EMPTY
    }
}

impl<const N: usize> core::fmt::Debug for QmiStr<N> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:?}", self.as_str())
    }
}

/// A request with no TLVs (`QMI_WLANFW_CAP_REQ_V01`, `PHY_CAP`).
pub fn empty_request(out: &mut [u8], txn: u16, msg: u16) -> ServiceResult<usize> {
    Ok(Builder::new(out, Header::request(txn, msg))?.finish()?)
}

// ---------------------------------------------------------------------
// HOST_CAP.
// ---------------------------------------------------------------------

/// `HOST_CSTATE_BIT`: a non-Qualcomm platform (`nm_modem`).
pub const HOST_CSTATE_BIT: u8 = 0x04;
/// `SLEEP_CLOCK_SELECT_INTERNAL_BIT`.
pub const SLEEP_CLOCK_SELECT_INTERNAL_BIT: u8 = 0x02;
/// `PLATFORM_CAP_PCIE_GLOBAL_RESET`.
pub const PLATFORM_CAP_PCIE_GLOBAL_RESET: u8 = 0x08;
/// `PLATFORM_CAP_PCIE_PME_D3COLD` (ath11k).
pub const PLATFORM_CAP_PCIE_PME_D3COLD: u8 = 0x10;
/// `QMI_WLFW_MAX_NUM_MLO_CHIPS_V01`.
pub const MAX_NUM_MLO_CHIPS: usize = 3;
/// `QMI_WLFW_MAX_NUM_MLO_LINKS_PER_CHIP_V01`.
pub const MAX_NUM_MLO_LINKS_PER_CHIP: usize = 2;

/// `struct wlfw_host_mlo_chip_info_s_v01`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MloChip {
    /// `chip_id` (the device id within the group).
    pub chip_id: u8,
    /// `num_local_links`.
    pub num_local_links: u8,
    /// `hw_link_id`.
    pub hw_link_id: [u8; MAX_NUM_MLO_LINKS_PER_CHIP],
    /// `valid_mlo_link_id`.
    pub valid_mlo_link_id: [u8; MAX_NUM_MLO_LINKS_PER_CHIP],
}

/// The MLO advertisement of ath12k's `HOST_CAP` (`ath12k_host_cap_parse_mlo()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Mlo {
    /// `mlo_chip_id` (TLV 0x22).
    pub chip_id: u16,
    /// `mlo_group_id` (0x23).
    pub group_id: u8,
    /// `max_mlo_peer` (0x24).
    pub max_peer: u16,
    /// `mlo_num_chips` (0x25).
    pub num_chips: u8,
    /// `mlo_chip_info` (0x26, a static array of three).
    pub chips: [MloChip; MAX_NUM_MLO_CHIPS],
}

/// `qmi_wlanfw_host_cap_req_msg_v01`: every optional field Linux sets,
/// `None` where it leaves `_valid` clear.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HostCap {
    /// `num_clients` (0x10).
    pub num_clients: Option<u32>,
    /// `nm_modem` (0x13): platform bits.
    pub nm_modem: Option<u8>,
    /// `bdf_support` (0x14).
    pub bdf_support: Option<u8>,
    /// `m3_support` (0x16).
    pub m3_support: Option<u8>,
    /// `m3_cache_support` (0x17).
    pub m3_cache_support: Option<u8>,
    /// `cal_done` (0x1A).
    pub cal_done: Option<u8>,
    /// `mem_cfg_mode` (0x1C).
    pub mem_cfg_mode: Option<u8>,
    /// `mlo_capable` .. `mlo_chip_info` (0x21..0x26, ath12k).
    pub mlo: Option<Mlo>,
    /// `feature_list` (0x27, ath12k).
    pub feature_list: Option<u64>,
    /// `dynamic_mem_support` (0x33, ath12k).
    pub dynamic_mem_support: Option<u8>,
}

/// `QMI_WLFW_MAX_PLATFORM_NAME_LEN_V01`.
pub const MAX_PLATFORM_NAME_LEN: usize = 64;

/// `QMI_HOST_BUILD_TYPE_PRIMARY_V01`: a debug build of the host.
pub const HOST_BUILD_TYPE_PRIMARY: u32 = 1;
/// `QMI_HOST_BUILD_TYPE_SECONDARY_V01`: a release build.
pub const HOST_BUILD_TYPE_SECONDARY: u32 = 2;

/// What `cnss2` adds to `HOST_CAP` about the platform
/// (`cnss_wlfw_host_cap_send_sync()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Platform<'a> {
    /// `wake_msi` (0x11): the WAKE vector's message data.
    pub wake_msi: Option<u32>,
    /// `platform_name` (0x1E): the device tree's root `compatible`.
    pub name: Option<&'a str>,
    /// `host_build_type` (0x20).
    pub build_type: Option<u32>,
    /// `ddr_range` (0x1f): the host memory the device may reach, start and
    /// size.
    pub memory: Option<(u64, u64)>,
}

impl<'a> Platform<'a> {
    fn put(&self, w: &mut Builder<'_>) -> ServiceResult<()> {
        if let Some(v) = self.wake_msi {
            w.u32(0x11, v)?;
        }
        if let Some(s) = self.name {
            let s = s.as_bytes();
            w.bytes(0x1e, &s[..s.len().min(MAX_PLATFORM_NAME_LEN)])?;
        }
        if let Some((start, size)) = self.memory {
            // QMI_WLFW_MAX_HOST_DDR_RANGE_SIZE_V01 of them, always all.
            let mut all = [0; 3 * 16];
            all[..8].copy_from_slice(&start.to_le_bytes());
            all[8..16].copy_from_slice(&size.to_le_bytes());
            w.bytes(0x1f, &all)?;
        }
        if let Some(v) = self.build_type {
            w.u32(0x20, v)?;
        }
        Ok(())
    }

    /// Decode from a `HOST_CAP` request (the firmware's side).
    pub fn decode(m: &Message<'a>) -> ServiceResult<Self> {
        let name = match m.get(0x1e)? {
            None => None,
            Some(b) => Some(core::str::from_utf8(b).map_err(|_| ServiceError::Value(0x1e))?),
        };
        Ok(Self {
            wake_msi: m.optional_u32(0x11)?,
            name,
            build_type: m.optional_u32(0x20)?,
            memory: m.get(0x1f)?.and_then(|b| {
                let start = u64::from_le_bytes(*b.first_chunk()?);
                Some((start, u64::from_le_bytes(*b.get(8..)?.first_chunk()?)))
            }),
        })
    }
}

impl HostCap {
    /// Encode as `QMI_WLANFW_HOST_CAP_REQ_V01`.
    pub fn encode(&self, out: &mut [u8], txn: u16) -> ServiceResult<usize> {
        self.encode_with(out, txn, &Platform::default())
    }

    /// The same with `cnss2`'s platform fields.
    pub fn encode_with(
        &self,
        out: &mut [u8],
        txn: u16,
        platform: &Platform<'_>,
    ) -> ServiceResult<usize> {
        let mut w = Builder::new(out, Header::request(txn, msg::HOST_CAP))?;
        if let Some(v) = self.num_clients {
            w.u32(0x10, v)?;
        }
        for (ty, v) in [
            (0x13, self.nm_modem),
            (0x14, self.bdf_support),
            (0x16, self.m3_support),
            (0x17, self.m3_cache_support),
            (0x1a, self.cal_done),
            (0x1c, self.mem_cfg_mode),
        ] {
            if let Some(v) = v {
                w.u8(ty, v)?;
            }
        }
        if let Some(m) = &self.mlo {
            w.u8(0x21, 1)?;
            w.u16(0x22, m.chip_id)?;
            w.u8(0x23, m.group_id)?;
            w.u16(0x24, m.max_peer)?;
            w.u8(0x25, m.num_chips)?;
            let mut info = [0u8; 6 * MAX_NUM_MLO_CHIPS];
            for (c, e) in m.chips.iter().zip(info.as_chunks_mut::<6>().0) {
                e[0] = c.chip_id;
                e[1] = c.num_local_links;
                e[2..4].copy_from_slice(&c.hw_link_id);
                e[4..6].copy_from_slice(&c.valid_mlo_link_id);
            }
            w.bytes(0x26, &info)?;
        }
        if let Some(v) = self.feature_list {
            w.u64(0x27, v)?;
        }
        if let Some(v) = self.dynamic_mem_support {
            w.u8(0x33, v)?;
        }
        platform.put(&mut w)?;
        Ok(w.finish()?)
    }

    /// Decode a `HOST_CAP` request (the firmware's side).
    pub fn decode(m: &Message<'_>) -> ServiceResult<Self> {
        let mlo = match m.optional_u8(0x21)? {
            Some(1) => {
                let info = m.bytes(0x26)?;
                if info.len() != 6 * MAX_NUM_MLO_CHIPS {
                    return Err(Error::Width(0x26).into());
                }
                let mut chips = [MloChip::default(); MAX_NUM_MLO_CHIPS];
                for (c, e) in chips.iter_mut().zip(info.as_chunks::<6>().0) {
                    *c = MloChip {
                        chip_id: e[0],
                        num_local_links: e[1],
                        hw_link_id: [e[2], e[3]],
                        valid_mlo_link_id: [e[4], e[5]],
                    };
                }
                Some(Mlo {
                    chip_id: m.u16(0x22)?,
                    group_id: m.u8(0x23)?,
                    max_peer: m.u16(0x24)?,
                    num_chips: m.u8(0x25)?,
                    chips,
                })
            }
            _ => None,
        };
        Ok(Self {
            num_clients: m.optional_u32(0x10)?,
            nm_modem: m.optional_u8(0x13)?,
            bdf_support: m.optional_u8(0x14)?,
            m3_support: m.optional_u8(0x16)?,
            m3_cache_support: m.optional_u8(0x17)?,
            cal_done: m.optional_u8(0x1a)?,
            mem_cfg_mode: m.optional_u8(0x1c)?,
            mlo,
            feature_list: m.optional_u64(0x27)?,
            dynamic_mem_support: m.optional_u8(0x33)?,
        })
    }
}

// ---------------------------------------------------------------------
// PHY_CAP (ath12k).
// ---------------------------------------------------------------------

/// `qmi_wlanfw_phy_cap_resp_msg_v01` past the result.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PhyCap {
    /// `num_phy` (0x10).
    pub num_phy: Option<u8>,
    /// `board_id` (0x11).
    pub board_id: Option<u32>,
    /// `single_chip_mlo_support` (0x13).
    pub single_chip_mlo_support: Option<u8>,
    /// `dynamic_ddr_support` (0x17).
    pub dynamic_ddr_support: Option<u8>,
}

impl PhyCap {
    /// Decode a response.
    pub fn decode(m: &Message<'_>) -> ServiceResult<Self> {
        Ok(Self {
            num_phy: last(m, 0x10)?.map(u8::from_le_bytes),
            board_id: last(m, 0x11)?.map(u32::from_le_bytes),
            single_chip_mlo_support: last(m, 0x13)?.map(u8::from_le_bytes),
            dynamic_ddr_support: last(m, 0x17)?.map(u8::from_le_bytes),
        })
    }
    /// Encode the response (the firmware's side).
    pub fn encode(&self, out: &mut [u8], txn: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(out, Header::request(txn, msg::PHY_CAP).response())?;
        w.status(Status::OK)?;
        if let Some(v) = self.num_phy {
            w.u8(0x10, v)?;
        }
        if let Some(v) = self.board_id {
            w.u32(0x11, v)?;
        }
        if let Some(v) = self.single_chip_mlo_support {
            w.u8(0x13, v)?;
        }
        if let Some(v) = self.dynamic_ddr_support {
            w.u8(0x17, v)?;
        }
        Ok(w.finish()?)
    }
}

// ---------------------------------------------------------------------
// Firmware memory: REQUEST_MEM_IND, RESPOND_MEM.
// ---------------------------------------------------------------------

/// `ATH11K_QMI_WLANFW_MAX_NUM_MEM_SEG_V01` (and ath12k's).
pub const MAX_NUM_MEM_SEG: usize = 52;
/// `QMI_WLANFW_MAX_NUM_MEM_CFG_V01`.
pub const MAX_NUM_MEM_CFG: usize = 2;

/// Target memory region types (`*_REGION_TYPE`, `qmi_wlanfw_mem_type_enum_v01`).
pub mod mem_type {
    /// `HOST_DDR_REGION_TYPE`.
    pub const HOST_DDR: u32 = 0x1;
    /// `BDF_MEM_REGION_TYPE`.
    pub const BDF: u32 = 0x2;
    /// `M3_DUMP_REGION_TYPE`.
    pub const M3_DUMP: u32 = 0x3;
    /// `CALDB_MEM_REGION_TYPE`.
    pub const CALDB: u32 = 0x4;
    /// `MLO_GLOBAL_MEM_REGION_TYPE` (ath12k).
    pub const MLO_GLOBAL: u32 = 0x8;
    /// `PAGEABLE_MEM_REGION_TYPE`.
    pub const PAGEABLE: u32 = 0x9;
    /// `LPASS_SHARED_V01_REGION_TYPE` (ath12k).
    pub const LPASS_SHARED: u32 = 0xb;
}

/// One `qmi_wlanfw_mem_seg_s_v01` (the `mem_cfg` hints are not used by
/// Linux and are skipped).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MemSeg {
    /// `size`.
    pub size: u32,
    /// `type` ([`mem_type`]).
    pub ty: u32,
}

/// `qmi_wlanfw_request_mem_ind_msg_v01`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MemRequest {
    segs: [MemSeg; MAX_NUM_MEM_SEG],
    n: usize,
}

impl Default for MemRequest {
    fn default() -> Self {
        Self {
            segs: [MemSeg::default(); MAX_NUM_MEM_SEG],
            n: 0,
        }
    }
}

/// `sizeof` the wire form of one `qmi_wlanfw_mem_cfg_s_v01`.
const MEM_CFG_LEN: usize = 8 + 4 + 1;

impl MemRequest {
    /// A request for `segs` (at most [`MAX_NUM_MEM_SEG`]).
    pub fn new(segs: &[MemSeg]) -> ServiceResult<Self> {
        if segs.len() > MAX_NUM_MEM_SEG {
            return Err(ServiceError::Value(0x01));
        }
        let mut r = Self::default();
        r.segs[..segs.len()].copy_from_slice(segs);
        r.n = segs.len();
        Ok(r)
    }

    /// The segments the firmware asks for.
    #[must_use]
    pub fn segs(&self) -> &[MemSeg] {
        &self.segs[..self.n]
    }

    /// Decode the indication (`qmi_wlanfw_request_mem_ind_msg_v01_ei`):
    /// TLV 0x01, a count byte, then per segment `size`, `type`, a count
    /// byte and that many `mem_cfg` records.
    pub fn decode(m: &Message<'_>) -> ServiceResult<Self> {
        let v = m.last(0x01)?.ok_or(Error::Missing(0x01))?;
        let (&count, mut rest) = v.split_first().ok_or(Error::Width(0x01))?;
        let count = count as usize;
        if count > MAX_NUM_MEM_SEG {
            return Err(ServiceError::Value(0x01));
        }
        let mut r = Self::default();
        for s in r.segs.iter_mut().take(count) {
            let size = le32(rest, 0, 0x01)?;
            let ty = le32(rest, 4, 0x01)?;
            let cfgs = *rest.get(8).ok_or(Error::Width(0x01))? as usize;
            if cfgs > MAX_NUM_MEM_CFG {
                return Err(ServiceError::Value(0x01));
            }
            let len = 9 + cfgs * MEM_CFG_LEN;
            rest = rest.get(len..).ok_or(Error::Width(0x01))?;
            *s = MemSeg { size, ty };
        }
        r.n = count;
        Ok(r)
    }

    /// Encode the indication (the firmware's side; no `mem_cfg` hints).
    pub fn encode(&self, out: &mut [u8]) -> ServiceResult<usize> {
        let mut w = Builder::new(out, Header::indication(msg::REQUEST_MEM_IND))?;
        let out = array(&mut w, 0x01, self.n, 9)?;
        for (e, s) in out.as_chunks_mut::<9>().0.iter_mut().zip(self.segs()) {
            e[..4].copy_from_slice(&s.size.to_le_bytes());
            e[4..8].copy_from_slice(&s.ty.to_le_bytes());
        }
        Ok(w.finish()?)
    }
}

/// One `qmi_wlanfw_mem_seg_resp_s_v01`: where the host put a segment.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MemGrant {
    /// `addr` (bus address; zero for a region the host does not provide).
    pub addr: u64,
    /// `size`.
    pub size: u32,
    /// `type`.
    pub ty: u32,
}

/// `sizeof` the wire form of one `qmi_wlanfw_mem_seg_resp_s_v01`.
const MEM_GRANT_LEN: usize = 8 + 4 + 4 + 1;

/// `qmi_wlanfw_respond_mem_req_msg_v01` (`ath11k_qmi_respond_fw_mem_request()`):
/// TLV 0x01, a count byte, then `addr`, `size`, `type`, `restore` (zero)
/// per segment. An empty list is the "delayed" answer.
pub fn respond_mem(out: &mut [u8], txn: u16, segs: &[MemGrant]) -> ServiceResult<usize> {
    if segs.len() > MAX_NUM_MEM_SEG {
        return Err(ServiceError::Value(0x01));
    }
    let mut w = Builder::new(out, Header::request(txn, msg::RESPOND_MEM))?;
    let out = array(&mut w, 0x01, segs.len(), MEM_GRANT_LEN)?;
    for (e, s) in out.as_chunks_mut::<MEM_GRANT_LEN>().0.iter_mut().zip(segs) {
        e[..8].copy_from_slice(&s.addr.to_le_bytes());
        e[8..12].copy_from_slice(&s.size.to_le_bytes());
        e[12..16].copy_from_slice(&s.ty.to_le_bytes());
    }
    Ok(w.finish()?)
}

/// Decode a `RESPOND_MEM` request into `out` (the firmware's side);
/// returns the segment count.
pub fn decode_respond_mem(m: &Message<'_>, out: &mut [MemGrant]) -> ServiceResult<usize> {
    let v = m.bytes(0x01)?;
    let (&count, rest) = v.split_first().ok_or(Error::Width(0x01))?;
    let count = count as usize;
    if count > out.len() || count > MAX_NUM_MEM_SEG {
        return Err(ServiceError::Value(0x01));
    }
    if rest.len() != count * MEM_GRANT_LEN {
        return Err(Error::Width(0x01).into());
    }
    for (g, e) in out.iter_mut().zip(rest.as_chunks::<MEM_GRANT_LEN>().0) {
        *g = MemGrant {
            addr: u64::from(le32(e, 0, 0x01)?) | u64::from(le32(e, 4, 0x01)?) << 32,
            size: le32(e, 8, 0x01)?,
            ty: le32(e, 12, 0x01)?,
        };
    }
    Ok(count)
}

// ---------------------------------------------------------------------
// CAP.
// ---------------------------------------------------------------------

/// `ATH11K_QMI_WLANFW_MAX_TIMESTAMP_LEN_V01`.
pub const MAX_TIMESTAMP_LEN: usize = 32;
/// `ATH11K_QMI_WLANFW_MAX_BUILD_ID_LEN_V01`.
pub const MAX_BUILD_ID_LEN: usize = 128;
/// `board_id` when the firmware sends none (`0xFF`; ath12k's
/// `ATH12K_BOARD_ID_DEFAULT`).
pub const BOARD_ID_DEFAULT: u32 = 0xff;

/// `struct target_info`: what `QMI_WLANFW_CAP_RESP_V01` says
/// (`ath11k_qmi_request_target_cap()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TargetCap {
    /// `chip_info.chip_id` (0x10).
    pub chip_id: u32,
    /// `chip_info.chip_family`.
    pub chip_family: u32,
    /// `board_info.board_id` (0x11), or [`BOARD_ID_DEFAULT`].
    pub board_id: u32,
    /// `soc_info.soc_id` (0x12).
    pub soc_id: u32,
    /// `fw_version_info.fw_version` (0x13).
    pub fw_version: u32,
    /// `fw_version_info.fw_build_timestamp`.
    pub fw_build_timestamp: QmiStr<MAX_TIMESTAMP_LEN>,
    /// `fw_build_id` (0x14).
    pub fw_build_id: QmiStr<MAX_BUILD_ID_LEN>,
    /// `eeprom_read_timeout` (0x19): nonzero when calibration data comes
    /// from the chip's EEPROM.
    pub eeprom_caldata: u32,
}

impl Default for TargetCap {
    fn default() -> Self {
        Self {
            chip_id: 0,
            chip_family: 0,
            board_id: BOARD_ID_DEFAULT,
            soc_id: 0,
            fw_version: 0,
            fw_build_timestamp: QmiStr::EMPTY,
            fw_build_id: QmiStr::EMPTY,
            eeprom_caldata: 0,
        }
    }
}

impl TargetCap {
    /// Decode a response (the fields Linux reads; the rest skipped).
    pub fn decode(m: &Message<'_>) -> ServiceResult<Self> {
        let mut t = Self::default();
        if let Some(v) = m.last(0x10)? {
            t.chip_id = le32(v, 0, 0x10)?;
            t.chip_family = le32(v, 4, 0x10)?;
        }
        if let Some(v) = last(m, 0x11)?.map(u32::from_le_bytes) {
            t.board_id = v;
        }
        if let Some(v) = last(m, 0x12)?.map(u32::from_le_bytes) {
            t.soc_id = v;
        }
        if let Some(v) = m.last(0x13)? {
            t.fw_version = le32(v, 0, 0x13)?;
            // A nested string: a length byte, then the bytes.
            let n = *v.get(4).ok_or(Error::Width(0x13))? as usize;
            let s = v.get(5..5 + n).ok_or(Error::Width(0x13))?;
            t.fw_build_timestamp = QmiStr::new(s);
        }
        if let Some(v) = m.last(0x14)? {
            t.fw_build_id = QmiStr::new(v);
        }
        if let Some(v) = last(m, 0x19)?.map(u32::from_le_bytes) {
            t.eeprom_caldata = v;
        }
        Ok(t)
    }

    /// Encode the response (the firmware's side).
    pub fn encode(&self, out: &mut [u8], txn: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(out, Header::request(txn, msg::CAP).response())?;
        w.status(Status::OK)?;
        let chip = w.reserve(0x10, 8)?;
        chip[..4].copy_from_slice(&self.chip_id.to_le_bytes());
        chip[4..].copy_from_slice(&self.chip_family.to_le_bytes());
        if self.board_id != BOARD_ID_DEFAULT {
            w.u32(0x11, self.board_id)?;
        }
        w.u32(0x12, self.soc_id)?;
        let ts = self.fw_build_timestamp.as_bytes();
        let version = w.reserve(0x13, 5 + ts.len())?;
        version[..4].copy_from_slice(&self.fw_version.to_le_bytes());
        version[4] = ts.len() as u8;
        version[5..].copy_from_slice(ts);
        w.bytes(0x14, self.fw_build_id.as_bytes())?;
        if self.eeprom_caldata != 0 {
            w.u32(0x19, self.eeprom_caldata)?;
        }
        Ok(w.finish()?)
    }
}

// ---------------------------------------------------------------------
// BDF_DOWNLOAD.
// ---------------------------------------------------------------------

/// `QMI_WLANFW_MAX_DATA_SIZE_V01`: the most one `BDF_DOWNLOAD` carries.
pub const MAX_DATA_SIZE: usize = 6144;
/// `ATH11K_QMI_MAX_BDF_FILE_NAME_SIZE`: the "length" of an EEPROM request.
pub const MAX_BDF_FILE_NAME_SIZE: u32 = 64;
/// The largest `BDF_DOWNLOAD` request (`QMI_WLANFW_BDF_DOWNLOAD_REQ_MSG_V01_MAX_LEN`
/// plus the header).
pub const BDF_DOWNLOAD_MAX: usize = HDR_LEN + 6182;

/// `bdf_type` (`enum ath11k_qmi_bdf_type` / file types).
pub mod bdf_type {
    /// `ATH11K_QMI_BDF_TYPE_BIN`.
    pub const BIN: u8 = 0;
    /// `ATH11K_QMI_BDF_TYPE_ELF`.
    pub const ELF: u8 = 1;
    /// `ATH11K_QMI_FILE_TYPE_CALDATA`.
    pub const CALDATA: u8 = 2;
    /// `ATH11K_QMI_FILE_TYPE_EEPROM`.
    pub const EEPROM: u8 = 3;
    /// `ATH11K_QMI_BDF_TYPE_REGDB`.
    pub const REGDB: u8 = 4;
}

/// One `qmi_wlanfw_bdf_download_req_msg_v01`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BdfSegment<'a> {
    /// `file_id` (0x10): the board id.
    pub file_id: u32,
    /// `total_size` (0x11): bytes remaining including this segment.
    pub total_size: u32,
    /// `seg_id` (0x12).
    pub seg_id: u32,
    /// `data` (0x13; a 16-bit count, then the bytes); `None` for an EEPROM
    /// request.
    pub data: Option<&'a [u8]>,
    /// `end` (0x14).
    pub end: bool,
    /// `bdf_type` (0x15, [`bdf_type`]).
    pub bdf_type: u8,
}

impl<'a> BdfSegment<'a> {
    /// The segments `ath11k_qmi_load_file_target_mem()` sends for `data` of
    /// type `ty`: [`MAX_DATA_SIZE`] at a time, `end` on the last; an
    /// EEPROM request is one segment without data.
    pub fn chunks(file_id: u32, ty: u8, data: &'a [u8]) -> impl Iterator<Item = Self> + 'a {
        let eeprom = ty == bdf_type::EEPROM;
        let total = if eeprom {
            MAX_BDF_FILE_NAME_SIZE as usize
        } else {
            data.len()
        };
        let n = if eeprom {
            1
        } else {
            total.div_ceil(MAX_DATA_SIZE)
        };
        (0..n).map(move |i| {
            let at = i * MAX_DATA_SIZE;
            let end = eeprom || i + 1 == n;
            Self {
                file_id,
                total_size: (total - at) as u32,
                seg_id: i as u32,
                data: if eeprom {
                    None
                } else {
                    Some(&data[at..(at + MAX_DATA_SIZE).min(total)])
                },
                end,
                bdf_type: ty,
            }
        })
    }

    /// Encode.
    pub fn encode(&self, out: &mut [u8], txn: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(out, Header::request(txn, msg::BDF_DOWNLOAD))?;
        w.u8(0x01, 1)?;
        w.u32(0x10, self.file_id)?;
        w.u32(0x11, self.total_size)?;
        w.u32(0x12, self.seg_id)?;
        if let Some(d) = self.data {
            if d.len() > MAX_DATA_SIZE {
                return Err(ServiceError::Value(0x13));
            }
            let v = w.reserve(0x13, 2 + d.len())?;
            v[..2].copy_from_slice(&(d.len() as u16).to_le_bytes());
            v[2..].copy_from_slice(d);
        }
        w.u8(0x14, u8::from(self.end))?;
        w.u8(0x15, self.bdf_type)?;
        Ok(w.finish()?)
    }

    /// Decode (the firmware's side).
    pub fn decode(m: &Message<'a>) -> ServiceResult<Self> {
        let data = match m.get(0x13)? {
            None => None,
            Some(v) => {
                let (n, d) = v.split_first_chunk().ok_or(Error::Width(0x13))?;
                Some(
                    d.get(..usize::from(u16::from_le_bytes(*n)))
                        .ok_or(Error::Width(0x13))?,
                )
            }
        };
        Ok(Self {
            file_id: m.optional_u32(0x10)?.unwrap_or(0),
            total_size: m.u32(0x11)?,
            seg_id: m.u32(0x12)?,
            data,
            end: m.optional_u8(0x14)?.unwrap_or(0) != 0,
            bdf_type: m.optional_u8(0x15)?.unwrap_or(0),
        })
    }
}

// ---------------------------------------------------------------------
// M3_INFO, WLAN_INI.
// ---------------------------------------------------------------------

/// `qmi_wlanfw_m3_info_req_msg_v01`: where the M3 image is (zero when the
/// chip has none).
pub fn m3_info(out: &mut [u8], txn: u16, addr: u64, size: u32) -> ServiceResult<usize> {
    let mut w = Builder::new(out, Header::request(txn, msg::M3_INFO))?;
    w.u64(0x01, addr)?;
    w.u32(0x02, size)?;
    Ok(w.finish()?)
}

/// Decode an `M3_INFO` request: `(addr, size)`.
pub fn decode_m3_info(m: &Message<'_>) -> ServiceResult<(u64, u32)> {
    Ok((m.u64(0x01)?, m.u32(0x02)?))
}

/// `qmi_wlanfw_aux_uc_info_req_msg_v01`: where the auxiliary microcode is.
pub fn aux_uc_info(out: &mut [u8], txn: u16, addr: u64, size: u32) -> ServiceResult<usize> {
    let mut w = Builder::new(out, Header::request(txn, msg::AUX_UC_INFO))?;
    w.u64(0x01, addr)?;
    w.u32(0x02, size)?;
    Ok(w.finish()?)
}

/// Decode an `AUX_UC_INFO` request: `(addr, size)`.
pub fn decode_aux_uc_info(m: &Message<'_>) -> ServiceResult<(u64, u32)> {
    decode_m3_info(m)
}

/// `wlfw_qdss_trace_config_download_req_msg_v01`: one piece of the file;
/// `total` counts what remains, as `cnss_wlfw_qdss_dnld_send_sync()` does.
pub fn qdss_config(out: &mut [u8], txn: u16, seg: &BdfSegment<'_>) -> ServiceResult<usize> {
    let d = seg.data.unwrap_or(&[]);
    if d.len() > MAX_DATA_SIZE {
        return Err(ServiceError::Value(0x12));
    }
    let mut w = Builder::new(out, Header::request(txn, msg::QDSS_CONFIG))?;
    w.u32(0x10, seg.total_size)?;
    w.u32(0x11, seg.seg_id)?;
    let v = w.reserve(0x12, 2 + d.len())?;
    v[..2].copy_from_slice(&(d.len() as u16).to_le_bytes());
    v[2..].copy_from_slice(d);
    w.u8(0x13, u8::from(seg.end))?;
    Ok(w.finish()?)
}

/// `QMI_WLFW_AUX_UC_SUPPORT_V01` in `CAP`'s `fw_caps`.
pub const FW_CAP_AUX_UC: u64 = 1 << 2;

/// `fw_caps` (0x1A) of a `CAP` response, zero when absent.
pub fn fw_caps(m: &Message<'_>) -> ServiceResult<u64> {
    Ok(last(m, 0x1a)?.map_or(0, u64::from_le_bytes))
}

/// `QMI_WLFW_PMU_PIN_NAME_MAX_LEN_V01`.
pub const PMU_PIN_NAME_MAX_LEN: usize = 32;
/// `QMI_WLFW_PMU_PARAMS_MAX_V01`.
pub const PMU_PARAMS_MAX: usize = 16;
/// `sizeof` the wire form of one `wlfw_pmu_param_v01`.
const PMU_PARAM_LEN: usize = PMU_PIN_NAME_MAX_LEN + 4 * 4;

/// `wlfw_pmu_param_v01`: what one power input of the chip needs, in
/// millivolts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PmuParam {
    /// `pin_name`.
    pub name: QmiStr<PMU_PIN_NAME_MAX_LEN>,
    /// `wake_volt`, if valid.
    pub wake: Option<u32>,
    /// `sleep_volt`, if valid.
    pub sleep: Option<u32>,
}

/// `CAP`'s `ol_cpr_cfg` (0x22): the voltages the firmware asks for, which
/// the host passes on to the regulators
/// (`cnss_aop_ol_cpr_cfg_setup()`). Returns how many are in `out`; none
/// if the firmware sends no list.
pub fn ol_cpr_cfg(m: &Message<'_>, out: &mut [PmuParam; PMU_PARAMS_MAX]) -> ServiceResult<usize> {
    let Some(v) = m.last(0x22)? else {
        return Ok(0);
    };
    let (&count, rest) = v.split_first().ok_or(Error::Width(0x22))?;
    let count = count as usize;
    if count > PMU_PARAMS_MAX {
        return Err(ServiceError::Value(0x22));
    }
    if rest.len() != count * PMU_PARAM_LEN {
        return Err(Error::Width(0x22).into());
    }
    for (p, e) in out.iter_mut().zip(rest.as_chunks::<PMU_PARAM_LEN>().0) {
        let volt = |at| -> ServiceResult<Option<u32>> {
            let valid = le32(e, PMU_PIN_NAME_MAX_LEN + at, 0x22)? != 0;
            let v = le32(e, PMU_PIN_NAME_MAX_LEN + at + 4, 0x22)?;
            Ok(valid.then_some(v))
        };
        *p = PmuParam {
            name: QmiStr::new(&e[..PMU_PIN_NAME_MAX_LEN]),
            wake: volt(0)?,
            sleep: volt(8)?,
        };
    }
    Ok(count)
}

/// `wlfw_cal_report_req_msg_v01` as `cnss_wlfw_cal_report_req_send_sync()`
/// fills it: no calibrations by name, and `size` bytes of an earlier one
/// in the firmware's calibration memory (0: none).
pub fn cal_report(out: &mut [u8], txn: u16, size: u64) -> ServiceResult<usize> {
    let mut w = Builder::new(out, Header::request(txn, msg::CAL_REPORT))?;
    w.u8(0x01, 0)?; // meta_data_len
    w.u64(0x12, size)?; // cal_file_download_size
    Ok(w.finish()?)
}

/// `qmi_wlanfw_wlan_ini_req_msg_v01` (`enablefwlog`, 0x10).
pub fn wlan_ini(out: &mut [u8], txn: u16, enable_fwlog: bool) -> ServiceResult<usize> {
    let mut w = Builder::new(out, Header::request(txn, msg::WLAN_INI))?;
    w.u8(0x10, u8::from(enable_fwlog))?;
    Ok(w.finish()?)
}

/// What an indication from the WLFW service means to the transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Indication {
    /// `QMI_WLFW_FW_READY_IND_V01`: the firmware is up (`ATH11K_QMI_EVENT_FW_READY`).
    FwReady,
    /// `QMI_WLFW_FW_INIT_DONE_IND_V01`.
    FwInitDone,
    /// `QMI_WLFW_COLD_BOOT_CAL_DONE_IND_V01`.
    ColdBootCalDone,
    /// `QMI_WLFW_REQUEST_MEM_IND_V01`: the firmware wants host memory.
    RequestMem,
    /// `QMI_WLFW_FW_MEM_READY_IND_V01`.
    FwMemReady,
    /// Anything else (message id).
    Other(u16),
}

impl Indication {
    /// Classify an indication by id.
    #[must_use]
    pub const fn of(id: u16) -> Self {
        match id {
            msg::FW_READY_IND => Self::FwReady,
            msg::FW_INIT_DONE_IND => Self::FwInitDone,
            msg::COLD_BOOT_CAL_DONE_IND => Self::ColdBootCalDone,
            msg::REQUEST_MEM_IND => Self::RequestMem,
            msg::FW_MEM_READY_IND => Self::FwMemReady,
            x => Self::Other(x),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::ce::PipeDir;
    use proptest::prelude::*;
    use qmi::Kind;
    #[allow(unused_imports)]
    use std::{vec, vec::Vec};

    /// The byte tests' name for [`Message::get`].
    trait Field<'a> {
        fn tlv(self, ty: u8) -> qmi::Result<Option<&'a [u8]>>;
    }
    impl<'a> Field<'a> for Message<'a> {
        fn tlv(self, ty: u8) -> qmi::Result<Option<&'a [u8]>> {
            self.get(ty)
        }
    }

    #[test]
    fn wlan_mode_bytes() {
        let mut b = [0u8; 32];
        let n = wlan_mode(&mut b, 5, mode::NORMAL).unwrap();
        assert_eq!(
            &b[..n],
            &[
                0, 5, 0, 0x22, 0, 11, 0, 0x01, 4, 0, 0, 0, 0, 0, 0x10, 1, 0, 0
            ]
        );
        let m = Message::parse(&b[..n]).unwrap();
        assert_eq!(m.tlv(0x01).unwrap(), Some(&[0u8, 0, 0, 0][..]));
        assert_eq!(m.tlv(0x10).unwrap(), Some(&[0u8][..]));
    }

    #[test]
    fn wlan_cfg_arrays() {
        let pipes = [CePipeConfig {
            pipe: 0,
            dir: PipeDir::Out,
            nentries: 32,
            nbytes_max: 2048,
            flags: 0,
        }];
        let svcs = [ServiceToPipe {
            service: 0x100,
            dir: PipeDir::Out,
            pipe: 3,
        }];
        let mut b = [0u8; 256];
        let n = wlan_cfg(
            &mut b,
            1,
            "WIN",
            &pipes,
            &svcs,
            &[0x00a0_0400],
            ShadowTlv::V2,
        )
        .unwrap();
        let m = Message::parse(&b[..n]).unwrap();
        assert_eq!(m.tlv(0x10).unwrap(), Some(&b"WIN"[..]));
        let t = m.tlv(0x11).unwrap().unwrap();
        assert_eq!(t.len(), 21);
        assert_eq!(t[0], 1);
        assert_eq!(m.tlv(0x12).unwrap().unwrap()[0], 1);
        assert_eq!(m.tlv(0x14).unwrap().unwrap(), &[1, 0x00, 0x04, 0xa0, 0x00]);
    }

    #[test]
    fn cnss_host_cap_carries_the_platform() {
        let platform = Platform {
            wake_msi: Some(0x23),
            name: Some("qcom,canoe"),
            build_type: Some(HOST_BUILD_TYPE_SECONDARY),
            memory: Some((0x1000, 0x2_0000_0000)),
        };
        let c = HostCap {
            num_clients: Some(1),
            ..HostCap::default()
        };
        let mut b = [0u8; 128];
        let n = c.encode_with(&mut b, 9, &platform).unwrap();
        let ranges = [
            &[
                0x1f, 48, 0, 0, 0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 0, 0, 0,
            ][..],
            &[0; 32],
        ]
        .concat();
        let want = [
            &b"\x10\x04\0\x01\0\0\0\x11\x04\0\x23\0\0\0\x1e\x0a\0qcom,canoe"[..],
            &ranges,
            b"\x20\x04\0\x02\0\0\0",
        ]
        .concat();
        assert_eq!(&b[HDR_LEN..n], want);
        let m = Message::parse(&b[..n]).unwrap();
        assert_eq!(Platform::decode(&m), Ok(platform));
        assert_eq!(HostCap::decode(&m), Ok(c));
    }

    #[test]
    fn aux_uc_info_bytes() {
        let mut b = [0u8; 64];
        let n = aux_uc_info(&mut b, 3, 0x1_2345_6000, 0x8000).unwrap();
        assert_eq!(
            &b[..n],
            &[
                0, 3, 0, 0x5a, 0, 18, 0, // header; the request's 18-byte maximum
                0x01, 8, 0, 0x00, 0x60, 0x45, 0x23, 1, 0, 0, 0, // addr
                0x02, 4, 0, 0x00, 0x80, 0, 0, // size
            ]
        );
        let m = Message::parse(&b[..n]).unwrap();
        assert_eq!(decode_aux_uc_info(&m), Ok((0x1_2345_6000, 0x8000)));
    }

    #[test]
    fn host_cap_bytes() {
        let c = HostCap {
            num_clients: Some(1),
            nm_modem: Some(0x1e),
            bdf_support: Some(1),
            m3_support: Some(1),
            m3_cache_support: Some(1),
            cal_done: Some(0),
            mem_cfg_mode: Some(0),
            ..HostCap::default()
        };
        let mut b = [0u8; 128];
        let n = c.encode(&mut b, 9).unwrap();
        assert_eq!(
            &b[..n],
            &[
                0, 9, 0, 0x34, 0, 31, 0, // header
                0x10, 4, 0, 1, 0, 0, 0, // num_clients
                0x13, 1, 0, 0x1e, // nm_modem
                0x14, 1, 0, 1, // bdf_support
                0x16, 1, 0, 1, // m3_support
                0x17, 1, 0, 1, // m3_cache_support
                0x1a, 1, 0, 0, // cal_done
                0x1c, 1, 0, 0, // mem_cfg_mode
            ][..]
        );
    }

    /// A repeated TLV counts as `qmi_decode()` counts it: the last one.
    #[test]
    fn repeated_tlvs_take_the_last() {
        let mut b = [0u8; 256];
        let mut w = Builder::new(&mut b, Header::request(1, msg::CAP).response()).unwrap();
        w.status(Status::failure(3)).unwrap();
        w.status(Status::OK).unwrap();
        for n in [1u8, 2] {
            w.bytes(0x10, &[n, 0, 0, 0, n, 0, 0, 0]).unwrap();
            w.u32(0x11, u32::from(n)).unwrap();
            w.u32(0x12, u32::from(n)).unwrap();
            w.bytes(0x13, &[n, 0, 0, 0, 1, b'0' + n]).unwrap();
            w.bytes(0x14, &[b'0' + n]).unwrap();
            w.u32(0x19, u32::from(n)).unwrap();
            w.u64(0x1a, u64::from(n)).unwrap();
        }
        let n = w.finish().unwrap();
        let m = Message::parse(&b[..n]).unwrap();
        assert_eq!(status(&m), Ok(Status::OK));
        let two = TargetCap {
            chip_id: 2,
            chip_family: 2,
            board_id: 2,
            soc_id: 2,
            fw_version: 2,
            fw_build_timestamp: QmiStr::new(b"2"),
            fw_build_id: QmiStr::new(b"2"),
            eeprom_caldata: 2,
        };
        assert_eq!(TargetCap::decode(&m), Ok(two));
        assert_eq!(fw_caps(&m), Ok(2));

        let mut w = Builder::new(&mut b, Header::indication(msg::REQUEST_MEM_IND)).unwrap();
        for n in [1u8, 2] {
            w.bytes(0x01, &[1, n, 0, 0, 0, n, 0, 0, 0, 0]).unwrap();
        }
        let n = w.finish().unwrap();
        let m = Message::parse(&b[..n]).unwrap();
        let want = MemRequest::new(&[MemSeg { size: 2, ty: 2 }]);
        assert_eq!(MemRequest::decode(&m), want);

        let mut w = Builder::new(&mut b, Header::request(1, msg::PHY_CAP).response()).unwrap();
        for n in [1u8, 2] {
            w.u8(0x10, n).unwrap();
            w.u32(0x11, u32::from(n)).unwrap();
            w.u8(0x13, n).unwrap();
            w.u8(0x17, n).unwrap();
        }
        let n = w.finish().unwrap();
        let m = Message::parse(&b[..n]).unwrap();
        let two = PhyCap {
            num_phy: Some(2),
            board_id: Some(2),
            single_chip_mlo_support: Some(2),
            dynamic_ddr_support: Some(2),
        };
        assert_eq!(PhyCap::decode(&m), Ok(two));
    }

    #[test]
    fn respond_mem_bytes() {
        let mut b = [0u8; 64];
        let g = [MemGrant {
            addr: 0x1_2345_6000,
            size: 0x4_0000,
            ty: mem_type::HOST_DDR,
        }];
        let n = respond_mem(&mut b, 3, &g).unwrap();
        assert_eq!(
            &b[7..n],
            &[
                0x01, 18, 0, 1, // TLV, length, count
                0x00, 0x60, 0x45, 0x23, 1, 0, 0, 0, // addr
                0, 0, 4, 0, // size
                1, 0, 0, 0, // type
                0, // restore
            ][..]
        );
        // The delayed answer: no segments.
        let n = respond_mem(&mut b, 4, &[]).unwrap();
        assert_eq!(&b[7..n], &[0x01, 1, 0, 0][..]);
    }

    #[test]
    fn bdf_chunks_cover_the_file() {
        let data: Vec<u8> = (0..13_000u32).map(|i| i as u8).collect();
        let segs: Vec<_> = BdfSegment::chunks(0x106, bdf_type::ELF, &data).collect();
        assert_eq!(segs.len(), 3);
        assert_eq!(
            segs.iter().map(|s| s.total_size).collect::<Vec<_>>(),
            [13_000, 13_000 - 6144, 13_000 - 2 * 6144]
        );
        assert_eq!(
            segs.iter().map(|s| s.end).collect::<Vec<_>>(),
            [false, false, true]
        );
        let eeprom: Vec<_> = BdfSegment::chunks(1, bdf_type::EEPROM, &[]).collect();
        assert_eq!(eeprom.len(), 1);
        assert_eq!(
            (eeprom[0].data, eeprom[0].end, eeprom[0].total_size),
            (None, true, 64)
        );
    }

    fn any_host_cap() -> impl Strategy<Value = HostCap> {
        let o8 = || proptest::option::of(any::<u8>());
        (
            proptest::option::of(any::<u32>()),
            (o8(), o8(), o8(), o8(), o8(), o8()),
            proptest::option::of((
                any::<u16>(),
                any::<u8>(),
                any::<u16>(),
                0u8..=3,
                any::<[u8; 18]>(),
            )),
            proptest::option::of(any::<u64>()),
            o8(),
        )
            .prop_map(
                |(num_clients, (nm, bdf, m3, m3c, cal, mode), mlo, feature_list, dyn_mem)| {
                    HostCap {
                        num_clients,
                        nm_modem: nm,
                        bdf_support: bdf,
                        m3_support: m3,
                        m3_cache_support: m3c,
                        cal_done: cal,
                        mem_cfg_mode: mode,
                        mlo: mlo.map(|(chip_id, group_id, max_peer, num_chips, b)| {
                            let mut chips = [MloChip::default(); MAX_NUM_MLO_CHIPS];
                            for (c, e) in chips.iter_mut().zip(b.as_chunks::<6>().0) {
                                *c = MloChip {
                                    chip_id: e[0],
                                    num_local_links: e[1],
                                    hw_link_id: [e[2], e[3]],
                                    valid_mlo_link_id: [e[4], e[5]],
                                };
                            }
                            Mlo {
                                chip_id,
                                group_id,
                                max_peer,
                                num_chips,
                                chips,
                            }
                        }),
                        feature_list,
                        dynamic_mem_support: dyn_mem,
                    }
                },
            )
    }

    proptest! {
        #[test]
        fn host_cap_round_trips(c in any_host_cap(), txn: u16) {
            let mut b = [0u8; 256];
            let n = c.encode(&mut b, txn).unwrap();
            let m = Message::parse(&b[..n]).unwrap();
            prop_assert_eq!(m.header, Header::request(txn, msg::HOST_CAP));
            prop_assert_eq!(HostCap::decode(&m).unwrap(), c);
        }

        #[test]
        fn mem_request_round_trips(segs in proptest::collection::vec((any::<u32>(), any::<u32>()), 0..=MAX_NUM_MEM_SEG)) {
            let segs: Vec<_> = segs.iter().map(|&(size, ty)| MemSeg { size, ty }).collect();
            let r = MemRequest::new(&segs).unwrap();
            let mut b = vec![0u8; 1024];
            let n = r.encode(&mut b).unwrap();
            let m = Message::parse(&b[..n]).unwrap();
            let d = MemRequest::decode(&m).unwrap();
            prop_assert_eq!(d.segs(), &segs[..]);
        }

        #[test]
        fn respond_mem_round_trips(g in proptest::collection::vec((any::<u64>(), any::<u32>(), any::<u32>()), 0..=MAX_NUM_MEM_SEG)) {
            let g: Vec<_> = g.iter().map(|&(addr, size, ty)| MemGrant { addr, size, ty }).collect();
            let mut b = vec![0u8; 1024];
            let n = respond_mem(&mut b, 1, &g).unwrap();
            let mut out = [MemGrant::default(); MAX_NUM_MEM_SEG];
            let k = decode_respond_mem(&Message::parse(&b[..n]).unwrap(), &mut out).unwrap();
            prop_assert_eq!(&out[..k], &g[..]);
        }

        #[test]
        fn target_cap_round_trips(ids in any::<[u32; 6]>(), ts in "[ -~]{0,32}", build in "[ -~]{0,128}", txn: u16) {
            let t = TargetCap {
                chip_id: ids[0],
                chip_family: ids[1],
                board_id: ids[2],
                soc_id: ids[3],
                fw_version: ids[4],
                fw_build_timestamp: QmiStr::new(ts.as_bytes()),
                fw_build_id: QmiStr::new(build.as_bytes()),
                eeprom_caldata: ids[5],
            };
            let mut b = [0u8; 512];
            let n = t.encode(&mut b, txn).unwrap();
            let m = Message::parse(&b[..n]).unwrap();
            prop_assert_eq!(m.status(), Ok(Status::OK));
            prop_assert_eq!(TargetCap::decode(&m).unwrap(), t);
        }

        #[test]
        fn bdf_segments_reassemble(len in 0usize..20_000, ty in 0u8..=4, file_id: u32) {
            let data: Vec<u8> = (0..len).map(|i| (i * 7) as u8).collect();
            let mut got = Vec::new();
            let mut b = vec![0u8; BDF_DOWNLOAD_MAX];
            let segs: Vec<_> = BdfSegment::chunks(file_id, ty, &data).collect();
            for (i, s) in segs.iter().enumerate() {
                let n = s.encode(&mut b, i as u16).unwrap();
                prop_assert!(n <= BDF_DOWNLOAD_MAX);
                let m = Message::parse(&b[..n]).unwrap();
                let d = BdfSegment::decode(&m).unwrap();
                prop_assert_eq!(d, *s);
                prop_assert_eq!(d.seg_id as usize, i);
                prop_assert_eq!(d.end, i + 1 == segs.len());
                if let Some(x) = d.data { got.extend_from_slice(x); }
            }
            if ty == bdf_type::EEPROM {
                prop_assert_eq!(segs.len(), 1);
            } else {
                prop_assert_eq!(got, data);
            }
        }

        #[test]
        fn decoders_never_panic(body in proptest::collection::vec(any::<u8>(), 0..200), id: u16) {
            let mut b = vec![Kind::Response as u8, 0, 0];
            b.extend_from_slice(&id.to_le_bytes());
            b.extend_from_slice(&(body.len() as u16).to_le_bytes());
            b.extend_from_slice(&body);
            if let Ok(m) = Message::parse(&b) {
                let _ = HostCap::decode(&m);
                let _ = PhyCap::decode(&m);
                let _ = MemRequest::decode(&m);
                let _ = TargetCap::decode(&m);
                let _ = BdfSegment::decode(&m);
                let _ = decode_m3_info(&m);
                let mut out = [MemGrant::default(); 4];
                let _ = decode_respond_mem(&m, &mut out);
            }
        }
    }

    #[test]
    fn ol_cpr_cfg_reads_the_voltages() {
        let mut v = [0u8; 1 + PMU_PARAM_LEN];
        v[0] = 1;
        v[1..7].copy_from_slice(b"VDD_RF");
        v[33] = 1;
        v[37..41].copy_from_slice(&900u32.to_le_bytes());
        let mut b = [0u8; 128];
        let mut read = |value: &[u8]| {
            let mut w = Builder::new(&mut b, Header::indication(msg::CAP)).unwrap();
            w.bytes(0x22, value).unwrap();
            let n = w.finish().unwrap();
            let mut out = [PmuParam::default(); PMU_PARAMS_MAX];
            ol_cpr_cfg(&Message::parse(&b[..n]).unwrap(), &mut out).map(|n| (n, out[0]))
        };
        let one = PmuParam {
            name: QmiStr::new(b"VDD_RF"),
            wake: Some(900),
            sleep: None,
        };
        assert_eq!(read(&v), Ok((1, one)));
        assert!(read(&v[..40]).is_err());
        assert!(read(&[17]).is_err());
    }
}
