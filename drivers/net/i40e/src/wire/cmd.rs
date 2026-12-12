//! The Admin Queue commands this driver issues, as descriptor builders and
//! response decoders over [`Desc`] (Linux `i40e_adminq_cmd.h` structures,
//! `i40e_common.c` `i40e_aq_*()`; the shared ones from `libie/adminq.h`).
//!
//! Each builder is what the Linux function puts in the descriptor before
//! `i40e_asq_send_command()`; each decoder reads the written-back
//! descriptor or the indirect buffer. Nothing here touches a queue.

use hw::ByteSource;

use super::aq::{Desc, opc};

// ---------------------------------------------------------------------------
// get_version (0x0001), struct i40e_aqc_get_version
// ---------------------------------------------------------------------------

/// `i40e_aq_get_firmware_version()`.
#[inline]
#[must_use]
pub const fn get_version() -> Desc {
    Desc::direct(opc::GET_VERSION)
}

/// Firmware and API versions (`hw->aq.fw_*`, `api_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FwVersion {
    /// `rom_ver`.
    pub rom_ver: u32,
    /// `fw_build`.
    pub fw_build: u32,
    /// `fw_major`.
    pub fw_major: u16,
    /// `fw_minor`.
    pub fw_minor: u16,
    /// `api_major`.
    pub api_major: u16,
    /// `api_minor`.
    pub api_minor: u16,
}

impl FwVersion {
    /// Decode the written-back `get_version` descriptor.
    #[inline]
    #[must_use]
    pub const fn decode(d: &Desc) -> Self {
        Self {
            rom_ver: d.p32(0),
            fw_build: d.p32(4),
            fw_major: d.p16(8),
            fw_minor: d.p16(10),
            api_major: d.p16(12),
            api_minor: d.p16(14),
        }
    }
    /// Encode (models).
    #[inline]
    #[must_use]
    pub const fn encode(&self, d: Desc) -> Desc {
        d.with32(0, self.rom_ver)
            .with32(4, self.fw_build)
            .with16(8, self.fw_major)
            .with16(10, self.fw_minor)
            .with16(12, self.api_major)
            .with16(14, self.api_minor)
    }
    /// `i40e_is_aq_api_ver_ge()`.
    #[inline]
    #[must_use]
    pub const fn api_ge(&self, major: u16, minor: u16) -> bool {
        self.api_major > major || (self.api_major == major && self.api_minor >= minor)
    }
    /// `i40e_is_fw_ver_ge()`.
    #[inline]
    #[must_use]
    pub const fn fw_ge(&self, major: u16, minor: u16) -> bool {
        self.fw_major > major || (self.fw_major == major && self.fw_minor >= minor)
    }
    /// `i40e_is_fw_ver_lt()`.
    #[inline]
    #[must_use]
    pub const fn fw_lt(&self, major: u16, minor: u16) -> bool {
        !self.fw_ge(major, minor)
    }
}

// ---------------------------------------------------------------------------
// queue_shutdown (0x0003), clear_pxe_mode (0x0110), set_phy_int_mask (0x0613)
// ---------------------------------------------------------------------------

/// `I40E_AQ_DRIVER_UNLOADING`.
pub const DRIVER_UNLOADING: u32 = 0x1;

/// `i40e_aq_queue_shutdown()`.
#[inline]
#[must_use]
pub const fn queue_shutdown(unloading: bool) -> Desc {
    Desc::direct(opc::QUEUE_SHUTDOWN).with32(0, if unloading { DRIVER_UNLOADING } else { 0 })
}

/// `i40e_aq_clear_pxe_mode()`: `rx_cnt = 0x2`.
#[inline]
#[must_use]
pub const fn clear_pxe_mode() -> Desc {
    Desc::direct(opc::CLEAR_PXE_MODE).with8(0, 0x2)
}

/// `I40E_AQ_EVENT_LINK_UPDOWN`.
pub const EVENT_LINK_UPDOWN: u16 = 0x0002;
/// `I40E_AQ_EVENT_MEDIA_NA`.
pub const EVENT_MEDIA_NA: u16 = 0x0004;
/// `I40E_AQ_EVENT_MODULE_QUAL_FAIL`.
pub const EVENT_MODULE_QUAL_FAIL: u16 = 0x0100;

/// `i40e_aq_set_phy_int_mask()`: a set bit *masks* the event.
#[inline]
#[must_use]
pub const fn set_phy_int_mask(mask: u16) -> Desc {
    Desc::direct(opc::SET_PHY_INT_MASK).with16(8, mask)
}

/// The mask `i40e_probe()` sets: only link up/down, media not available
/// and module qualification failures are reported ("note the negative
/// logic").
pub const PROBE_PHY_INT_MASK: u16 = !(EVENT_LINK_UPDOWN | EVENT_MEDIA_NA | EVENT_MODULE_QUAL_FAIL);

// ---------------------------------------------------------------------------
// request/release resource (0x0008/0x0009), struct libie_aqc_req_res
// ---------------------------------------------------------------------------

/// `I40E_NVM_RESOURCE_ID`.
pub const NVM_RESOURCE_ID: u16 = 1;
/// `I40E_RESOURCE_READ`.
pub const RESOURCE_READ: u16 = 1;
/// `I40E_RESOURCE_WRITE`.
pub const RESOURCE_WRITE: u16 = 2;

/// `i40e_aq_request_resource()`.
#[inline]
#[must_use]
pub const fn request_resource(res: u16, access: u16, number: u32) -> Desc {
    Desc::direct(opc::REQUEST_RESOURCE)
        .with16(0, res)
        .with16(2, access)
        .with32(8, number)
}

/// The `timeout` a `request_resource` completion carries (ms the holder
/// may keep it; on `EBUSY`, how long the current owner still has).
#[inline]
#[must_use]
pub const fn resource_timeout(d: &Desc) -> u32 {
    d.p32(4)
}

/// `i40e_aq_release_resource()`.
#[inline]
#[must_use]
pub const fn release_resource(res: u16, number: u32) -> Desc {
    Desc::direct(opc::RELEASE_RESOURCE)
        .with16(0, res)
        .with32(8, number)
}

// ---------------------------------------------------------------------------
// list capabilities (0x000A/0x000B), libie_aqc_list_caps(_elem)
// ---------------------------------------------------------------------------

/// Bytes per capability record (`struct libie_aqc_list_caps_elem`).
pub const CAP_ELEM_SIZE: usize = 32;
/// `i40e_get_capabilities()`'s first buffer: 40 records.
pub const CAPS_BUF_LEN: u16 = 40 * CAP_ELEM_SIZE as u16;

/// `i40e_aq_discover_capabilities()` for `opcode` (`list_func_` or
/// `list_dev_capabilities`) into a buffer of `len` bytes.
#[inline]
#[must_use]
pub const fn list_caps(opcode: u16, len: u16) -> Desc {
    Desc::indirect(opcode, len, false)
}

/// Records in a `list_*_capabilities` response (`cmd->count`).
#[inline]
#[must_use]
pub const fn caps_count(d: &Desc) -> u32 {
    d.p32(4)
}

/// One capability record.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CapElem {
    /// `cap` (`LIBIE_AQC_CAPS_*`).
    pub cap: u16,
    /// `major_ver`.
    pub major: u8,
    /// `minor_ver`.
    pub minor: u8,
    /// `number`.
    pub number: u32,
    /// `logical_id`.
    pub logical_id: u32,
    /// `phys_id`.
    pub phys_id: u32,
}

impl CapElem {
    /// Decode the record at byte `off` of `src`.
    #[inline]
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, off: usize) -> Self {
        Self {
            cap: src.u16_at(off),
            major: src.u8_at(off + 2),
            minor: src.u8_at(off + 3),
            number: src.u32_at(off + 4),
            logical_id: src.u32_at(off + 8),
            phys_id: src.u32_at(off + 12),
        }
    }
    /// Encode (models).
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; CAP_ELEM_SIZE] {
        let mut b = [0u8; CAP_ELEM_SIZE];
        b[0..2].copy_from_slice(&self.cap.to_le_bytes());
        b[2] = self.major;
        b[3] = self.minor;
        b[4..8].copy_from_slice(&self.number.to_le_bytes());
        b[8..12].copy_from_slice(&self.logical_id.to_le_bytes());
        b[12..16].copy_from_slice(&self.phys_id.to_le_bytes());
        b
    }
}

/// `LIBIE_AQC_CAPS_*` ids this driver reads.
pub mod caps {
    /// `SWITCH_MODE`.
    pub const SWITCH_MODE: u16 = 0x0001;
    /// `MNG_MODE`.
    pub const MNG_MODE: u16 = 0x0002;
    /// `NPAR_ACTIVE`.
    pub const NPAR_ACTIVE: u16 = 0x0003;
    /// `VALID_FUNCTIONS`.
    pub const VALID_FUNCTIONS: u16 = 0x0005;
    /// `SRIOV`.
    pub const SRIOV: u16 = 0x0012;
    /// `VF`.
    pub const VF: u16 = 0x0013;
    /// `VMDQ`.
    pub const VMDQ: u16 = 0x0014;
    /// `VSI`.
    pub const VSI: u16 = 0x0017;
    /// `DCB`.
    pub const DCB: u16 = 0x0018;
    /// `FCOE`.
    pub const FCOE: u16 = 0x0021;
    /// `ISCSI`.
    pub const ISCSI: u16 = 0x0022;
    /// `RSS`.
    pub const RSS: u16 = 0x0040;
    /// `RXQS`.
    pub const RXQS: u16 = 0x0041;
    /// `TXQS`.
    pub const TXQS: u16 = 0x0042;
    /// `MSIX`.
    pub const MSIX: u16 = 0x0043;
    /// `VF_MSIX`.
    pub const VF_MSIX: u16 = 0x0044;
    /// `FD`.
    pub const FD: u16 = 0x0045;
    /// `1588`.
    pub const IEEE_1588: u16 = 0x0046;
    /// `RDMA`.
    pub const RDMA: u16 = 0x0051;
    /// `FLEX10`.
    pub const FLEX10: u16 = 0x00F1;
}

/// `I40E_MAX_CHAINED_RX_BUFFERS`: `rx_buf_chain_len`.
pub const MAX_CHAINED_RX_BUFFERS: u32 = 5;

/// What `list_func_capabilities` reports (`struct i40e_hw_capabilities`,
/// the fields `i40e_parse_discover_capabilities()` fills that this driver
/// reads).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncCaps {
    /// `switch_mode`.
    pub switch_mode: u32,
    /// `management_mode`.
    pub management_mode: u32,
    /// `npar_enable`.
    pub npar_enable: bool,
    /// `valid_functions`.
    pub valid_functions: u32,
    /// `sr_iov_1_1`.
    pub sr_iov: bool,
    /// `num_vfs`.
    pub num_vfs: u32,
    /// `vf_base_id`.
    pub vf_base_id: u32,
    /// `vmdq`.
    pub vmdq: bool,
    /// `num_vsis`.
    pub num_vsis: u32,
    /// `dcb`.
    pub dcb: bool,
    /// `enabled_tcmap`.
    pub enabled_tcmap: u32,
    /// `maxtc`.
    pub maxtc: u32,
    /// `fcoe`.
    pub fcoe: bool,
    /// `iscsi`.
    pub iscsi: bool,
    /// `rss`.
    pub rss: bool,
    /// `rss_table_size`.
    pub rss_table_size: u32,
    /// `rss_table_entry_width`.
    pub rss_table_entry_width: u32,
    /// `num_rx_qp`.
    pub num_rx_qp: u32,
    /// `num_tx_qp`.
    pub num_tx_qp: u32,
    /// `base_queue`: the PF's first absolute queue.
    pub base_queue: u32,
    /// `num_msix_vectors`.
    pub num_msix_vectors: u32,
    /// `num_msix_vectors_vf`.
    pub num_msix_vectors_vf: u32,
    /// `fd`.
    pub fd: bool,
    /// `fd_filters_guaranteed`.
    pub fd_filters_guaranteed: u32,
    /// `fd_filters_best_effort`.
    pub fd_filters_best_effort: u32,
    /// `ieee_1588`.
    pub ieee_1588: bool,
    /// `iwarp`.
    pub iwarp: bool,
    /// `flex10_enable`.
    pub flex10_enable: bool,
    /// `rx_buf_chain_len`.
    pub rx_buf_chain_len: u32,
}

impl FuncCaps {
    /// One record (`i40e_parse_discover_capabilities()`'s switch).
    pub fn apply(&mut self, c: CapElem) {
        let (n, l, p) = (c.number, c.logical_id, c.phys_id);
        match c.cap {
            caps::SWITCH_MODE => self.switch_mode = n,
            caps::MNG_MODE => self.management_mode = n,
            caps::NPAR_ACTIVE => self.npar_enable = n != 0,
            caps::VALID_FUNCTIONS => self.valid_functions = n,
            caps::SRIOV => self.sr_iov |= n == 1,
            caps::VF => {
                self.num_vfs = n;
                self.vf_base_id = l;
            }
            caps::VMDQ => self.vmdq |= n == 1,
            caps::VSI => self.num_vsis = n,
            caps::DCB if n == 1 => {
                self.dcb = true;
                self.enabled_tcmap = l;
                self.maxtc = p;
            }
            caps::FCOE => self.fcoe |= n == 1,
            caps::ISCSI => self.iscsi |= n == 1,
            caps::RSS => {
                self.rss = true;
                self.rss_table_size = n;
                self.rss_table_entry_width = l;
            }
            caps::RXQS => {
                self.num_rx_qp = n;
                self.base_queue = p;
            }
            caps::TXQS => {
                self.num_tx_qp = n;
                self.base_queue = p;
            }
            caps::MSIX => self.num_msix_vectors = n,
            caps::VF_MSIX => self.num_msix_vectors_vf = n,
            caps::FD => {
                self.fd = true;
                self.fd_filters_guaranteed = n;
                self.fd_filters_best_effort = l;
            }
            caps::IEEE_1588 => self.ieee_1588 |= n == 1,
            caps::RDMA => self.iwarp |= n == 1,
            caps::FLEX10 => {
                self.flex10_enable |= if c.major == 1 { n == 1 } else { n & 1 != 0 };
            }
            _ => {}
        }
    }

    /// Parse `count` records from `src` (the indirect buffer), then the
    /// overrides: no FCoE in NPAR or Flex-10 mode, `rx_buf_chain_len`.
    #[must_use]
    pub fn parse<S: ByteSource + ?Sized>(src: &S, count: u32) -> Self {
        let mut p = Self::default();
        let fit = (src.len() / CAP_ELEM_SIZE) as u32;
        for i in 0..count.min(fit) {
            p.apply(CapElem::read(src, i as usize * CAP_ELEM_SIZE));
        }
        if p.npar_enable || p.flex10_enable {
            p.fcoe = false;
        }
        p.rx_buf_chain_len = MAX_CHAINED_RX_BUFFERS;
        p
    }
}

// ---------------------------------------------------------------------------
// mac_address_read (0x0107)
// ---------------------------------------------------------------------------

/// `I40E_AQC_LAN_ADDR_VALID`.
pub const LAN_ADDR_VALID: u16 = 0x10;
/// `I40E_AQC_PORT_ADDR_VALID`.
pub const PORT_ADDR_VALID: u16 = 0x40;
/// `sizeof(struct i40e_aqc_mac_address_read_data)`.
pub const MAC_ADDRESS_READ_LEN: u16 = 24;

/// `i40e_aq_mac_address_read()`.
#[inline]
#[must_use]
pub const fn mac_address_read() -> Desc {
    Desc::indirect(opc::MAC_ADDRESS_READ, MAC_ADDRESS_READ_LEN, false)
}

/// The addresses a `mac_address_read` returned, each only if its valid
/// flag is set (`i40e_get_mac_addr()`, `i40e_get_port_mac_addr()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MacAddrs {
    /// `pf_lan_mac` when `LAN_ADDR_VALID`.
    pub lan: Option<[u8; 6]>,
    /// `port_mac` when `PORT_ADDR_VALID`.
    pub port: Option<[u8; 6]>,
}

impl MacAddrs {
    /// Decode from the completion and the buffer.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(d: &Desc, src: &S) -> Self {
        let flags = d.p16(0);
        Self {
            lan: (flags & LAN_ADDR_VALID != 0).then(|| src.array_at::<6>(0)),
            port: (flags & PORT_ADDR_VALID != 0).then(|| src.array_at::<6>(12)),
        }
    }
}

// ---------------------------------------------------------------------------
// get_switch_config (0x0200), set_switch_config (0x0205)
// ---------------------------------------------------------------------------

/// The buffer `i40e_fetch_switch_configuration()` uses (`I40E_AQ_LARGE_BUF`).
pub const SWITCH_CONFIG_BUF_LEN: u16 = 512;
/// Bytes of the response header and of each element.
pub const SWITCH_ELEM_SIZE: usize = 16;

/// `i40e_aq_get_switch_config()` starting at `start_seid`.
#[inline]
#[must_use]
pub const fn get_switch_config(start_seid: u16, len: u16) -> Desc {
    Desc::indirect(opc::GET_SWITCH_CONFIG, len, false).with16(0, start_seid)
}

/// The SEID to continue from (0: done), from the written-back descriptor.
#[inline]
#[must_use]
pub const fn next_seid(d: &Desc) -> u16 {
    d.p16(0)
}

/// `enum i40e_switch_element_types`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ElementType {
    /// `MAC` (1).
    Mac,
    /// `PF` (2).
    Pf,
    /// `VF` (3).
    Vf,
    /// `EMP` (4).
    Emp,
    /// `BMC` (6).
    Bmc,
    /// `PE` (16).
    Pe,
    /// `VEB` (17).
    Veb,
    /// `PA` (18).
    Pa,
    /// `VSI` (19).
    Vsi,
    /// Anything else.
    Other(u8),
}

impl ElementType {
    /// From the `element_type` byte.
    #[inline]
    #[must_use]
    pub const fn from_u8(b: u8) -> Self {
        match b {
            1 => Self::Mac,
            2 => Self::Pf,
            3 => Self::Vf,
            4 => Self::Emp,
            6 => Self::Bmc,
            16 => Self::Pe,
            17 => Self::Veb,
            18 => Self::Pa,
            19 => Self::Vsi,
            n => Self::Other(n),
        }
    }
    /// The `element_type` byte.
    #[inline]
    #[must_use]
    pub const fn to_u8(self) -> u8 {
        match self {
            Self::Mac => 1,
            Self::Pf => 2,
            Self::Vf => 3,
            Self::Emp => 4,
            Self::Bmc => 6,
            Self::Pe => 16,
            Self::Veb => 17,
            Self::Pa => 18,
            Self::Vsi => 19,
            Self::Other(n) => n,
        }
    }
}

/// One switch element (`struct i40e_aqc_switch_config_element_resp`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SwitchElement {
    /// `element_type`.
    pub kind: ElementType,
    /// `seid`.
    pub seid: u16,
    /// `uplink_seid`.
    pub uplink_seid: u16,
    /// `downlink_seid`.
    pub downlink_seid: u16,
    /// `connection_type`.
    pub connection_type: u8,
}

impl SwitchElement {
    /// Decode the element at byte `off`.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, off: usize) -> Self {
        Self {
            kind: ElementType::from_u8(src.u8_at(off)),
            seid: src.u16_at(off + 2),
            uplink_seid: src.u16_at(off + 4),
            downlink_seid: src.u16_at(off + 6),
            connection_type: src.u8_at(off + 11),
        }
    }
    /// Encode (models).
    #[must_use]
    pub fn encode(&self) -> [u8; SWITCH_ELEM_SIZE] {
        let mut b = [0u8; SWITCH_ELEM_SIZE];
        b[0] = self.kind.to_u8();
        b[2..4].copy_from_slice(&self.seid.to_le_bytes());
        b[4..6].copy_from_slice(&self.uplink_seid.to_le_bytes());
        b[6..8].copy_from_slice(&self.downlink_seid.to_le_bytes());
        b[11] = self.connection_type;
        b
    }
}

/// The response header: `(num_reported, num_total)`.
#[inline]
#[must_use]
pub fn switch_config_header<S: ByteSource + ?Sized>(src: &S) -> (u16, u16) {
    (src.u16_at(0), src.u16_at(2))
}

/// The SEIDs `i40e_setup_pf_switch_element()` extracts from the reported
/// elements: the MAC's, the main VSI's (only when it is the one element,
/// "immediately after a reset"), the main VEB's.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SwitchSeids {
    /// `pf->mac_seid`.
    pub mac: Option<u16>,
    /// `pf->main_vsi_seid`.
    pub main_vsi: Option<u16>,
    /// The main VEB's seid (uplinked to the MAC).
    pub veb: Option<u16>,
}

impl SwitchSeids {
    /// Fold one element in (`num_reported` of its response).
    pub fn apply(&mut self, e: SwitchElement, num_reported: u16) {
        match e.kind {
            ElementType::Mac => self.mac = Some(e.seid),
            ElementType::Veb if Some(e.uplink_seid) == self.mac => self.veb = Some(e.seid),
            ElementType::Vsi if num_reported == 1 => {
                self.mac = Some(e.uplink_seid);
                self.main_vsi = Some(e.seid);
            }
            _ => {}
        }
    }
}

/// `I40E_AQ_SET_SWITCH_CFG_PROMISC`.
pub const SET_SWITCH_CFG_PROMISC: u16 = 0x0001;

/// The 802.1ad tags `i40e_aq_set_switch_config()` passes when the API
/// has `I40E_HW_CAP_802_1AD`: `(switch_tag, first_tag, second_tag)`.
pub type SwitchTags = (u16, u16, u16);

/// `i40e_probe()`'s tags: no internal tag (`0xffff`), 802.1ad outer,
/// 802.1Q inner.
pub const PROBE_SWITCH_TAGS: SwitchTags = (0xFFFF, 0x88A8, 0x8100);

/// `i40e_aq_set_switch_config()`.
#[inline]
#[must_use]
pub const fn set_switch_config(
    flags: u16,
    valid_flags: u16,
    mode: u8,
    tags: Option<SwitchTags>,
) -> Desc {
    let d = Desc::direct(opc::SET_SWITCH_CONFIG)
        .with16(0, flags)
        .with16(2, valid_flags)
        .with8(10, mode);
    match tags {
        Some((s, f, x)) => d.with16(4, s).with16(6, f).with16(8, x),
        None => d,
    }
}

// ---------------------------------------------------------------------------
// VSI parameters (0x0211/0x0212), struct i40e_aqc_vsi_properties_data
// ---------------------------------------------------------------------------

/// `sizeof(struct i40e_aqc_vsi_properties_data)`.
pub const VSI_PROPS_LEN: u16 = 128;

/// `I40E_AQ_VSI_PROP_SWITCH_VALID`.
pub const VSI_PROP_SWITCH_VALID: u16 = 0x0001;
/// `I40E_AQ_VSI_PROP_SECURITY_VALID`.
pub const VSI_PROP_SECURITY_VALID: u16 = 0x0002;
/// `I40E_AQ_VSI_PROP_VLAN_VALID`.
pub const VSI_PROP_VLAN_VALID: u16 = 0x0004;
/// `I40E_AQ_VSI_PROP_QUEUE_MAP_VALID`.
pub const VSI_PROP_QUEUE_MAP_VALID: u16 = 0x0040;
/// `I40E_AQ_VSI_PROP_QUEUE_OPT_VALID`.
pub const VSI_PROP_QUEUE_OPT_VALID: u16 = 0x0080;
/// `I40E_AQ_VSI_PROP_SCHED_VALID`.
pub const VSI_PROP_SCHED_VALID: u16 = 0x0200;
/// `I40E_AQ_VSI_QUE_MAP_CONTIG`.
pub const VSI_QUE_MAP_CONTIG: u16 = 0x0;
/// `I40E_AQ_VSI_QUE_MAP_NONCONTIG`.
pub const VSI_QUE_MAP_NONCONTIG: u16 = 0x1;
/// `I40E_AQ_VSI_TC_QUE_NUMBER_SHIFT`.
pub const VSI_TC_QUE_NUMBER_SHIFT: u16 = 9;
/// `I40E_AQ_VSI_TYPE_PF`.
pub const VSI_TYPE_PF: u16 = 0x2;
/// `I40E_AQ_VSI_PVLAN_MODE_ALL`.
pub const VSI_PVLAN_MODE_ALL: u8 = 0x03;
/// `I40E_AQ_VSI_PVLAN_EMOD_NOTHING`: leave tags in the frame.
pub const VSI_PVLAN_EMOD_NOTHING: u8 = 0x18;
/// `I40E_AQ_VSI_QS_HANDLE_INVALID`.
pub const VSI_QS_HANDLE_INVALID: u16 = 0xFFFF;

/// `i40e_aq_get_vsi_params()` for `seid`.
#[inline]
#[must_use]
pub const fn get_vsi_params(seid: u16) -> Desc {
    Desc::indirect(opc::GET_VSI_PARAMETERS, VSI_PROPS_LEN, false).with16(0, seid)
}

/// `i40e_aq_update_vsi_params()` for `seid` (`BUF | RD`).
#[inline]
#[must_use]
pub const fn update_vsi_params(seid: u16) -> Desc {
    Desc::indirect(opc::UPDATE_VSI_PARAMETERS, VSI_PROPS_LEN, true).with16(0, seid)
}

/// `struct i40e_aqc_add_get_update_vsi_completion`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct VsiCompletion {
    /// `seid`.
    pub seid: u16,
    /// `vsi_number`.
    pub vsi_number: u16,
    /// `vsi_used`.
    pub vsi_used: u16,
    /// `vsi_free`.
    pub vsi_free: u16,
}

impl VsiCompletion {
    /// Decode the written-back descriptor.
    #[inline]
    #[must_use]
    pub const fn decode(d: &Desc) -> Self {
        Self {
            seid: d.p16(0),
            vsi_number: d.p16(2),
            vsi_used: d.p16(4),
            vsi_free: d.p16(6),
        }
    }
    /// Encode (models).
    #[inline]
    #[must_use]
    pub const fn encode(&self, d: Desc) -> Desc {
        d.with16(0, self.seid)
            .with16(2, self.vsi_number)
            .with16(4, self.vsi_used)
            .with16(6, self.vsi_free)
    }
}

/// A VSI's properties (`struct i40e_aqc_vsi_properties_data`, 128
/// bytes): the sections software writes (first 96 bytes) and the queue
/// set handles firmware fills (last 32).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct VsiProperties {
    /// `valid_sections` (`VSI_PROP_*_VALID`).
    pub valid_sections: u16,
    /// `switch_id` with its flags.
    pub switch_id: u16,
    /// `sec_flags`.
    pub sec_flags: u8,
    /// `pvid`.
    pub pvid: u16,
    /// `fcoe_pvid`.
    pub fcoe_pvid: u16,
    /// `port_vlan_flags`.
    pub port_vlan_flags: u8,
    /// `ingress_table`.
    pub ingress_table: u32,
    /// `egress_table`.
    pub egress_table: u32,
    /// `cas_pv_tag`.
    pub cas_pv_tag: u16,
    /// `cas_pv_flags`.
    pub cas_pv_flags: u8,
    /// `mapping_flags`.
    pub mapping_flags: u16,
    /// `queue_mapping[16]`.
    pub queue_mapping: [u16; 16],
    /// `tc_mapping[8]`: per TC, queue offset (bits 8:0) and log2 count
    /// (bits 12:9).
    pub tc_mapping: [u16; 8],
    /// `queueing_opt_flags`.
    pub queueing_opt_flags: u8,
    /// `up_enable_bits`.
    pub up_enable_bits: u8,
    /// `outer_up_table`.
    pub outer_up_table: u32,
    /// `qs_handle[8]` (firmware): the Tx arbiter queue set per TC.
    pub qs_handle: [u16; 8],
    /// `stat_counter_idx` (firmware).
    pub stat_counter_idx: u16,
    /// `sched_id` (firmware).
    pub sched_id: u16,
}

impl VsiProperties {
    /// Decode from an indirect buffer.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S) -> Self {
        let mut p = Self {
            valid_sections: src.u16_at(0),
            switch_id: src.u16_at(2),
            sec_flags: src.u8_at(6),
            pvid: src.u16_at(8),
            fcoe_pvid: src.u16_at(10),
            port_vlan_flags: src.u8_at(12),
            ingress_table: src.u32_at(16),
            egress_table: src.u32_at(20),
            cas_pv_tag: src.u16_at(24),
            cas_pv_flags: src.u8_at(26),
            mapping_flags: src.u16_at(28),
            queueing_opt_flags: src.u8_at(78),
            up_enable_bits: src.u8_at(82),
            outer_up_table: src.u32_at(84),
            stat_counter_idx: src.u16_at(112),
            sched_id: src.u16_at(114),
            ..Self::default()
        };
        for (i, q) in p.queue_mapping.iter_mut().enumerate() {
            *q = src.u16_at(30 + 2 * i);
        }
        for (i, t) in p.tc_mapping.iter_mut().enumerate() {
            *t = src.u16_at(62 + 2 * i);
        }
        for (i, h) in p.qs_handle.iter_mut().enumerate() {
            *h = src.u16_at(96 + 2 * i);
        }
        p
    }

    /// Encode to the 128-byte buffer.
    #[must_use]
    pub fn encode(&self) -> [u8; VSI_PROPS_LEN as usize] {
        let mut b = [0u8; VSI_PROPS_LEN as usize];
        let put16 = |b: &mut [u8], off: usize, v: u16| {
            b[off..off + 2].copy_from_slice(&v.to_le_bytes());
        };
        put16(&mut b, 0, self.valid_sections);
        put16(&mut b, 2, self.switch_id);
        b[6] = self.sec_flags;
        put16(&mut b, 8, self.pvid);
        put16(&mut b, 10, self.fcoe_pvid);
        b[12] = self.port_vlan_flags;
        b[16..20].copy_from_slice(&self.ingress_table.to_le_bytes());
        b[20..24].copy_from_slice(&self.egress_table.to_le_bytes());
        put16(&mut b, 24, self.cas_pv_tag);
        b[26] = self.cas_pv_flags;
        put16(&mut b, 28, self.mapping_flags);
        for (i, q) in self.queue_mapping.iter().enumerate() {
            put16(&mut b, 30 + 2 * i, *q);
        }
        for (i, t) in self.tc_mapping.iter().enumerate() {
            put16(&mut b, 62 + 2 * i, *t);
        }
        b[78] = self.queueing_opt_flags;
        b[82] = self.up_enable_bits;
        b[84..88].copy_from_slice(&self.outer_up_table.to_le_bytes());
        for (i, h) in self.qs_handle.iter().enumerate() {
            put16(&mut b, 96 + 2 * i, *h);
        }
        put16(&mut b, 112, self.stat_counter_idx);
        put16(&mut b, 114, self.sched_id);
        b
    }
}

/// `i40e_vsi_setup_queue_map()`'s `pow`: the least `p` with `2^p >=
/// qcount` (0 for one queue), computed as Linux does.
#[inline]
#[must_use]
pub const fn queue_count_order(qcount: u16) -> u16 {
    let mut pow = 0u16;
    let mut num = qcount;
    while num != 0 && (1u32 << pow) < qcount as u32 {
        pow += 1;
        num >>= 1;
    }
    pow
}

/// A TC's `tc_mapping` word: queue `offset` and `qcount` queues.
#[inline]
#[must_use]
pub const fn tc_qmap(offset: u16, qcount: u16) -> u16 {
    (offset & 0x1FF) | (queue_count_order(qcount) << VSI_TC_QUE_NUMBER_SHIFT)
}

/// `(offset, count)` from a `tc_mapping` word (`count` is `2^pow`).
#[inline]
#[must_use]
pub const fn tc_qmap_decode(w: u16) -> (u16, u16) {
    (w & 0x1FF, 1 << ((w >> VSI_TC_QUE_NUMBER_SHIFT) & 0xF))
}

/// The queue-map update `i40e_vsi_config_tc()` sends for the main VSI
/// with only TC0 enabled (`i40e_vsi_setup_queue_map(vsi, ctxt, 1,
/// false)`): `qcount` contiguous queues from `base_queue`, TC0 at offset
/// 0, the other TCs zero.
#[must_use]
pub fn main_vsi_queue_map(current: &VsiProperties, base_queue: u16, qcount: u16) -> VsiProperties {
    let mut p = *current;
    p.valid_sections = VSI_PROP_QUEUE_MAP_VALID;
    p.queue_mapping = [0; 16];
    p.queue_mapping[0] = base_queue;
    p.mapping_flags = VSI_QUE_MAP_CONTIG;
    p.tc_mapping = [0; 8];
    p.tc_mapping[0] = tc_qmap(0, qcount);
    p
}

// ---------------------------------------------------------------------------
// get_link_status (0x0607)
// ---------------------------------------------------------------------------

/// `I40E_AQ_LSE_DISABLE`.
pub const LSE_DISABLE: u16 = 0x2;
/// `I40E_AQ_LSE_ENABLE`.
pub const LSE_ENABLE: u16 = 0x3;
/// `I40E_AQ_LSE_IS_ENABLED` (response).
pub const LSE_IS_ENABLED: u16 = 0x1;
/// `I40E_AQ_LINK_UP`.
pub const LINK_UP: u8 = 0x01;
/// `I40E_AQ_MEDIA_AVAILABLE`.
pub const MEDIA_AVAILABLE: u8 = 0x40;
/// `I40E_AQ_AN_COMPLETED`.
pub const AN_COMPLETED: u8 = 0x01;
/// `I40E_AQ_LINK_PAUSE_TX`.
pub const LINK_PAUSE_TX: u8 = 0x20;
/// `I40E_AQ_LINK_PAUSE_RX`.
pub const LINK_PAUSE_RX: u8 = 0x40;
/// `I40E_AQ_QUALIFIED_MODULE`.
pub const QUALIFIED_MODULE: u8 = 0x80;
/// `I40E_AQ_CONFIG_CRC_ENA`.
pub const CONFIG_CRC_ENA: u8 = 0x04;
/// `I40E_PHY_TYPE_NOT_SUPPORTED_HIGH_TEMP`.
pub const PHY_TYPE_NOT_SUPPORTED_HIGH_TEMP: u8 = 0xFD;

/// `i40e_aq_get_link_info(hw, enable_lse, ..)`.
#[inline]
#[must_use]
pub const fn get_link_status(enable_lse: bool) -> Desc {
    Desc::direct(opc::GET_LINK_STATUS).with16(0, if enable_lse { LSE_ENABLE } else { LSE_DISABLE })
}

/// `enum i40e_aq_link_speed`: one bit per speed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkSpeed {
    /// `I40E_LINK_SPEED_100MB`.
    M100,
    /// `I40E_LINK_SPEED_1GB`.
    G1,
    /// `I40E_LINK_SPEED_2_5GB`.
    G2_5,
    /// `I40E_LINK_SPEED_5GB`.
    G5,
    /// `I40E_LINK_SPEED_10GB`.
    G10,
    /// `I40E_LINK_SPEED_20GB`.
    G20,
    /// `I40E_LINK_SPEED_25GB`.
    G25,
    /// `I40E_LINK_SPEED_40GB`.
    G40,
}

impl LinkSpeed {
    /// From the `link_speed` byte; `None` for `I40E_LINK_SPEED_UNKNOWN`
    /// or a byte that is not one speed.
    #[inline]
    #[must_use]
    pub const fn from_aq(b: u8) -> Option<Self> {
        match b {
            0x01 => Some(Self::G2_5),
            0x02 => Some(Self::M100),
            0x04 => Some(Self::G1),
            0x08 => Some(Self::G10),
            0x10 => Some(Self::G40),
            0x20 => Some(Self::G20),
            0x40 => Some(Self::G25),
            0x80 => Some(Self::G5),
            _ => None,
        }
    }
    /// The `link_speed` byte.
    #[inline]
    #[must_use]
    pub const fn to_aq(self) -> u8 {
        match self {
            Self::G2_5 => 0x01,
            Self::M100 => 0x02,
            Self::G1 => 0x04,
            Self::G10 => 0x08,
            Self::G40 => 0x10,
            Self::G20 => 0x20,
            Self::G25 => 0x40,
            Self::G5 => 0x80,
        }
    }
    /// Megabits per second.
    #[inline]
    #[must_use]
    pub const fn mbps(self) -> u32 {
        match self {
            Self::M100 => 100,
            Self::G1 => 1000,
            Self::G2_5 => 2500,
            Self::G5 => 5000,
            Self::G10 => 10_000,
            Self::G20 => 20_000,
            Self::G25 => 25_000,
            Self::G40 => 40_000,
        }
    }
}

/// Flow control as resolved by firmware (`hw->fc.current_mode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FcMode {
    /// `I40E_FC_NONE`.
    #[default]
    None,
    /// `I40E_FC_RX_PAUSE`.
    RxPause,
    /// `I40E_FC_TX_PAUSE`.
    TxPause,
    /// `I40E_FC_FULL`.
    Full,
}

/// Link state as `get_link_status` reports it (`struct i40e_link_status`
/// as `i40e_aq_get_link_info()` fills it); the same parameters arrive in
/// a link event on the ARQ.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LinkStatus {
    /// `phy_type`.
    pub phy_type: u8,
    /// `link_speed` (raw byte).
    pub link_speed: u8,
    /// `link_info`.
    pub link_info: u8,
    /// `an_info`.
    pub an_info: u8,
    /// `ext_info`.
    pub ext_info: u8,
    /// `loopback & I40E_AQ_LOOPBACK_MASK`.
    pub loopback: u8,
    /// `max_frame_size`.
    pub max_frame_size: u16,
    /// `config`.
    pub config: u8,
    /// `lse_enable` (`LSE_IS_ENABLED` in `command_flags`).
    pub lse_enable: bool,
}

impl LinkStatus {
    /// Decode the parameters (a completion or an ARQ event).
    #[inline]
    #[must_use]
    pub const fn decode(d: &Desc) -> Self {
        Self {
            phy_type: d.p8(2),
            link_speed: d.p8(3),
            link_info: d.p8(4),
            an_info: d.p8(5),
            ext_info: d.p8(6),
            loopback: d.p8(7) & 0x07,
            max_frame_size: d.p16(8),
            config: d.p8(10),
            lse_enable: d.p16(0) & LSE_IS_ENABLED != 0,
        }
    }
    /// Encode (models).
    #[inline]
    #[must_use]
    pub const fn encode(&self, d: Desc) -> Desc {
        d.with16(0, if self.lse_enable { LSE_IS_ENABLED } else { 0 })
            .with8(2, self.phy_type)
            .with8(3, self.link_speed)
            .with8(4, self.link_info)
            .with8(5, self.an_info)
            .with8(6, self.ext_info)
            .with8(7, self.loopback)
            .with16(8, self.max_frame_size)
            .with8(10, self.config)
    }
    /// Is the link up (`I40E_AQ_LINK_UP` in `link_info`)?
    #[inline]
    #[must_use]
    pub const fn up(&self) -> bool {
        self.link_info & LINK_UP != 0
    }
    /// The speed when up.
    #[inline]
    #[must_use]
    pub const fn speed(&self) -> Option<LinkSpeed> {
        LinkSpeed::from_aq(self.link_speed)
    }
    /// Pause resolution (`i40e_aq_get_link_info()`'s fc update).
    #[inline]
    #[must_use]
    pub const fn fc(&self) -> FcMode {
        match (
            self.an_info & LINK_PAUSE_TX != 0,
            self.an_info & LINK_PAUSE_RX != 0,
        ) {
            (true, true) => FcMode::Full,
            (true, false) => FcMode::TxPause,
            (false, true) => FcMode::RxPause,
            (false, false) => FcMode::None,
        }
    }
    /// `i40e_handle_link_event()`'s unqualified-module test: media
    /// present, module not qualified, link down.
    #[inline]
    #[must_use]
    pub const fn unqualified_module(&self) -> bool {
        self.link_info & MEDIA_AVAILABLE != 0
            && self.an_info & QUALIFIED_MODULE == 0
            && self.link_info & LINK_UP == 0
    }
}

// ---------------------------------------------------------------------------
// nvm_read (0x0701), struct i40e_aqc_nvm_update
// ---------------------------------------------------------------------------

/// `I40E_AQ_NVM_LAST_CMD`.
pub const NVM_LAST_CMD: u8 = 0x01;
/// `I40E_SR_SECTOR_SIZE_IN_WORDS`: one AQ read may not cross a 4 KiB
/// sector.
pub const SR_SECTOR_WORDS: u32 = 0x800;

/// `i40e_aq_read_nvm()`: `length` bytes from byte `offset` of module
/// `module` (0: the flat shadow RAM). `None` if the offset's top byte is
/// set (Linux `-EINVAL`).
#[inline]
#[must_use]
pub const fn nvm_read(module: u8, offset: u32, length: u16, last: bool) -> Option<Desc> {
    if offset & 0xFF00_0000 != 0 {
        return None;
    }
    Some(
        Desc::indirect(opc::NVM_READ, length, false)
            .with8(0, if last { NVM_LAST_CMD } else { 0 })
            .with8(1, module)
            .with16(2, length)
            .with32(4, offset),
    )
}

/// The next AQ read of `i40e_read_nvm_buffer_aq()`: from word `offset`,
/// with `remaining` words still wanted, as many words as fit before the
/// next sector boundary.
#[inline]
#[must_use]
pub const fn nvm_chunk(offset: u32, remaining: u32) -> u32 {
    let room = SR_SECTOR_WORDS - offset % SR_SECTOR_WORDS;
    if remaining < room { remaining } else { room }
}

/// `i40e_read_nvm_aq()`'s checks: inside the shadow RAM, at most one
/// sector, not straddling two.
#[inline]
#[must_use]
pub const fn nvm_read_ok(offset: u32, words: u32, sr_words: u32) -> bool {
    words != 0
        && offset as u64 + words as u64 <= sr_words as u64
        && words <= SR_SECTOR_WORDS
        && (offset + words - 1) / SR_SECTOR_WORDS == offset / SR_SECTOR_WORDS
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn version_comparisons() {
        let v = FwVersion {
            fw_major: 4,
            fw_minor: 40,
            api_major: 1,
            api_minor: 7,
            ..FwVersion::default()
        };
        assert!(v.api_ge(1, 7) && !v.api_ge(1, 8) && v.api_ge(0, 99));
        assert!(v.fw_ge(4, 40) && v.fw_lt(4, 41) && !v.fw_lt(4, 33));
        assert_eq!(FwVersion::decode(&v.encode(get_version())), v);
    }

    #[test]
    fn capabilities_parse_like_linux() {
        let recs = [
            CapElem {
                cap: caps::VSI,
                number: 384,
                ..CapElem::default()
            },
            CapElem {
                cap: caps::RXQS,
                number: 64,
                phys_id: 128,
                ..CapElem::default()
            },
            CapElem {
                cap: caps::TXQS,
                number: 64,
                phys_id: 128,
                ..CapElem::default()
            },
            CapElem {
                cap: caps::MSIX,
                number: 129,
                ..CapElem::default()
            },
            CapElem {
                cap: caps::FCOE,
                number: 1,
                ..CapElem::default()
            },
            CapElem {
                cap: caps::NPAR_ACTIVE,
                number: 1,
                ..CapElem::default()
            },
            CapElem {
                cap: caps::RSS,
                number: 512,
                logical_id: 7,
                ..CapElem::default()
            },
        ];
        let mut buf = std::vec::Vec::new();
        for r in recs {
            buf.extend_from_slice(&r.encode());
        }
        let c = FuncCaps::parse(&buf[..], recs.len() as u32);
        assert_eq!(
            (c.num_vsis, c.num_rx_qp, c.num_tx_qp, c.base_queue),
            (384, 64, 64, 128)
        );
        assert_eq!((c.num_msix_vectors, c.rss_table_size), (129, 512));
        assert!(!c.fcoe, "NPAR disables FCoE");
        assert_eq!(c.rx_buf_chain_len, 5);
        // A count larger than the buffer reads only what is there.
        assert_eq!(FuncCaps::parse(&buf[..64], 100).num_rx_qp, 64);
    }

    #[test]
    fn switch_config_finds_the_main_vsi_after_reset() {
        let mut s = SwitchSeids::default();
        let vsi = SwitchElement {
            kind: ElementType::Vsi,
            seid: 512,
            uplink_seid: 2,
            downlink_seid: 16,
            connection_type: 1,
        };
        s.apply(vsi, 1);
        assert_eq!((s.mac, s.main_vsi), (Some(2), Some(512)));
        let mut t = SwitchSeids::default();
        t.apply(vsi, 3);
        assert_eq!(t.main_vsi, None, "only when it is the one element");
        let b = vsi.encode();
        assert_eq!(SwitchElement::read(&b[..], 0), vsi);
    }

    #[test]
    fn queue_map_matches_i40e_vsi_setup_queue_map() {
        assert_eq!(queue_count_order(1), 0);
        assert_eq!(queue_count_order(2), 1);
        assert_eq!(queue_count_order(3), 2);
        assert_eq!(queue_count_order(4), 2);
        assert_eq!(queue_count_order(64), 6);
        assert_eq!(tc_qmap(0, 4), 2 << 9);
        let p = main_vsi_queue_map(&VsiProperties::default(), 8, 4);
        assert_eq!(p.valid_sections, VSI_PROP_QUEUE_MAP_VALID);
        assert_eq!((p.queue_mapping[0], p.tc_mapping[0]), (8, 2 << 9));
    }

    #[test]
    fn link_status_decodes() {
        let l = LinkStatus {
            phy_type: 0x16,
            link_speed: 0x10,
            link_info: LINK_UP | MEDIA_AVAILABLE,
            an_info: AN_COMPLETED | QUALIFIED_MODULE | LINK_PAUSE_RX,
            max_frame_size: 9728,
            lse_enable: true,
            ..LinkStatus::default()
        };
        let d = l.encode(get_link_status(true));
        let r = LinkStatus::decode(&d);
        assert_eq!(r, l);
        assert!(r.up() && !r.unqualified_module());
        assert_eq!(r.speed(), Some(LinkSpeed::G40));
        assert_eq!(r.fc(), FcMode::RxPause);
    }

    #[test]
    fn nvm_read_rejects_a_high_offset_byte() {
        assert!(nvm_read(0, 0x0100_0000, 2, true).is_none());
        let d = nvm_read(0, 0x7E, 2, true).unwrap();
        assert_eq!((d.p8(0), d.p16(2), d.p32(4), d.datalen), (1, 2, 0x7E, 2));
    }

    proptest! {
        #[test]
        fn vsi_properties_round_trip(raw in prop::collection::vec(any::<u8>(), 128)) {
            let p = VsiProperties::read(&raw[..]);
            prop_assert_eq!(VsiProperties::read(&p.encode()[..]), p);
        }

        #[test]
        fn queue_order_is_the_ceiling_log(q in 1u16..=2048) {
            let p = queue_count_order(q);
            prop_assert!((1u32 << p) >= u32::from(q));
            prop_assert!(p == 0 || (1u32 << (p - 1)) < u32::from(q));
        }

        #[test]
        fn nvm_chunks_never_cross_a_sector(off in 0u32..0x8000, words in 1u32..0x3000) {
            let (mut o, mut left) = (off, words);
            while left > 0 {
                let n = nvm_chunk(o, left);
                prop_assert!(n >= 1 && nvm_read_ok(o, n, u32::MAX));
                o += n;
                left -= n;
            }
        }

        #[test]
        fn link_speeds_round_trip(b in any::<u8>()) {
            if let Some(s) = LinkSpeed::from_aq(b) {
                prop_assert_eq!(s.to_aq(), b);
                prop_assert_eq!(b.count_ones(), 1);
            } else {
                prop_assert!(b.count_ones() != 1);
            }
        }
    }
}
