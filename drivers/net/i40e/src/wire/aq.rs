//! The Admin Queue commands this driver issues or receives (`enum
//! i40e_admin_queue_opc`). The descriptor itself (`struct libie_aq_desc`,
//! shared by i40e, ice and iavf), its flags and return codes, and the
//! generic opcodes are [`libie`]'s ([`libie::Desc`], [`libie::opc`]).

/// Admin Queue opcodes this driver issues or receives
/// (`enum i40e_admin_queue_opc`; the generic ones are [`libie::opc`]).
pub mod opc {
    /// `mac_address_read` (indirect).
    pub const MAC_ADDRESS_READ: u16 = 0x0107;
    /// `clear_pxe_mode` (direct).
    pub const CLEAR_PXE_MODE: u16 = 0x0110;
    /// `get_switch_config` (indirect).
    pub const GET_SWITCH_CONFIG: u16 = 0x0200;
    /// `set_switch_config` (direct).
    pub const SET_SWITCH_CONFIG: u16 = 0x0205;
    /// `add_vsi` (indirect).
    pub const ADD_VSI: u16 = 0x0210;
    /// `update_vsi_parameters` (indirect).
    pub const UPDATE_VSI_PARAMETERS: u16 = 0x0211;
    /// `get_vsi_parameters` (indirect).
    pub const GET_VSI_PARAMETERS: u16 = 0x0212;
    /// `rx_ctl_reg_read` (direct).
    pub const RX_CTL_REG_READ: u16 = 0x0206;
    /// `rx_ctl_reg_write` (direct).
    pub const RX_CTL_REG_WRITE: u16 = 0x0207;
    /// `add_macvlan` (indirect).
    pub const ADD_MACVLAN: u16 = 0x0250;
    /// `remove_macvlan` (indirect).
    pub const REMOVE_MACVLAN: u16 = 0x0251;
    /// `set_vsi_promiscuous_modes` (direct).
    pub const SET_VSI_PROMISCUOUS_MODES: u16 = 0x0254;
    /// `set_rss_key` (indirect).
    pub const SET_RSS_KEY: u16 = 0x0B02;
    /// `set_rss_lut` (indirect).
    pub const SET_RSS_LUT: u16 = 0x0B03;
    /// `get_link_status` (direct; also the link event on the ARQ).
    pub const GET_LINK_STATUS: u16 = 0x0607;
    /// `set_phy_int_mask` (direct).
    pub const SET_PHY_INT_MASK: u16 = 0x0613;
    /// `nvm_read` (indirect).
    pub const NVM_READ: u16 = 0x0701;
    /// `send_msg_to_pf` (ARQ: a VF mailbox message).
    pub const SEND_MSG_TO_PF: u16 = 0x0801;
    /// `lldp_update_mib` (ARQ).
    pub const LLDP_UPDATE_MIB: u16 = 0x0A01;
    /// `event_lan_overflow` (ARQ).
    pub const EVENT_LAN_OVERFLOW: u16 = 0x1001;
}
