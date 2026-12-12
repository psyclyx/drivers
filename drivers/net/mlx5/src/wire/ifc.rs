//! The `mlx5_ifc.h` fields this driver uses, one module per PRM
//! structure, named after Linux's `struct mlx5_ifc_<name>_bits`. Offsets
//! are bit offsets from the start of the structure (the
//! `reserved_at_<offset>` arithmetic of the header); byte constants are
//! where an embedded structure or array starts. A context embedded in a
//! command is addressed with [`Fld::at`].
//!
//! The model decodes commands with these same constants; what it *does*
//! with them is written independently.

#![allow(missing_docs)] // every constant is named after the mlx5_ifc.h field it mirrors

use super::prm::{Fld, Fld64};

/// Command opcodes (`MLX5_CMD_OP_*`).
pub mod opcode {
    pub const QUERY_HCA_CAP: u16 = 0x100;
    pub const INIT_HCA: u16 = 0x102;
    pub const TEARDOWN_HCA: u16 = 0x103;
    pub const ENABLE_HCA: u16 = 0x104;
    pub const DISABLE_HCA: u16 = 0x105;
    pub const QUERY_PAGES: u16 = 0x107;
    pub const MANAGE_PAGES: u16 = 0x108;
    pub const SET_HCA_CAP: u16 = 0x109;
    pub const QUERY_ISSI: u16 = 0x10a;
    pub const SET_ISSI: u16 = 0x10b;
    pub const CREATE_MKEY: u16 = 0x200;
    pub const DESTROY_MKEY: u16 = 0x202;
    pub const CREATE_EQ: u16 = 0x301;
    pub const DESTROY_EQ: u16 = 0x302;
    pub const CREATE_CQ: u16 = 0x400;
    pub const DESTROY_CQ: u16 = 0x401;
    pub const QUERY_VPORT_STATE: u16 = 0x750;
    pub const QUERY_NIC_VPORT_CONTEXT: u16 = 0x754;
    pub const ALLOC_PD: u16 = 0x800;
    pub const DEALLOC_PD: u16 = 0x801;
    pub const ALLOC_UAR: u16 = 0x802;
    pub const DEALLOC_UAR: u16 = 0x803;
    pub const ALLOC_TRANSPORT_DOMAIN: u16 = 0x816;
    pub const DEALLOC_TRANSPORT_DOMAIN: u16 = 0x817;
    pub const CREATE_TIR: u16 = 0x900;
    pub const DESTROY_TIR: u16 = 0x902;
    pub const CREATE_SQ: u16 = 0x904;
    pub const MODIFY_SQ: u16 = 0x905;
    pub const DESTROY_SQ: u16 = 0x906;
    pub const CREATE_RQ: u16 = 0x908;
    pub const MODIFY_RQ: u16 = 0x909;
    pub const DESTROY_RQ: u16 = 0x90a;
    pub const CREATE_TIS: u16 = 0x912;
    pub const DESTROY_TIS: u16 = 0x914;
    pub const ACCESS_REG: u16 = 0x805;
    pub const MODIFY_NIC_VPORT_CONTEXT: u16 = 0x755;
    pub const CREATE_RQT: u16 = 0x916;
    pub const DESTROY_RQT: u16 = 0x918;
    pub const SET_FLOW_TABLE_ROOT: u16 = 0x92f;
    pub const CREATE_FLOW_TABLE: u16 = 0x930;
    pub const DESTROY_FLOW_TABLE: u16 = 0x931;
    pub const CREATE_FLOW_GROUP: u16 = 0x933;
    pub const DESTROY_FLOW_GROUP: u16 = 0x934;
    pub const SET_FLOW_TABLE_ENTRY: u16 = 0x936;
    pub const DELETE_FLOW_TABLE_ENTRY: u16 = 0x938;

    /// Linux `mlx5_command_str()` for the opcodes above.
    #[must_use]
    pub const fn name(op: u16) -> &'static str {
        match op {
            QUERY_HCA_CAP => "QUERY_HCA_CAP",
            INIT_HCA => "INIT_HCA",
            TEARDOWN_HCA => "TEARDOWN_HCA",
            ENABLE_HCA => "ENABLE_HCA",
            DISABLE_HCA => "DISABLE_HCA",
            QUERY_PAGES => "QUERY_PAGES",
            MANAGE_PAGES => "MANAGE_PAGES",
            SET_HCA_CAP => "SET_HCA_CAP",
            QUERY_ISSI => "QUERY_ISSI",
            SET_ISSI => "SET_ISSI",
            CREATE_MKEY => "CREATE_MKEY",
            DESTROY_MKEY => "DESTROY_MKEY",
            CREATE_EQ => "CREATE_EQ",
            DESTROY_EQ => "DESTROY_EQ",
            CREATE_CQ => "CREATE_CQ",
            DESTROY_CQ => "DESTROY_CQ",
            QUERY_VPORT_STATE => "QUERY_VPORT_STATE",
            QUERY_NIC_VPORT_CONTEXT => "QUERY_NIC_VPORT_CONTEXT",
            ALLOC_PD => "ALLOC_PD",
            DEALLOC_PD => "DEALLOC_PD",
            ALLOC_UAR => "ALLOC_UAR",
            DEALLOC_UAR => "DEALLOC_UAR",
            ALLOC_TRANSPORT_DOMAIN => "ALLOC_TRANSPORT_DOMAIN",
            DEALLOC_TRANSPORT_DOMAIN => "DEALLOC_TRANSPORT_DOMAIN",
            CREATE_TIR => "CREATE_TIR",
            DESTROY_TIR => "DESTROY_TIR",
            CREATE_SQ => "CREATE_SQ",
            MODIFY_SQ => "MODIFY_SQ",
            DESTROY_SQ => "DESTROY_SQ",
            CREATE_RQ => "CREATE_RQ",
            MODIFY_RQ => "MODIFY_RQ",
            DESTROY_RQ => "DESTROY_RQ",
            CREATE_TIS => "CREATE_TIS",
            DESTROY_TIS => "DESTROY_TIS",
            ACCESS_REG => "ACCESS_REG",
            MODIFY_NIC_VPORT_CONTEXT => "MODIFY_NIC_VPORT_CONTEXT",
            CREATE_RQT => "CREATE_RQT",
            DESTROY_RQT => "DESTROY_RQT",
            SET_FLOW_TABLE_ROOT => "SET_FLOW_TABLE_ROOT",
            CREATE_FLOW_TABLE => "CREATE_FLOW_TABLE",
            DESTROY_FLOW_TABLE => "DESTROY_FLOW_TABLE",
            CREATE_FLOW_GROUP => "CREATE_FLOW_GROUP",
            DESTROY_FLOW_GROUP => "DESTROY_FLOW_GROUP",
            SET_FLOW_TABLE_ENTRY => "SET_FLOW_TABLE_ENTRY",
            DELETE_FLOW_TABLE_ENTRY => "DELETE_FLOW_TABLE_ENTRY",
            _ => "unknown command opcode",
        }
    }
}

/// Every command input starts `opcode`, `uid`, -, `op_mod` (`mbox_in`).
pub mod mbox_in {
    use super::Fld;
    pub const OPCODE: Fld = Fld::new(0x00, 0x10);
    pub const UID: Fld = Fld::new(0x10, 0x10);
    pub const OP_MOD: Fld = Fld::new(0x30, 0x10);
    /// Bytes of the common header.
    pub const LEN: usize = 0x10;
}

/// Every command output starts `status`, -, `syndrome` (`mbox_out`).
pub mod mbox_out {
    use super::Fld;
    pub const STATUS: Fld = Fld::new(0x00, 0x08);
    pub const SYNDROME: Fld = Fld::new(0x20, 0x20);
    /// Bytes of the common header (and of every output that has no more).
    pub const LEN: usize = 0x10;
}

/// `enable_hca_in` / `disable_hca_in`.
pub mod enable_hca_in {
    use super::Fld;
    pub const EMBEDDED_CPU_FUNCTION: Fld = Fld::new(0x40, 1);
    pub const FUNCTION_ID: Fld = Fld::new(0x50, 0x10);
}

/// `query_issi_out`.
pub mod query_issi_out {
    use super::Fld;
    pub const CURRENT_ISSI: Fld = Fld::new(0x50, 0x10);
    pub const SUPPORTED_ISSI_DW0: Fld = Fld::new(0x360, 0x20);
    pub const LEN: usize = 0x70;
}

/// `set_issi_in`.
pub mod set_issi_in {
    use super::Fld;
    pub const CURRENT_ISSI: Fld = Fld::new(0x50, 0x10);
}

/// `query_pages_in` / `query_pages_out`.
pub mod query_pages {
    use super::Fld;
    pub const EMBEDDED_CPU_FUNCTION: Fld = Fld::new(0x40, 1);
    pub const FUNCTION_ID: Fld = Fld::new(0x50, 0x10);
    /// Output: signed; positive asks for pages, negative offers them back.
    pub const NUM_PAGES: Fld = Fld::new(0x60, 0x20);
    /// `MLX5_QUERY_PAGES_IN_OP_MOD_BOOT_PAGES`.
    pub const OP_MOD_BOOT: u16 = 1;
    /// `MLX5_QUERY_PAGES_IN_OP_MOD_INIT_PAGES`.
    pub const OP_MOD_INIT: u16 = 2;
    /// `MLX5_QUERY_PAGES_IN_OP_MOD_REGULAR_PAGES`.
    pub const OP_MOD_REGULAR: u16 = 3;
}

/// `manage_pages_in` / `manage_pages_out`.
pub mod manage_pages {
    use super::Fld;
    pub const EMBEDDED_CPU_FUNCTION: Fld = Fld::new(0x40, 1);
    pub const FUNCTION_ID: Fld = Fld::new(0x50, 0x10);
    pub const INPUT_NUM_ENTRIES: Fld = Fld::new(0x60, 0x20);
    pub const OUTPUT_NUM_ENTRIES: Fld = Fld::new(0x40, 0x20);
    /// Byte offset of `pas[]` in both directions.
    pub const PAS: usize = 0x10;
    /// `MLX5_PAGES_CANT_GIVE`.
    pub const OP_MOD_CANT_GIVE: u16 = 0;
    /// `MLX5_PAGES_GIVE`.
    pub const OP_MOD_GIVE: u16 = 1;
    /// `MLX5_PAGES_TAKE`.
    pub const OP_MOD_TAKE: u16 = 2;
}

/// `query_hca_cap_in` / `query_hca_cap_out` / `set_hca_cap_in`.
pub mod hca_cap {
    /// Byte offset of `capability` in the output of QUERY and the input of SET.
    pub const CAPABILITY: usize = 0x10;
    /// Bytes of `hca_cap_union`.
    pub const CAP_LEN: usize = 0x1000;
    /// Bytes of the command (both directions that carry a capability).
    pub const LEN: usize = CAPABILITY + CAP_LEN;
    /// `HCA_CAP_OPMOD_GET_MAX`.
    pub const GET_MAX: u16 = 0;
    /// `HCA_CAP_OPMOD_GET_CUR`.
    pub const GET_CUR: u16 = 1;
    /// `MLX5_CAP_GENERAL`.
    pub const GENERAL: u16 = 0;
    /// `MLX5_CAP_ETHERNET_OFFLOADS`.
    pub const ETHERNET_OFFLOADS: u16 = 1;
}

/// `cmd_hca_cap` (relative to the capability).
pub mod cmd_hca_cap {
    use super::Fld;
    pub const PAGE_REQUEST_DISABLE: Fld = Fld::new(0x06, 1);
    pub const ABS_NATIVE_PORT_NUM: Fld = Fld::new(0x07, 1);
    pub const HCA_CAP_2: Fld = Fld::new(0x20, 1);
    pub const VHCA_ID: Fld = Fld::new(0x30, 0x10);
    pub const LOG_MAX_QP: Fld = Fld::new(0x9b, 5);
    pub const LOG_MAX_CQ_SZ: Fld = Fld::new(0xc8, 8);
    pub const LOG_MAX_CQ: Fld = Fld::new(0xdb, 5);
    pub const LOG_MAX_EQ_SZ: Fld = Fld::new(0xe0, 8);
    pub const LOG_MAX_MKEY: Fld = Fld::new(0xea, 6);
    pub const LOG_MAX_EQ: Fld = Fld::new(0xfc, 4);
    pub const RELEASE_ALL_PAGES: Fld = Fld::new(0x145, 1);
    pub const CACHE_LINE_128BYTE: Fld = Fld::new(0x164, 1);
    pub const PKEY_TABLE_SIZE: Fld = Fld::new(0x190, 0x10);
    pub const VPORT_GROUP_MANAGER: Fld = Fld::new(0x1a0, 1);
    pub const PORT_TYPE: Fld = Fld::new(0x1b6, 2);
    pub const NUM_PORTS: Fld = Fld::new(0x1b8, 8);
    pub const CQE_VERSION: Fld = Fld::new(0x1fc, 4);
    pub const CMDIF_CHECKSUM: Fld = Fld::new(0x210, 2);
    pub const DCT: Fld = Fld::new(0x21a, 1);
    pub const ETH_NET_OFFLOADS: Fld = Fld::new(0x21c, 1);
    pub const ROCE: Fld = Fld::new(0x21d, 1);
    pub const UAR_4K: Fld = Fld::new(0x240, 1);
    pub const LOG_PG_SZ: Fld = Fld::new(0x258, 8);
    pub const BF: Fld = Fld::new(0x260, 1);
    pub const LOG_BF_REG_SIZE: Fld = Fld::new(0x26b, 5);
    pub const MAX_WQE_SZ_SQ: Fld = Fld::new(0x290, 0x10);
    pub const MAX_WQE_SZ_RQ: Fld = Fld::new(0x2b0, 0x10);
    pub const LOG_MAX_TRANSPORT_DOMAIN: Fld = Fld::new(0x323, 5);
    pub const LOG_MAX_PD: Fld = Fld::new(0x32b, 5);
    pub const LOG_MAX_RQ: Fld = Fld::new(0x363, 5);
    pub const LOG_MAX_SQ: Fld = Fld::new(0x36b, 5);
    pub const LOG_MAX_TIR: Fld = Fld::new(0x373, 5);
    pub const LOG_MAX_TIS: Fld = Fld::new(0x37b, 5);
    pub const LOG_MAX_WQ_SZ: Fld = Fld::new(0x3db, 5);
    pub const MAX_NUM_EQS: Fld = Fld::new(0x470, 0x10);
    pub const LOG_UAR_PAGE_SZ: Fld = Fld::new(0x490, 0x10);
    pub const SW_OWNER_ID: Fld = Fld::new(0x61e, 1);
    /// `MLX5_CAP_PORT_TYPE_IB`.
    pub const PORT_TYPE_IB: u32 = 0;
    /// `MLX5_CAP_PORT_TYPE_ETH`.
    pub const PORT_TYPE_ETH: u32 = 1;
}

/// `per_protocol_networking_offload_caps` (relative to the capability).
pub mod eth_cap {
    use super::Fld;
    pub const CSUM_CAP: Fld = Fld::new(0x00, 1);
    pub const VLAN_CAP: Fld = Fld::new(0x01, 1);
    pub const LRO_CAP: Fld = Fld::new(0x02, 1);
    pub const MAX_LSO_CAP: Fld = Fld::new(0x0b, 5);
    pub const WQE_INLINE_MODE: Fld = Fld::new(0x12, 2);
    /// `MLX5_CAP_INLINE_MODE_L2`: the first 18 bytes must be inlined.
    pub const INLINE_MODE_L2: u32 = 0;
    /// `MLX5_CAP_INLINE_MODE_VPORT_CONTEXT`.
    pub const INLINE_MODE_VPORT_CONTEXT: u32 = 1;
    /// `MLX5_CAP_INLINE_MODE_NOT_REQUIRED`.
    pub const INLINE_MODE_NOT_REQUIRED: u32 = 2;
}

/// `init_hca_in`.
pub mod init_hca_in {
    /// Byte offset of `sw_owner_id[4]`.
    pub const SW_OWNER_ID: usize = 0x10;
    pub const LEN: usize = 0x20;
}

/// `teardown_hca_in` / `teardown_hca_out`.
pub mod teardown_hca {
    use super::Fld;
    pub const PROFILE: Fld = Fld::new(0x50, 0x10);
    pub const FORCE_STATE: Fld = Fld::new(0x7f, 1);
    /// `MLX5_TEARDOWN_HCA_IN_PROFILE_GRACEFUL_CLOSE`.
    pub const GRACEFUL_CLOSE: u16 = 0;
    /// `MLX5_TEARDOWN_HCA_IN_PROFILE_FORCE_CLOSE`.
    pub const FORCE_CLOSE: u16 = 1;
}

/// The 24-bit object number every `alloc_*_out`, `create_*_out` and
/// `dealloc_*_in`/`destroy_*_in` keeps at bit 0x48 (`uar`, `pd`,
/// `transport_domain`, `cqn`, `tisn`, `sqn`, `rqn`, `tirn`, `mkey_index`).
pub const OBJ_ID: Fld = Fld::new(0x48, 0x18);

/// `create_eq_in` / `create_eq_out` / `destroy_eq_in`.
pub mod create_eq {
    use super::Fld;
    /// Byte offset of `eq_context_entry`.
    pub const EQC: usize = 0x10;
    /// Byte offset of `event_bitmask[4]` (64-bit words).
    pub const EVENT_BITMASK: usize = 0x58;
    /// Byte offset of `pas[]`.
    pub const PAS: usize = 0x110;
    /// `eq_number` (out, and destroy in).
    pub const EQ_NUMBER: Fld = Fld::new(0x58, 8);
}

/// `eqc`.
pub mod eqc {
    use super::Fld;
    pub const STATUS: Fld = Fld::new(0x00, 4);
    pub const EC: Fld = Fld::new(0x0d, 1);
    pub const OI: Fld = Fld::new(0x0e, 1);
    pub const ST: Fld = Fld::new(0x14, 4);
    pub const PAGE_OFFSET: Fld = Fld::new(0x54, 6);
    pub const LOG_EQ_SIZE: Fld = Fld::new(0x63, 5);
    pub const UAR_PAGE: Fld = Fld::new(0x68, 0x18);
    pub const INTR: Fld = Fld::new(0xb4, 0x0c);
    pub const LOG_PAGE_SIZE: Fld = Fld::new(0xc3, 5);
    pub const CONSUMER_COUNTER: Fld = Fld::new(0x148, 0x18);
    pub const PRODUCER_COUNTER: Fld = Fld::new(0x168, 0x18);
}

/// `create_cq_in`.
pub mod create_cq {
    /// Byte offset of `cq_context`.
    pub const CQC: usize = 0x10;
    /// Byte offset of `pas[]`.
    pub const PAS: usize = 0x110;
}

/// `cqc`.
pub mod cqc {
    use super::{Fld, Fld64};
    pub const STATUS: Fld = Fld::new(0x00, 4);
    pub const CQE_SZ: Fld = Fld::new(0x08, 3);
    pub const CC: Fld = Fld::new(0x0b, 1);
    pub const OI: Fld = Fld::new(0x0e, 1);
    pub const CQ_PERIOD_MODE: Fld = Fld::new(0x0f, 2);
    pub const LOG_CQ_SIZE: Fld = Fld::new(0x63, 5);
    pub const UAR_PAGE: Fld = Fld::new(0x68, 0x18);
    pub const CQ_PERIOD: Fld = Fld::new(0x84, 0x0c);
    pub const CQ_MAX_COUNT: Fld = Fld::new(0x90, 0x10);
    pub const C_EQN: Fld = Fld::new(0xa0, 0x20);
    pub const LOG_PAGE_SIZE: Fld = Fld::new(0xc3, 5);
    pub const DBR_ADDR: Fld64 = Fld64::new(0x1c0);
    /// `CQE_STRIDE_64`.
    pub const CQE_SZ_64: u32 = 0;
}

/// `create_mkey_in`.
pub mod create_mkey {
    use super::Fld;
    /// Byte offset of `memory_key_mkey_entry`.
    pub const MKC: usize = 0x10;
    pub const TRANSLATIONS_OCTWORD_ACTUAL_SIZE: Fld = Fld::new(0x300, 0x20);
    pub const LEN: usize = 0x110;
}

/// `mkc`.
pub mod mkc {
    use super::{Fld, Fld64};
    pub const A: Fld = Fld::new(0x11, 1);
    pub const RW: Fld = Fld::new(0x12, 1);
    pub const RR: Fld = Fld::new(0x13, 1);
    pub const LW: Fld = Fld::new(0x14, 1);
    pub const LR: Fld = Fld::new(0x15, 1);
    pub const ACCESS_MODE_1_0: Fld = Fld::new(0x16, 2);
    pub const QPN: Fld = Fld::new(0x20, 0x18);
    pub const MKEY_7_0: Fld = Fld::new(0x38, 8);
    pub const LENGTH64: Fld = Fld::new(0x60, 1);
    pub const PD: Fld = Fld::new(0x68, 0x18);
    pub const START_ADDR: Fld64 = Fld64::new(0x80);
    pub const LEN: Fld64 = Fld64::new(0xc0);
    /// `MLX5_MKC_ACCESS_MODE_PA`.
    pub const ACCESS_MODE_PA: u32 = 0;
}

/// `create_tis_in` / `create_tir_in` / `create_sq_in` / `create_rq_in`:
/// the object context starts at byte 0x20.
pub const CTX: usize = 0x20;

/// `tisc`.
pub mod tisc {
    use super::Fld;
    pub const PRIO: Fld = Fld::new(0x0c, 4);
    pub const TRANSPORT_DOMAIN: Fld = Fld::new(0x128, 0x18);
    pub const PD: Fld = Fld::new(0x168, 0x18);
    pub const LEN: usize = 0xa0;
}

/// `sqc`.
pub mod sqc {
    use super::Fld;
    pub const FLUSH_IN_ERROR_EN: Fld = Fld::new(0x03, 1);
    pub const MIN_WQE_INLINE_MODE: Fld = Fld::new(0x05, 3);
    pub const STATE: Fld = Fld::new(0x08, 4);
    pub const TS_FORMAT: Fld = Fld::new(0x1a, 2);
    pub const CQN: Fld = Fld::new(0x48, 0x18);
    pub const TIS_LST_SZ: Fld = Fld::new(0x100, 0x10);
    pub const TIS_NUM_0: Fld = Fld::new(0x168, 0x18);
    /// Byte offset of the `wq`.
    pub const WQ: usize = 0x30;
    /// `MLX5_SQC_STATE_RST`.
    pub const STATE_RST: u32 = 0;
    /// `MLX5_SQC_STATE_RDY`.
    pub const STATE_RDY: u32 = 1;
    /// `MLX5_SQC_STATE_ERR`.
    pub const STATE_ERR: u32 = 3;
}

/// `rqc`.
pub mod rqc {
    use super::Fld;
    pub const SCATTER_FCS: Fld = Fld::new(0x02, 1);
    pub const VSD: Fld = Fld::new(0x03, 1);
    pub const MEM_RQ_TYPE: Fld = Fld::new(0x04, 4);
    pub const STATE: Fld = Fld::new(0x08, 4);
    pub const FLUSH_IN_ERROR_EN: Fld = Fld::new(0x0d, 1);
    pub const CQN: Fld = Fld::new(0x48, 0x18);
    pub const COUNTER_SET_ID: Fld = Fld::new(0x60, 8);
    /// Byte offset of the `wq`.
    pub const WQ: usize = 0x30;
    /// `MLX5_RQC_STATE_RST`.
    pub const STATE_RST: u32 = 0;
    /// `MLX5_RQC_STATE_RDY`.
    pub const STATE_RDY: u32 = 1;
    /// `MLX5_RQC_STATE_ERR`.
    pub const STATE_ERR: u32 = 3;
}

/// `wq` (inside `sqc`/`rqc`).
pub mod wq {
    use super::{Fld, Fld64};
    pub const WQ_TYPE: Fld = Fld::new(0x00, 4);
    pub const END_PADDING_MODE: Fld = Fld::new(0x05, 2);
    pub const PD: Fld = Fld::new(0x48, 0x18);
    pub const UAR_PAGE: Fld = Fld::new(0x68, 0x18);
    pub const DBR_ADDR: Fld64 = Fld64::new(0x80);
    pub const HW_COUNTER: Fld = Fld::new(0xc0, 0x20);
    pub const SW_COUNTER: Fld = Fld::new(0xe0, 0x20);
    pub const LOG_WQ_STRIDE: Fld = Fld::new(0x10c, 4);
    pub const LOG_WQ_PG_SZ: Fld = Fld::new(0x113, 5);
    pub const LOG_WQ_SZ: Fld = Fld::new(0x11b, 5);
    /// Byte offset of `pas[]`.
    pub const PAS: usize = 0xc0;
    /// `MLX5_WQ_TYPE_CYCLIC`.
    pub const TYPE_CYCLIC: u32 = 1;
    /// `MLX5_WQ_END_PAD_MODE_NONE`.
    pub const END_PAD_NONE: u32 = 0;
}

/// `modify_sq_in` / `modify_rq_in`.
pub mod modify_wq {
    use super::{Fld, Fld64};
    /// `sq_state` / `rq_state`: the state the object is in now.
    pub const CUR_STATE: Fld = Fld::new(0x40, 4);
    /// `sqn` / `rqn`.
    pub const NUMBER: Fld = Fld::new(0x48, 0x18);
    pub const MODIFY_BITMASK: Fld64 = Fld64::new(0x80);
    pub const LEN: usize = 0x110;
}

/// `tirc`.
pub mod tirc {
    use super::Fld;
    pub const DISP_TYPE: Fld = Fld::new(0x20, 4);
    pub const INLINE_RQN: Fld = Fld::new(0xe8, 0x18);
    pub const RX_HASH_SYMMETRIC: Fld = Fld::new(0x100, 1);
    pub const INDIRECT_TABLE: Fld = Fld::new(0x108, 0x18);
    pub const RX_HASH_FN: Fld = Fld::new(0x120, 4);
    pub const SELF_LB_BLOCK: Fld = Fld::new(0x126, 2);
    pub const TRANSPORT_DOMAIN: Fld = Fld::new(0x128, 0x18);
    /// `MLX5_TIRC_DISP_TYPE_DIRECT`.
    pub const DISP_TYPE_DIRECT: u32 = 0;
    /// `MLX5_TIRC_DISP_TYPE_INDIRECT`: through an RQT.
    pub const DISP_TYPE_INDIRECT: u32 = 1;
    /// Byte offset of `rx_hash_toeplitz_key[10]` (40 bytes).
    pub const RX_HASH_TOEPLITZ_KEY: usize = 0x28;
    /// Bytes of the Toeplitz key.
    pub const TOEPLITZ_KEY_LEN: usize = 40;
    /// `rx_hash_field_selector_outer.l3_prot_type`.
    pub const OUTER_L3_PROT_TYPE: Fld = Fld::new(0x280, 1);
    /// `rx_hash_field_selector_outer.l4_prot_type`.
    pub const OUTER_L4_PROT_TYPE: Fld = Fld::new(0x281, 1);
    /// `rx_hash_field_selector_outer.selected_fields`.
    pub const OUTER_SELECTED_FIELDS: Fld = Fld::new(0x282, 0x1e);
    /// `MLX5_RX_HASH_FN_NONE`.
    pub const RX_HASH_FN_NONE: u32 = 0;
    /// `MLX5_RX_HASH_FN_INVERTED_XOR8`.
    pub const RX_HASH_FN_INVERTED_XOR8: u32 = 1;
    /// `MLX5_RX_HASH_FN_TOEPLITZ`.
    pub const RX_HASH_FN_TOEPLITZ: u32 = 2;
    /// `MLX5_L3_PROT_TYPE_IPV4`.
    pub const L3_IPV4: u32 = 0;
    /// `MLX5_L3_PROT_TYPE_IPV6`.
    pub const L3_IPV6: u32 = 1;
    /// `MLX5_L4_PROT_TYPE_TCP`.
    pub const L4_TCP: u32 = 0;
    /// `MLX5_L4_PROT_TYPE_UDP`.
    pub const L4_UDP: u32 = 1;
    /// `MLX5_HASH_FIELD_SEL_SRC_IP`.
    pub const SEL_SRC_IP: u32 = 1 << 0;
    /// `MLX5_HASH_FIELD_SEL_DST_IP`.
    pub const SEL_DST_IP: u32 = 1 << 1;
    /// `MLX5_HASH_FIELD_SEL_L4_SPORT`.
    pub const SEL_L4_SPORT: u32 = 1 << 2;
    /// `MLX5_HASH_FIELD_SEL_L4_DPORT`.
    pub const SEL_L4_DPORT: u32 = 1 << 3;
}

/// Bytes of `create_{sq,rq,tir}_in` up to the `wq`'s `pas[]`.
pub const CREATE_WQ_LEN: usize = 0x110;
/// Bytes of `create_tis_in`.
pub const CREATE_TIS_LEN: usize = 0xc0;

/// `query_vport_state_in` / `query_vport_state_out`.
pub mod query_vport_state {
    use super::Fld;
    pub const OTHER_VPORT: Fld = Fld::new(0x40, 1);
    pub const VPORT_NUMBER: Fld = Fld::new(0x50, 0x10);
    pub const MAX_TX_SPEED: Fld = Fld::new(0x60, 0x10);
    pub const ADMIN_STATE: Fld = Fld::new(0x78, 4);
    pub const STATE: Fld = Fld::new(0x7c, 4);
    /// Bytes of the output.
    pub const OUT_LEN: usize = 0x14;
    /// `MLX5_VPORT_STATE_OP_MOD_VNIC_VPORT`.
    pub const OP_MOD_VNIC_VPORT: u16 = 0;
    /// `VPORT_STATE_UP`.
    pub const UP: u32 = 1;
}

/// `query_nic_vport_context_out` and `nic_vport_context`.
pub mod nic_vport_context {
    use super::Fld;
    /// Byte offset of `nic_vport_context` in the output.
    pub const CONTEXT: usize = 0x10;
    pub const MIN_WQE_INLINE_MODE: Fld = Fld::new(0x05, 3);
    pub const MTU: Fld = Fld::new(0x130, 0x10);
    pub const PERMANENT_ADDRESS_47_32: Fld = Fld::new(0x7b0, 0x10);
    pub const PERMANENT_ADDRESS_31_0: Fld = Fld::new(0x7c0, 0x20);
    /// Bytes of the output.
    pub const OUT_LEN: usize = 0x110;
}

/// `modify_nic_vport_context_in` (`mlx5_modify_nic_vport_mtu()`).
pub mod modify_nic_vport_context {
    use super::Fld;
    /// `field_select.mtu`.
    pub const FIELD_SELECT_MTU: Fld = Fld::new(0x79, 1);
    /// Byte offset of `nic_vport_context` in the input.
    pub const CONTEXT: usize = 0x100;
    /// Bytes of the input.
    pub const LEN: usize = 0x200;
}

/// `access_register_in` / `access_register_out` (`mlx5_access_reg()`).
pub mod access_register {
    use super::Fld;
    pub const REGISTER_ID: Fld = Fld::new(0x50, 0x10);
    pub const ARGUMENT: Fld = Fld::new(0x60, 0x20);
    /// Byte offset of `register_data` in both directions.
    pub const DATA: usize = 0x10;
    /// `op_mod = !write`: write the register.
    pub const OP_MOD_WRITE: u16 = 0;
    /// Read it.
    pub const OP_MOD_READ: u16 = 1;
}

/// Register ids (`MLX5_REG_*` in `driver.h`).
pub mod reg_id {
    pub const PMTU: u16 = 0x5003;
    pub const PAOS: u16 = 0x5006;
    pub const HOST_ENDIANNESS: u16 = 0x7004;
    pub const DTOR: u16 = 0xc00e;
}

/// `struct mlx5_reg_host_endianness` (`main.c`): `he`, then 15 reserved bytes.
pub mod host_endianness_reg {
    use super::Fld;
    pub const HE: Fld = Fld::new(0x00, 8);
    pub const LEN: usize = 16;
    /// `MLX5_SET_HOST_ENDIANNESS` on a little-endian host.
    pub const LITTLE: u32 = 0;
    /// On a big-endian host.
    pub const BIG: u32 = 0x80;
}

/// `dtor_reg`: each field a `default_timeout` dword (`to_multiplier[3]`
/// in the top bits, `to_value[0x14]` in the low ones), the same layout as
/// the initialization segment's timeouts. Offsets are cumulative (the
/// header's `reserved_at_1c0` name is stale: `reset_unload_to` ends there).
pub mod dtor_reg {
    use super::Fld;
    pub const PCIE_TOGGLE_TO: Fld = Fld::new(0x20, 0x20);
    pub const HEALTH_POLL_TO: Fld = Fld::new(0xa0, 0x20);
    pub const FULL_CRDUMP_TO: Fld = Fld::new(0xc0, 0x20);
    pub const FW_RESET_TO: Fld = Fld::new(0xe0, 0x20);
    pub const FLUSH_ON_ERR_TO: Fld = Fld::new(0x100, 0x20);
    pub const PCI_SYNC_UPDATE_TO: Fld = Fld::new(0x120, 0x20);
    pub const TEAR_DOWN_TO: Fld = Fld::new(0x140, 0x20);
    pub const FSM_REACTIVATE_TO: Fld = Fld::new(0x160, 0x20);
    pub const RECLAIM_PAGES_TO: Fld = Fld::new(0x180, 0x20);
    pub const RECLAIM_VFS_PAGES_TO: Fld = Fld::new(0x1a0, 0x20);
    pub const RESET_UNLOAD_TO: Fld = Fld::new(0x1c0, 0x20);
    pub const LEN: usize = 0x40;
}

/// `paos_reg`: port administrative and operational status.
pub mod paos_reg {
    use super::Fld;
    pub const LOCAL_PORT: Fld = Fld::new(0x08, 8);
    pub const ADMIN_STATUS: Fld = Fld::new(0x14, 4);
    pub const OPER_STATUS: Fld = Fld::new(0x1c, 4);
    /// `ase`: admin state update enable.
    pub const ASE: Fld = Fld::new(0x20, 1);
    pub const LEN: usize = 16;
    /// `MLX5_PORT_UP`.
    pub const UP: u32 = 1;
    /// `MLX5_PORT_DOWN`.
    pub const DOWN: u32 = 2;
}

/// `pmtu_reg`: port MTU (hardware MTU: frame plus FCS).
pub mod pmtu_reg {
    use super::Fld;
    pub const LOCAL_PORT: Fld = Fld::new(0x08, 8);
    pub const MAX_MTU: Fld = Fld::new(0x20, 0x10);
    pub const ADMIN_MTU: Fld = Fld::new(0x40, 0x10);
    pub const OPER_MTU: Fld = Fld::new(0x60, 0x10);
    pub const LEN: usize = 16;
}

/// The header every flow-steering command shares (`create_flow_table_in`,
/// `destroy_flow_table_in`, `create_flow_group_in`, `set_fte_in`, ...).
pub mod flow_table {
    use super::Fld;
    pub const TABLE_TYPE: Fld = Fld::new(0x80, 8);
    /// `table_id` of every input but CREATE_FLOW_TABLE's.
    pub const TABLE_ID: Fld = Fld::new(0xa8, 0x18);
    /// `MLX5_FLOW_TABLE_TYPE_NIC_RX`.
    pub const NIC_RX: u32 = 0;
}

/// `create_flow_table_in` / `create_flow_table_out` and `flow_table_context`.
pub mod create_flow_table {
    use super::Fld;
    /// Byte offset of `flow_table_context`.
    pub const CONTEXT: usize = 0x18;
    pub const TABLE_MISS_ACTION: Fld = Fld::new(0x04, 4);
    pub const LEVEL: Fld = Fld::new(0x08, 8);
    pub const LOG_SIZE: Fld = Fld::new(0x18, 8);
    pub const TABLE_MISS_ID: Fld = Fld::new(0x28, 0x18);
    /// Output: `table_id`.
    pub const OUT_TABLE_ID: Fld = Fld::new(0x48, 0x18);
    /// Bytes of the input.
    pub const LEN: usize = 0x40;
    /// `MLX5_FLOW_TABLE_MISS_ACTION_DEF`.
    pub const MISS_ACTION_DEF: u32 = 0;
}

/// `destroy_flow_table_in`, `set_flow_table_root_in`, `destroy_flow_group_in`,
/// `delete_fte_in`: 64 bytes each.
pub const FLOW_CMD_LEN: usize = 0x40;

/// `set_flow_table_root_in`.
pub mod set_flow_table_root {
    /// `op_mod` 1: disconnect the root (Linux `mlx5_cmd_update_root_ft(.., disconnect)`).
    pub const OP_MOD_DISCONNECT: u16 = 1;
}

/// `create_flow_group_in` / `create_flow_group_out` / `destroy_flow_group_in`.
pub mod flow_group {
    use super::Fld;
    pub const START_FLOW_INDEX: Fld = Fld::new(0xe0, 0x20);
    pub const END_FLOW_INDEX: Fld = Fld::new(0x120, 0x20);
    pub const MATCH_CRITERIA_ENABLE: Fld = Fld::new(0x1f8, 8);
    /// Byte offset of `match_criteria` (an `fte_match_param`).
    pub const MATCH_CRITERIA: usize = 0x40;
    /// Bytes of `create_flow_group_in`.
    pub const LEN: usize = 0x400;
    /// Output: `group_id`.
    pub const OUT_GROUP_ID: Fld = Fld::new(0x48, 0x18);
    /// `destroy_flow_group_in.group_id`.
    pub const GROUP_ID: Fld = Fld::new(0xc0, 0x20);
    /// `MLX5_MATCH_OUTER_HEADERS`.
    pub const MATCH_OUTER_HEADERS: u32 = 1 << 0;
}

/// `set_fte_in` / `delete_fte_in`.
pub mod fte {
    use super::Fld;
    pub const FLOW_INDEX: Fld = Fld::new(0x100, 0x20);
    /// Byte offset of `flow_context` in `set_fte_in`.
    pub const FLOW_CONTEXT: usize = 0x40;
    /// Bytes of `set_fte_in` before the destination list.
    pub const LEN: usize = 0x340;
}

/// `flow_context` (relative to itself).
pub mod flow_context {
    use super::Fld;
    pub const GROUP_ID: Fld = Fld::new(0x20, 0x20);
    pub const FLOW_TAG: Fld = Fld::new(0x48, 0x18);
    pub const ACTION: Fld = Fld::new(0x70, 0x10);
    pub const DESTINATION_LIST_SIZE: Fld = Fld::new(0x88, 0x18);
    /// Byte offset of `match_value` (an `fte_match_param`).
    pub const MATCH_VALUE: usize = 0x40;
    /// Byte offset of `destination[]`.
    pub const DESTINATION: usize = 0x300;
    /// `MLX5_FLOW_CONTEXT_ACTION_FWD_DEST`.
    pub const ACTION_FWD_DEST: u32 = 0x4;
}

/// `dest_format_struct`: one 8-byte destination.
pub mod dest_format {
    use super::Fld;
    pub const DESTINATION_TYPE: Fld = Fld::new(0x00, 8);
    pub const DESTINATION_ID: Fld = Fld::new(0x08, 0x18);
    pub const LEN: usize = 8;
    /// `MLX5_IFC_FLOW_DESTINATION_TYPE_FLOW_TABLE`.
    pub const TYPE_FLOW_TABLE: u32 = 0x1;
    /// `MLX5_IFC_FLOW_DESTINATION_TYPE_TIR`.
    pub const TYPE_TIR: u32 = 0x2;
}

/// `fte_match_set_lyr_2_4` (`outer_headers` sits at byte 0 of an
/// `fte_match_param`, which is 0x200 bytes).
pub mod match_lyr_2_4 {
    use super::Fld;
    pub const SMAC_47_16: Fld = Fld::new(0x00, 0x20);
    pub const SMAC_15_0: Fld = Fld::new(0x20, 0x10);
    pub const ETHERTYPE: Fld = Fld::new(0x30, 0x10);
    pub const DMAC_47_16: Fld = Fld::new(0x40, 0x20);
    pub const DMAC_15_0: Fld = Fld::new(0x60, 0x10);
    pub const FIRST_VID: Fld = Fld::new(0x74, 0x0c);
    pub const IP_PROTOCOL: Fld = Fld::new(0x80, 8);
    pub const CVLAN_TAG: Fld = Fld::new(0x90, 1);
    pub const IP_VERSION: Fld = Fld::new(0x93, 4);
    pub const TCP_SPORT: Fld = Fld::new(0xa0, 0x10);
    pub const TCP_DPORT: Fld = Fld::new(0xb0, 0x10);
    pub const UDP_SPORT: Fld = Fld::new(0xe0, 0x10);
    pub const UDP_DPORT: Fld = Fld::new(0xf0, 0x10);
    /// Bytes of `fte_match_param`.
    pub const PARAM_LEN: usize = 0x200;
}

/// `create_rqt_in` and `rqtc` (the context at `CTX`).
pub mod rqtc {
    use super::Fld;
    pub const RQT_MAX_SIZE: Fld = Fld::new(0xb0, 0x10);
    pub const RQT_ACTUAL_SIZE: Fld = Fld::new(0xd0, 0x10);
    /// Byte offset of `rq_num[]` in the context (each a dword, the RQ
    /// number in its low 24 bits).
    pub const RQ_NUM: usize = 0xf0;
    /// `rq_num` within its dword.
    pub const RQ_NUM_FLD: Fld = Fld::new(0x08, 0x18);
}
