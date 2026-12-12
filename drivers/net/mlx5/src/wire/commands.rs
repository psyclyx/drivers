//! The firmware commands this driver issues, each a plain value that
//! encodes its input and decodes its output over any [`Prm`] container
//! (Linux builds the same structures with `MLX5_SET` into a `u32 in[]`
//! and reads them with `MLX5_GET`; the callers are cited per command).
//!
//! The command channel writes the common header (`opcode`, `op_mod`)
//! and checks the common output header (`status`, `syndrome`) itself;
//! a command only encodes its own fields and decodes its own result.

use hw::BusAddr;

use super::ifc::{
    self, OBJ_ID, cqc, create_cq, create_eq, eqc, hca_cap, manage_pages, mbox_in, mbox_out, mkc,
    modify_wq, nic_vport_context, opcode, query_issi_out, query_pages, query_vport_state, rqc, sqc,
    teardown_hca, tirc, tisc, wq,
};
use super::prm::{Prm, set_u64_at};
use crate::regs::ADAPTER_PAGE_SIZE;

/// A firmware command.
pub trait Command {
    /// `MLX5_CMD_OP_*`.
    const OPCODE: u16;
    /// Whether the input's data already sits in the mailbox (SET_HCA_CAP
    /// sends back the capability QUERY_HCA_CAP returned); the channel then
    /// does not clear it.
    const PRESERVES_INPUT: bool = false;
    /// What the command returns.
    type Output;
    /// `op_mod`.
    fn op_mod(&self) -> u16 {
        0
    }
    /// Bytes of input, header included.
    fn in_len(&self) -> usize {
        mbox_in::LEN
    }
    /// Bytes of output, header included.
    fn out_len(&self) -> usize {
        mbox_out::LEN
    }
    /// Write the command's own fields into a zeroed input (the header is
    /// written by the channel).
    fn encode<P: Prm + ?Sized>(&self, inbox: &mut P) {
        let _ = inbox;
    }
    /// Read the result out of an output whose status is OK.
    fn decode<P: Prm + ?Sized>(&self, outbox: &P) -> Self::Output;
}

/// Write the common input header.
pub fn write_header<P: Prm + ?Sized>(inbox: &mut P, opcode: u16, op_mod: u16) {
    mbox_in::OPCODE.set(inbox, u32::from(opcode));
    mbox_in::OP_MOD.set(inbox, u32::from(op_mod));
}

/// The common output header: `(status, syndrome)`.
pub fn read_status<P: Prm + ?Sized>(outbox: &P) -> (u8, u32) {
    (
        mbox_out::STATUS.get(outbox) as u8,
        mbox_out::SYNDROME.get(outbox),
    )
}

/// The physical pages of a contiguous buffer, as a `pas[]` array:
/// `base + i * 4096` for `i < pages` (`mlx5_fill_page_frag_array()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pas {
    /// Bus address of the first page (4 KiB aligned).
    pub base: BusAddr,
    /// Number of 4 KiB pages.
    pub pages: u32,
}

impl Pas {
    /// The pages covering `bytes` bytes from `base`.
    #[must_use]
    pub const fn covering(base: BusAddr, bytes: usize) -> Self {
        Self {
            base,
            pages: bytes.div_ceil(ADAPTER_PAGE_SIZE) as u32,
        }
    }
    /// Bytes of the `pas[]` array.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.pages as usize * 8
    }
    /// No pages.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.pages == 0
    }
    /// Write the array at byte `at`.
    pub fn write<P: Prm + ?Sized>(&self, p: &mut P, at: usize) {
        for i in 0..self.pages as usize {
            set_u64_at(p, at, i, self.base.0 + (i * ADAPTER_PAGE_SIZE) as u64);
        }
    }
}

macro_rules! id_command {
    ($(#[$m:meta])* $Name:ident, $op:ident) => {
        $(#[$m])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub struct $Name(pub u32);
        impl Command for $Name {
            const OPCODE: u16 = opcode::$op;
            type Output = ();
            fn encode<P: Prm + ?Sized>(&self, inbox: &mut P) {
                OBJ_ID.set(inbox, self.0);
            }
            fn decode<P: Prm + ?Sized>(&self, _: &P) {}
        }
    };
}

macro_rules! alloc_command {
    ($(#[$m:meta])* $Name:ident, $op:ident) => {
        $(#[$m])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
        pub struct $Name;
        impl Command for $Name {
            const OPCODE: u16 = opcode::$op;
            type Output = u32;
            fn decode<P: Prm + ?Sized>(&self, outbox: &P) -> u32 {
                OBJ_ID.get(outbox)
            }
        }
    };
}

/// ENABLE_HCA (`mlx5_core_enable_hca()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EnableHca {
    /// `function_id` (0: this function).
    pub function_id: u16,
    /// `embedded_cpu_function`.
    pub embedded_cpu: bool,
}

impl Command for EnableHca {
    const OPCODE: u16 = opcode::ENABLE_HCA;
    type Output = ();
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        ifc::enable_hca_in::FUNCTION_ID.set(p, u32::from(self.function_id));
        ifc::enable_hca_in::EMBEDDED_CPU_FUNCTION.set(p, u32::from(self.embedded_cpu));
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// DISABLE_HCA (`mlx5_core_disable_hca()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DisableHca {
    /// `function_id`.
    pub function_id: u16,
    /// `embedded_cpu_function`.
    pub embedded_cpu: bool,
}

impl Command for DisableHca {
    const OPCODE: u16 = opcode::DISABLE_HCA;
    type Output = ();
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        ifc::enable_hca_in::FUNCTION_ID.set(p, u32::from(self.function_id));
        ifc::enable_hca_in::EMBEDDED_CPU_FUNCTION.set(p, u32::from(self.embedded_cpu));
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// What QUERY_ISSI reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Issi {
    /// `current_issi`.
    pub current: u16,
    /// `supported_issi_dw0`: bit `n` set when ISSI `n` is supported.
    pub supported: u32,
}

/// QUERY_ISSI (`mlx5_core_set_issi()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct QueryIssi;

impl Command for QueryIssi {
    const OPCODE: u16 = opcode::QUERY_ISSI;
    type Output = Issi;
    fn out_len(&self) -> usize {
        query_issi_out::LEN
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> Issi {
        Issi {
            current: query_issi_out::CURRENT_ISSI.get(p) as u16,
            supported: query_issi_out::SUPPORTED_ISSI_DW0.get(p),
        }
    }
}

/// SET_ISSI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetIssi(pub u16);

impl Command for SetIssi {
    const OPCODE: u16 = opcode::SET_ISSI;
    type Output = ();
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        ifc::set_issi_in::CURRENT_ISSI.set(p, u32::from(self.0));
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// Which pages QUERY_PAGES asks about.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PageKind {
    /// Before INIT_HCA's capabilities are set (`boot = 1`).
    Boot,
    /// Before INIT_HCA (`boot = 0`).
    Init,
    /// At run time.
    Regular,
}

/// What QUERY_PAGES reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PagesNeeded {
    /// `function_id` the pages are for.
    pub function_id: u16,
    /// `num_pages`: positive asks the host for pages, negative offers
    /// pages back.
    pub npages: i32,
}

/// QUERY_PAGES (`mlx5_cmd_query_pages()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueryPages {
    /// Which pages.
    pub kind: PageKind,
    /// `embedded_cpu_function`.
    pub embedded_cpu: bool,
}

impl Command for QueryPages {
    const OPCODE: u16 = opcode::QUERY_PAGES;
    type Output = PagesNeeded;
    fn op_mod(&self) -> u16 {
        match self.kind {
            PageKind::Boot => query_pages::OP_MOD_BOOT,
            PageKind::Init => query_pages::OP_MOD_INIT,
            PageKind::Regular => query_pages::OP_MOD_REGULAR,
        }
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        query_pages::EMBEDDED_CPU_FUNCTION.set(p, u32::from(self.embedded_cpu));
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> PagesNeeded {
        PagesNeeded {
            function_id: query_pages::FUNCTION_ID.get(p) as u16,
            npages: query_pages::NUM_PAGES.get(p).cast_signed(),
        }
    }
}

/// What MANAGE_PAGES does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PageOp {
    /// `MLX5_PAGES_CANT_GIVE`: the host has no pages for a request.
    CantGive,
    /// `MLX5_PAGES_GIVE`: the input carries `entries` page addresses.
    Give,
    /// `MLX5_PAGES_TAKE`: the output carries up to `entries` returned pages.
    Take,
}

/// MANAGE_PAGES (`give_pages()`, `reclaim_pages()`, `page_notify_fail()`).
/// The page addresses (`pas[]`) are written and read by the caller at
/// [`manage_pages::PAS`]; this value is the header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ManagePages {
    /// Give, take or refuse.
    pub op: PageOp,
    /// `function_id`.
    pub function_id: u16,
    /// `embedded_cpu_function`.
    pub embedded_cpu: bool,
    /// `input_num_entries`: pages given, or the most pages to take back.
    pub entries: u32,
}

impl Command for ManagePages {
    const OPCODE: u16 = opcode::MANAGE_PAGES;
    type Output = u32;
    fn op_mod(&self) -> u16 {
        match self.op {
            PageOp::CantGive => manage_pages::OP_MOD_CANT_GIVE,
            PageOp::Give => manage_pages::OP_MOD_GIVE,
            PageOp::Take => manage_pages::OP_MOD_TAKE,
        }
    }
    fn in_len(&self) -> usize {
        match self.op {
            PageOp::Give => manage_pages::PAS + 8 * self.entries as usize,
            _ => manage_pages::PAS,
        }
    }
    fn out_len(&self) -> usize {
        match self.op {
            PageOp::Take => manage_pages::PAS + 8 * self.entries as usize,
            _ => manage_pages::PAS,
        }
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        manage_pages::FUNCTION_ID.set(p, u32::from(self.function_id));
        manage_pages::EMBEDDED_CPU_FUNCTION.set(p, u32::from(self.embedded_cpu));
        if self.op != PageOp::CantGive {
            manage_pages::INPUT_NUM_ENTRIES.set(p, self.entries);
        }
    }
    /// `output_num_entries` (pages returned by a take).
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> u32 {
        manage_pages::OUTPUT_NUM_ENTRIES.get(p)
    }
}

/// Which capability value QUERY_HCA_CAP returns.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CapMode {
    /// What the device can do (`HCA_CAP_OPMOD_GET_MAX`).
    Max,
    /// What is configured (`HCA_CAP_OPMOD_GET_CUR`).
    Cur,
}

const fn cap_op_mod(cap: u16, mode: CapMode) -> u16 {
    (cap << 1)
        | match mode {
            CapMode::Max => hca_cap::GET_MAX,
            CapMode::Cur => hca_cap::GET_CUR,
        }
}

/// QUERY_HCA_CAP of the general capabilities (`mlx5_core_get_caps_mode()`
/// with `MLX5_CAP_GENERAL`). The whole capability stays in the output
/// mailbox, where SET_HCA_CAP sends it back from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueryGeneralCaps(pub CapMode);

impl Command for QueryGeneralCaps {
    const OPCODE: u16 = opcode::QUERY_HCA_CAP;
    type Output = super::caps::HcaCaps;
    fn op_mod(&self) -> u16 {
        cap_op_mod(hca_cap::GENERAL, self.0)
    }
    fn out_len(&self) -> usize {
        hca_cap::LEN
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> super::caps::HcaCaps {
        super::caps::HcaCaps::read(p)
    }
}

/// QUERY_HCA_CAP of the Ethernet offload capabilities
/// (`MLX5_CAP_ETHERNET_OFFLOADS`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueryEthCaps(pub CapMode);

impl Command for QueryEthCaps {
    const OPCODE: u16 = opcode::QUERY_HCA_CAP;
    type Output = super::caps::EthCaps;
    fn op_mod(&self) -> u16 {
        cap_op_mod(hca_cap::ETHERNET_OFFLOADS, self.0)
    }
    fn out_len(&self) -> usize {
        hca_cap::LEN
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> super::caps::EthCaps {
        super::caps::EthCaps::read(p)
    }
}

/// SET_HCA_CAP (`set_caps()`): the capability must already sit in the
/// input mailbox at [`hca_cap::CAPABILITY`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetHcaCap {
    /// `MLX5_SET_HCA_CAP_OP_MOD_*` type (`op_mod = cap << 1`).
    pub cap: u16,
}

impl Command for SetHcaCap {
    const OPCODE: u16 = opcode::SET_HCA_CAP;
    const PRESERVES_INPUT: bool = true;
    type Output = ();
    fn op_mod(&self) -> u16 {
        self.cap << 1
    }
    fn in_len(&self) -> usize {
        hca_cap::LEN
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// INIT_HCA (`mlx5_cmd_init_hca()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct InitHca {
    /// `sw_owner_id[4]`, written only when the capability says so.
    pub sw_owner_id: Option<[u32; 4]>,
}

impl Command for InitHca {
    const OPCODE: u16 = opcode::INIT_HCA;
    type Output = ();
    fn in_len(&self) -> usize {
        ifc::init_hca_in::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        if let Some(id) = self.sw_owner_id {
            for (i, w) in id.iter().enumerate() {
                p.set_dword(ifc::init_hca_in::SW_OWNER_ID / 4 + i, *w);
            }
        }
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// TEARDOWN_HCA (`mlx5_cmd_teardown_hca()`, `mlx5_cmd_force_teardown_hca()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TeardownHca {
    /// `profile`: [`teardown_hca::GRACEFUL_CLOSE`] or [`teardown_hca::FORCE_CLOSE`].
    pub profile: u16,
}

impl Command for TeardownHca {
    const OPCODE: u16 = opcode::TEARDOWN_HCA;
    /// `force_state`: set when a forced teardown failed.
    type Output = bool;
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        teardown_hca::PROFILE.set(p, u32::from(self.profile));
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> bool {
        teardown_hca::FORCE_STATE.get(p) != 0
    }
}

alloc_command!(
    /// ALLOC_UAR (`mlx5_cmd_alloc_uar()`): the UAR page index.
    AllocUar,
    ALLOC_UAR
);
id_command!(
    /// DEALLOC_UAR.
    DeallocUar,
    DEALLOC_UAR
);
alloc_command!(
    /// ALLOC_PD (`mlx5_core_alloc_pd()`).
    AllocPd,
    ALLOC_PD
);
id_command!(
    /// DEALLOC_PD.
    DeallocPd,
    DEALLOC_PD
);
alloc_command!(
    /// ALLOC_TRANSPORT_DOMAIN (`mlx5_core_alloc_transport_domain()`).
    AllocTransportDomain,
    ALLOC_TRANSPORT_DOMAIN
);
id_command!(
    /// DEALLOC_TRANSPORT_DOMAIN.
    DeallocTransportDomain,
    DEALLOC_TRANSPORT_DOMAIN
);
id_command!(
    /// DESTROY_MKEY (by index).
    DestroyMkey,
    DESTROY_MKEY
);
id_command!(
    /// DESTROY_CQ.
    DestroyCq,
    DESTROY_CQ
);
id_command!(
    /// DESTROY_TIS.
    DestroyTis,
    DESTROY_TIS
);
id_command!(
    /// DESTROY_SQ.
    DestroySq,
    DESTROY_SQ
);
id_command!(
    /// DESTROY_RQ.
    DestroyRq,
    DESTROY_RQ
);
id_command!(
    /// DESTROY_TIR.
    DestroyTir,
    DESTROY_TIR
);

/// CREATE_MKEY of a physical-address key covering all memory, local read
/// and write (`mlx5e_create_mkey()`): what data segments name as `lkey`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreateMkeyPa {
    /// Protection domain.
    pub pd: u32,
}

impl Command for CreateMkeyPa {
    const OPCODE: u16 = opcode::CREATE_MKEY;
    /// `mkey_index`; the key is `index << 8` (`mlx5_idx_to_mkey()`).
    type Output = u32;
    fn in_len(&self) -> usize {
        ifc::create_mkey::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        let at = ifc::create_mkey::MKC;
        mkc::ACCESS_MODE_1_0.at(at).set(p, mkc::ACCESS_MODE_PA);
        mkc::LW.at(at).set(p, 1);
        mkc::LR.at(at).set(p, 1);
        mkc::LENGTH64.at(at).set(p, 1);
        mkc::PD.at(at).set(p, self.pd);
        mkc::QPN.at(at).set(p, 0xff_ffff);
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> u32 {
        OBJ_ID.get(p)
    }
}

/// CREATE_EQ (`create_map_eq()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreateEq {
    /// `log_eq_size`.
    pub log_size: u8,
    /// `uar_page`.
    pub uar_page: u32,
    /// `intr`: the MSI-X vector.
    pub intr: u16,
    /// `event_bitmask[4]`: bit `n` of word `n / 64` subscribes event type `n`.
    pub mask: [u64; 4],
    /// The EQ's pages.
    pub pas: Pas,
}

impl Command for CreateEq {
    const OPCODE: u16 = opcode::CREATE_EQ;
    /// `eq_number`.
    type Output = u8;
    fn in_len(&self) -> usize {
        create_eq::PAS + self.pas.len()
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        let at = create_eq::EQC;
        for (i, m) in self.mask.iter().enumerate() {
            set_u64_at(p, create_eq::EVENT_BITMASK, i, *m);
        }
        eqc::LOG_EQ_SIZE.at(at).set(p, u32::from(self.log_size));
        eqc::UAR_PAGE.at(at).set(p, self.uar_page);
        eqc::INTR.at(at).set(p, u32::from(self.intr));
        eqc::LOG_PAGE_SIZE.at(at).set(p, 0);
        self.pas.write(p, create_eq::PAS);
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> u8 {
        create_eq::EQ_NUMBER.get(p) as u8
    }
}

/// DESTROY_EQ (`mlx5_cmd_destroy_eq()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DestroyEq(pub u8);

impl Command for DestroyEq {
    const OPCODE: u16 = opcode::DESTROY_EQ;
    type Output = ();
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        create_eq::EQ_NUMBER.set(p, u32::from(self.0));
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// CREATE_CQ (`mlx5e_create_cq()`, `mlx5_core_create_cq()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreateCq {
    /// `log_cq_size`.
    pub log_size: u8,
    /// `uar_page`.
    pub uar_page: u32,
    /// `c_eqn_or_apu_element`: the EQ completions are reported to.
    pub eqn: u8,
    /// `dbr_addr`: the doorbell record.
    pub dbr: BusAddr,
    /// The CQ's pages.
    pub pas: Pas,
}

impl Command for CreateCq {
    const OPCODE: u16 = opcode::CREATE_CQ;
    /// `cqn`.
    type Output = u32;
    fn in_len(&self) -> usize {
        create_cq::PAS + self.pas.len()
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        let at = create_cq::CQC;
        cqc::CQE_SZ.at(at).set(p, cqc::CQE_SZ_64);
        cqc::LOG_CQ_SIZE.at(at).set(p, u32::from(self.log_size));
        cqc::UAR_PAGE.at(at).set(p, self.uar_page);
        cqc::C_EQN.at(at).set(p, u32::from(self.eqn));
        cqc::LOG_PAGE_SIZE.at(at).set(p, 0);
        cqc::DBR_ADDR.at(at).set(p, self.dbr.0);
        self.pas.write(p, create_cq::PAS);
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> u32 {
        OBJ_ID.get(p)
    }
}

/// CREATE_TIS (`mlx5e_create_tis()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreateTis {
    /// `prio` (traffic class).
    pub prio: u8,
    /// `transport_domain`.
    pub transport_domain: u32,
}

impl Command for CreateTis {
    const OPCODE: u16 = opcode::CREATE_TIS;
    /// `tisn`.
    type Output = u32;
    fn in_len(&self) -> usize {
        ifc::CREATE_TIS_LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        tisc::PRIO.at(ifc::CTX).set(p, u32::from(self.prio) << 1);
        tisc::TRANSPORT_DOMAIN
            .at(ifc::CTX)
            .set(p, self.transport_domain);
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> u32 {
        OBJ_ID.get(p)
    }
}

/// The `wq` part of an SQ or RQ context.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WqParams {
    /// `pd`.
    pub pd: u32,
    /// `uar_page` (SQ only; zero for an RQ).
    pub uar_page: u32,
    /// `log_wq_sz`: entries.
    pub log_size: u8,
    /// `log_wq_stride`: bytes per entry.
    pub log_stride: u8,
    /// `dbr_addr`.
    pub dbr: BusAddr,
    /// The ring's pages.
    pub pas: Pas,
}

impl WqParams {
    fn write<P: Prm + ?Sized>(&self, p: &mut P, at: usize) {
        wq::WQ_TYPE.at(at).set(p, wq::TYPE_CYCLIC);
        wq::END_PADDING_MODE.at(at).set(p, wq::END_PAD_NONE);
        wq::PD.at(at).set(p, self.pd);
        wq::UAR_PAGE.at(at).set(p, self.uar_page);
        wq::DBR_ADDR.at(at).set(p, self.dbr.0);
        wq::LOG_WQ_STRIDE.at(at).set(p, u32::from(self.log_stride));
        wq::LOG_WQ_PG_SZ.at(at).set(p, 0);
        wq::LOG_WQ_SZ.at(at).set(p, u32::from(self.log_size));
        self.pas.write(p, at + wq::PAS);
    }
}

/// CREATE_SQ in state RST (`mlx5e_create_sq()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreateSq {
    /// `cqn`: the CQ send completions go to.
    pub cqn: u32,
    /// `tis_num_0`.
    pub tisn: u32,
    /// `min_wqe_inline_mode`, written when the device takes it from the
    /// vport context.
    pub min_inline_mode: Option<u8>,
    /// The work queue.
    pub wq: WqParams,
}

impl Command for CreateSq {
    const OPCODE: u16 = opcode::CREATE_SQ;
    /// `sqn`.
    type Output = u32;
    fn in_len(&self) -> usize {
        ifc::CREATE_WQ_LEN + self.wq.pas.len()
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        let at = ifc::CTX;
        sqc::TIS_LST_SZ.at(at).set(p, 1);
        sqc::TIS_NUM_0.at(at).set(p, self.tisn);
        sqc::CQN.at(at).set(p, self.cqn);
        if let Some(m) = self.min_inline_mode {
            sqc::MIN_WQE_INLINE_MODE.at(at).set(p, u32::from(m));
        }
        sqc::STATE.at(at).set(p, sqc::STATE_RST);
        sqc::FLUSH_IN_ERROR_EN.at(at).set(p, 1);
        self.wq.write(p, at + sqc::WQ);
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> u32 {
        OBJ_ID.get(p)
    }
}

/// MODIFY_SQ: a state transition (`mlx5e_modify_sq()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModifySq {
    /// `sqn`.
    pub sqn: u32,
    /// `sq_state`: the state it is in.
    pub from: u32,
    /// `sqc.state`: the state to enter.
    pub to: u32,
}

impl Command for ModifySq {
    const OPCODE: u16 = opcode::MODIFY_SQ;
    type Output = ();
    fn in_len(&self) -> usize {
        modify_wq::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        modify_wq::CUR_STATE.set(p, self.from);
        modify_wq::NUMBER.set(p, self.sqn);
        sqc::STATE.at(ifc::CTX).set(p, self.to);
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// CREATE_RQ in state RST (`mlx5e_create_rq()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreateRq {
    /// `cqn`.
    pub cqn: u32,
    /// `vsd`: do not strip VLAN tags.
    pub vlan_strip_disable: bool,
    /// `scatter_fcs`.
    pub scatter_fcs: bool,
    /// The work queue.
    pub wq: WqParams,
}

impl Command for CreateRq {
    const OPCODE: u16 = opcode::CREATE_RQ;
    /// `rqn`.
    type Output = u32;
    fn in_len(&self) -> usize {
        ifc::CREATE_WQ_LEN + self.wq.pas.len()
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        let at = ifc::CTX;
        rqc::VSD.at(at).set(p, u32::from(self.vlan_strip_disable));
        rqc::SCATTER_FCS.at(at).set(p, u32::from(self.scatter_fcs));
        rqc::STATE.at(at).set(p, rqc::STATE_RST);
        rqc::CQN.at(at).set(p, self.cqn);
        self.wq.write(p, at + rqc::WQ);
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> u32 {
        OBJ_ID.get(p)
    }
}

/// MODIFY_RQ: a state transition (`mlx5e_modify_rq_state()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModifyRq {
    /// `rqn`.
    pub rqn: u32,
    /// `rq_state`.
    pub from: u32,
    /// `rqc.state`.
    pub to: u32,
}

impl Command for ModifyRq {
    const OPCODE: u16 = opcode::MODIFY_RQ;
    type Output = ();
    fn in_len(&self) -> usize {
        modify_wq::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        modify_wq::CUR_STATE.set(p, self.from);
        modify_wq::NUMBER.set(p, self.rqn);
        rqc::STATE.at(ifc::CTX).set(p, self.to);
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// CREATE_TIR dispatching directly to one RQ (`mlx5e_create_direct_tirs()`
/// with `MLX5_TIRC_DISP_TYPE_DIRECT`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreateTir {
    /// `inline_rqn`.
    pub rqn: u32,
    /// `transport_domain`.
    pub transport_domain: u32,
}

impl Command for CreateTir {
    const OPCODE: u16 = opcode::CREATE_TIR;
    /// `tirn`.
    type Output = u32;
    fn in_len(&self) -> usize {
        ifc::CREATE_WQ_LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        let at = ifc::CTX;
        tirc::DISP_TYPE.at(at).set(p, tirc::DISP_TYPE_DIRECT);
        tirc::INLINE_RQN.at(at).set(p, self.rqn);
        tirc::TRANSPORT_DOMAIN.at(at).set(p, self.transport_domain);
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> u32 {
        OBJ_ID.get(p)
    }
}

/// What QUERY_VPORT_STATE reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VportState {
    /// `admin_state`.
    pub admin: u8,
    /// `state`: [`query_vport_state::UP`] when the link is up.
    pub oper: u8,
    /// `max_tx_speed`.
    pub max_tx_speed: u16,
}

impl VportState {
    /// Is the vport's link up (`mlx5e_port_state_up` in `en_main.c`)?
    #[must_use]
    pub const fn is_up(&self) -> bool {
        self.oper as u32 == query_vport_state::UP
    }
}

/// QUERY_VPORT_STATE of this function's own vport (`mlx5_query_vport_state()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct QueryVportState;

impl Command for QueryVportState {
    const OPCODE: u16 = opcode::QUERY_VPORT_STATE;
    type Output = VportState;
    fn op_mod(&self) -> u16 {
        query_vport_state::OP_MOD_VNIC_VPORT
    }
    fn out_len(&self) -> usize {
        query_vport_state::OUT_LEN
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> VportState {
        VportState {
            admin: query_vport_state::ADMIN_STATE.get(p) as u8,
            oper: query_vport_state::STATE.get(p) as u8,
            max_tx_speed: query_vport_state::MAX_TX_SPEED.get(p) as u16,
        }
    }
}

/// What QUERY_NIC_VPORT_CONTEXT reports (the fields this driver reads).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NicVport {
    /// `mtu`.
    pub mtu: u16,
    /// `permanent_address`.
    pub mac: eth::addr::MacAddr,
    /// `min_wqe_inline_mode`.
    pub min_inline_mode: u8,
}

/// QUERY_NIC_VPORT_CONTEXT of this function's own vport
/// (`mlx5_query_nic_vport_mac_address()`, `mlx5_query_nic_vport_min_inline()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct QueryNicVportContext;

impl Command for QueryNicVportContext {
    const OPCODE: u16 = opcode::QUERY_NIC_VPORT_CONTEXT;
    type Output = NicVport;
    fn out_len(&self) -> usize {
        nic_vport_context::OUT_LEN
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> NicVport {
        let at = nic_vport_context::CONTEXT;
        let hi = nic_vport_context::PERMANENT_ADDRESS_47_32.at(at).get(p);
        let lo = nic_vport_context::PERMANENT_ADDRESS_31_0.at(at).get(p);
        let mut mac = [0u8; 6];
        mac[..2].copy_from_slice(&(hi as u16).to_be_bytes());
        mac[2..].copy_from_slice(&lo.to_be_bytes());
        NicVport {
            mtu: nic_vport_context::MTU.at(at).get(p) as u16,
            mac: eth::addr::MacAddr(mac),
            min_inline_mode: nic_vport_context::MIN_WQE_INLINE_MODE.at(at).get(p) as u8,
        }
    }
}

/// MODIFY_NIC_VPORT_CONTEXT of the MTU alone (`mlx5_modify_nic_vport_mtu()`):
/// the hardware MTU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModifyNicVportMtu(pub u16);

impl Command for ModifyNicVportMtu {
    const OPCODE: u16 = opcode::MODIFY_NIC_VPORT_CONTEXT;
    type Output = ();
    fn in_len(&self) -> usize {
        ifc::modify_nic_vport_context::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        ifc::modify_nic_vport_context::FIELD_SELECT_MTU.set(p, 1);
        nic_vport_context::MTU
            .at(ifc::modify_nic_vport_context::CONTEXT)
            .set(p, u32::from(self.0));
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;
    use std::vec::Vec;

    fn encoded<C: Command>(c: &C) -> Vec<u8> {
        let mut b = vec![0u8; c.in_len()];
        write_header(b.as_mut_slice(), C::OPCODE, c.op_mod());
        c.encode(b.as_mut_slice());
        b
    }

    #[test]
    fn enable_hca_is_opcode_0x104() {
        let b = encoded(&EnableHca::default());
        assert_eq!(&b[..2], &[0x01, 0x04]);
        assert_eq!(b.len(), 16);
    }

    #[test]
    fn query_hca_cap_op_mod_is_type_then_mode() {
        let q = QueryEthCaps(CapMode::Cur);
        assert_eq!(q.op_mod(), 0b11);
        assert_eq!(q.out_len(), 0x1010);
    }

    #[test]
    fn manage_pages_sizes_follow_the_direction() {
        let give = ManagePages {
            op: PageOp::Give,
            function_id: 0,
            embedded_cpu: false,
            entries: 3,
        };
        assert_eq!((give.in_len(), give.out_len()), (0x10 + 24, 0x10));
        let take = ManagePages {
            op: PageOp::Take,
            ..give
        };
        assert_eq!((take.in_len(), take.out_len()), (0x10, 0x10 + 24));
        let b = encoded(&give);
        assert_eq!(b[7], 1); // op_mod GIVE
        assert_eq!(&b[12..16], &[0, 0, 0, 3]);
    }

    #[test]
    fn create_cq_places_the_context_and_pages() {
        let c = CreateCq {
            log_size: 10,
            uar_page: 9,
            eqn: 5,
            dbr: BusAddr(0x1234_5000),
            pas: Pas::covering(BusAddr(0x10_0000), 64 << 10),
        };
        let b = encoded(&c);
        assert_eq!(b.len(), 0x110 + 16 * 8);
        // cqc.log_cq_size at bit 0x63 of the context at byte 0x10
        assert_eq!(cqc::LOG_CQ_SIZE.at(0x10).get(b.as_slice()), 10);
        assert_eq!(cqc::C_EQN.at(0x10).get(b.as_slice()), 5);
        assert_eq!(cqc::DBR_ADDR.at(0x10).get(b.as_slice()), 0x1234_5000);
        assert_eq!(
            super::super::prm::get_u64_at(b.as_slice(), 0x110, 15),
            0x10_0000 + 15 * 4096
        );
    }

    #[test]
    fn create_sq_wq_sits_at_0x50() {
        let c = CreateSq {
            cqn: 3,
            tisn: 4,
            min_inline_mode: None,
            wq: WqParams {
                pd: 1,
                uar_page: 9,
                log_size: 6,
                log_stride: 6,
                dbr: BusAddr(0x9000),
                pas: Pas::covering(BusAddr(0x8000), 4096),
            },
        };
        let b = encoded(&c);
        assert_eq!(wq::LOG_WQ_SZ.at(0x50).get(b.as_slice()), 6);
        assert_eq!(wq::WQ_TYPE.at(0x50).get(b.as_slice()), wq::TYPE_CYCLIC);
        assert_eq!(sqc::CQN.at(0x20).get(b.as_slice()), 3);
        assert_eq!(
            super::super::prm::get_u64_at(b.as_slice(), 0x110, 0),
            0x8000
        );
    }

    #[test]
    fn nic_vport_mac_is_big_endian() {
        let mut out = vec![0u8; nic_vport_context::OUT_LEN];
        nic_vport_context::PERMANENT_ADDRESS_47_32
            .at(0x10)
            .set(out.as_mut_slice(), 0x0002);
        nic_vport_context::PERMANENT_ADDRESS_31_0
            .at(0x10)
            .set(out.as_mut_slice(), 0xc903_0405);
        let v = QueryNicVportContext.decode(out.as_slice());
        assert_eq!(v.mac.0, [0x00, 0x02, 0xc9, 0x03, 0x04, 0x05]);
    }
}
