//! The E800 register map: Linux `ice_hw_autogen.h` names and bit
//! positions, as one [`hw::regs!`] map ([`ICE`]).
//!
//! Most of what the device does is behind firmware: BAR0 carries the
//! control queues' ring registers, the reset controls, the interrupt
//! routing and the per-queue tail/doorbell and context registers. The
//! rest (VSIs, the switch, the Tx scheduler, the package) is admin queue
//! commands ([`crate::wire::aq`]).
//!
//! Rows marked `unordered` never publish memory to the device (interrupt
//! routing and masks, ITR values): the fence auditor does not ask for a
//! `Fence::DmaWrite` before them. Linux writes them with plain `wr32()`
//! and relies on nothing.

use hw::Reg;

hw::bitfield! {
    /// `PF_FW_ATQLEN`/`ARQLEN` (and the mailbox twins): ring length,
    /// error indications and the enable bit.
    pub struct CqLen(u32) {
        /// Ring length in descriptors (`*_ATQLEN_ATQLEN_M`, 10 bits).
        LEN: [0..10],
        /// A VF error (`*_ATQVFE_M`), written 1 to clear.
        VFE: [28],
        /// Overflow (`*_ATQOVFL_M`): an event was dropped.
        OVFL: [29],
        /// Critical error (`*_ATQCRIT_M`): firmware gave up on the queue.
        CRIT: [30],
        /// Queue enable (`*_ATQENABLE_M`).
        ENABLE: [31],
    }
}

hw::bitfield! {
    /// `GLGEN_RSTAT`: global reset state.
    pub struct Rstat(u32) {
        /// Device state (`GLGEN_RSTAT_DEVSTATE_M`): 0 is active.
        DEVSTATE: [0..2],
        /// Last reset type (`GLGEN_RSTAT_RESET_TYPE_M`): 1 CORER, 2 GLOBR, 3 EMPR.
        RESET_TYPE: [2..4],
    }
}

hw::bitfield! {
    /// `GLGEN_RSTCTL`.
    pub struct Rstctl(u32) {
        /// Global reset delay in 100 ms units (`GLGEN_RSTCTL_GRSTDEL_M`).
        GRSTDEL: [0..6],
    }
}

hw::bitfield! {
    /// `GLGEN_RTRIG`: trigger a global reset.
    pub struct Rtrig(u32) {
        /// Core reset (`GLGEN_RTRIG_CORER_M`).
        CORER: [0],
        /// Global reset (`GLGEN_RTRIG_GLOBR_M`).
        GLOBR: [1],
    }
}

hw::bitfield! {
    /// `PFGEN_CTRL`.
    pub struct PfgenCtrl(u32) {
        /// PF software reset, self-clearing (`PFGEN_CTRL_PFSWR_M`).
        PFSWR: [0],
    }
}

hw::bitfield! {
    /// `GLNVM_ULD`: which reset-time loads finished.
    pub struct NvmUld(u32) {
        /// `GLNVM_ULD_PCIER_DONE_M`.
        PCIER_DONE: [0],
        /// `GLNVM_ULD_PCIER_DONE_1_M`.
        PCIER_DONE_1: [1],
        /// `GLNVM_ULD_CORER_DONE_M`.
        CORER_DONE: [3],
        /// `GLNVM_ULD_GLOBR_DONE_M`.
        GLOBR_DONE: [4],
        /// `GLNVM_ULD_POR_DONE_M`.
        POR_DONE: [5],
        /// `GLNVM_ULD_POR_DONE_1_M`.
        POR_DONE_1: [8],
        /// `GLNVM_ULD_PCIER_DONE_2_M`.
        PCIER_DONE_2: [9],
        /// `GLNVM_ULD_PE_DONE_M` (RDMA engine).
        PE_DONE: [10],
    }
}

/// `ICE_RESET_DONE_MASK` (`ice_common.c`): every reset-time load but the
/// RDMA engine's.
pub const RESET_DONE_MASK: u32 =
    (1 << 0) | (1 << 1) | (1 << 3) | (1 << 4) | (1 << 5) | (1 << 8) | (1 << 9);

hw::bitfield! {
    /// `GLNVM_FLA`.
    pub struct NvmFla(u32) {
        /// Normal (not blank) programming mode (`GLNVM_FLA_LOCKED_M`).
        LOCKED: [6],
    }
}

hw::bitfield! {
    /// `GLNVM_GENS`.
    pub struct NvmGens(u32) {
        /// Shadow RAM size, `1 << n` KiB (`GLNVM_GENS_SR_SIZE_M`).
        SR_SIZE: [5..8],
    }
}

hw::bitfield! {
    /// `PF_FUNC_RID`.
    pub struct FuncRid(u32) {
        /// This PF's number (`PF_FUNC_RID_FUNC_NUM_M`).
        FUNC_NUM: [0..3],
    }
}

hw::bitfield! {
    /// `GL_MNG_FWSM`.
    pub struct MngFwsm(u32) {
        /// The PHY firmware is still loading (`GL_MNG_FWSM_FW_LOADING_M`).
        FW_LOADING: [30],
    }
}

hw::bitfield! {
    /// `GL_PWR_MODE_CTL`.
    pub struct PwrModeCtl(u32) {
        /// Maximum aggregate bandwidth (`GL_PWR_MODE_CTL_CAR_MAX_BW_M`):
        /// 0 200G, 1 100G, 2 50G, 3 25G.
        CAR_MAX_BW: [30..32],
    }
}

hw::bitfield! {
    /// `GLINT_CTL`.
    pub struct IntCtl(u32) {
        /// Disable auto-masking (`GLINT_CTL_DIS_AUTOMASK_M`).
        DIS_AUTOMASK: [0],
        /// ITR granularity at 200G (`GLINT_CTL_ITR_GRAN_200_M`).
        ITR_GRAN_200: [16..20],
        /// ITR granularity at 100G.
        ITR_GRAN_100: [20..24],
        /// ITR granularity at 50G.
        ITR_GRAN_50: [24..28],
        /// ITR granularity at 25G.
        ITR_GRAN_25: [28..32],
    }
}

hw::bitfield! {
    /// `GLINT_DYN_CTL(n)`: a vector's enable, PBA clear, software
    /// trigger and ITR selection.
    pub struct DynCtl(u32) {
        /// Interrupt enable (`GLINT_DYN_CTL_INTENA_M`).
        INTENA: [0],
        /// Clear the pending bit (`GLINT_DYN_CTL_CLEARPBA_M`).
        CLEARPBA: [1],
        /// Software trigger (`GLINT_DYN_CTL_SWINT_TRIG_M`).
        SWINT_TRIG: [2],
        /// ITR index to update (`GLINT_DYN_CTL_ITR_INDX_M`); 3 is none.
        ITR_INDX: [3..5],
        /// Interval for that ITR (`GLINT_DYN_CTL_INTERVAL_M`).
        INTERVAL: [5..17],
        /// Software ITR index enable (`GLINT_DYN_CTL_SW_ITR_INDX_ENA_M`).
        SW_ITR_INDX_ENA: [24],
        /// Software ITR index (`GLINT_DYN_CTL_SW_ITR_INDX_M`).
        SW_ITR_INDX: [25..27],
        /// Write back on ITR (`GLINT_DYN_CTL_WB_ON_ITR_M`).
        WB_ON_ITR: [30],
        /// Ignore `INTENA` in this write (`GLINT_DYN_CTL_INTENA_MSK_M`).
        INTENA_MSK: [31],
    }
}

hw::bitfield! {
    /// A cause control register: `PFINT_FW_CTL`, `PFINT_MBX_CTL`,
    /// `PFINT_OICR_CTL`, `QINT_RQCTL(q)`, `QINT_TQCTL(q)` share it.
    pub struct CauseCtl(u32) {
        /// MSI-X vector within the function (`*_MSIX_INDX_M`).
        MSIX_INDX: [0..11],
        /// ITR index (`*_ITR_INDX_M`).
        ITR_INDX: [11..13],
        /// Cause enable (`*_CAUSE_ENA_M`).
        CAUSE_ENA: [30],
    }
}

hw::bitfield! {
    /// `PFINT_OICR` / `PFINT_OICR_ENA`: the "other" interrupt causes.
    pub struct Oicr(u32) {
        /// Tx timestamp ready (`PFINT_OICR_TSYN_TX_M`).
        TSYN_TX: [11],
        /// Timesync event (`PFINT_OICR_TSYN_EVNT_M`).
        TSYN_EVNT: [12],
        /// ECC error (`PFINT_OICR_ECC_ERR_M`).
        ECC_ERR: [16],
        /// Malicious driver detected (`PFINT_OICR_MAL_DETECT_M`).
        MAL_DETECT: [19],
        /// Global reset warning (`PFINT_OICR_GRST_M`).
        GRST: [20],
        /// PCI exception (`PFINT_OICR_PCI_EXCEPTION_M`).
        PCI_EXCEPTION: [21],
        /// HMC error (`PFINT_OICR_HMC_ERR_M`).
        HMC_ERR: [26],
        /// RDMA push (`PFINT_OICR_PE_PUSH_M`).
        PE_PUSH: [27],
        /// RDMA critical error (`PFINT_OICR_PE_CRITERR_M`).
        PE_CRITERR: [28],
        /// VF level reset (`PFINT_OICR_VFLR_M`).
        VFLR: [29],
        /// Software interrupt (`PFINT_OICR_SWINT_M`).
        SWINT: [31],
    }
}

/// `ice_ena_misc_vector()`'s `PFINT_OICR_ENA` value.
pub const OICR_ENA_DEFAULT: u32 =
    (1 << 16) | (1 << 19) | (1 << 20) | (1 << 21) | (1 << 29) | (1 << 26) | (1 << 27) | (1 << 28);

hw::bitfield! {
    /// `QRX_CTRL(q)`.
    pub struct QrxCtrl(u32) {
        /// Request enable (`QRX_CTRL_QENA_REQ_M`).
        QENA_REQ: [0],
        /// Enabled (`QRX_CTRL_QENA_STAT_M`).
        QENA_STAT: [2],
    }
}

hw::bitfield! {
    /// `QRXFLXP_CNTXT(q)`: the flexible Rx descriptor profile of a queue.
    pub struct QrxFlxp(u32) {
        /// RXDID (`QRXFLXP_CNTXT_RXDID_IDX_M`).
        RXDID_IDX: [0..6],
        /// Its priority (`QRXFLXP_CNTXT_RXDID_PRIO_M`).
        RXDID_PRIO: [8..11],
        /// Timestamp in the descriptor (`QRXFLXP_CNTXT_TS_M`).
        TS: [11],
    }
}

/// Rx queues per device (`QRX_CTRL_MAX_INDEX + 1`).
pub const MAX_RX_QUEUES: usize = 2048;
/// Tx queues per device (`QTX_COMM_HEAD_MAX_INDEX + 1`).
pub const MAX_TX_QUEUES: usize = 16384;
/// Interrupt vectors per device (`GLINT_DYN_CTL` rows).
pub const MAX_VECTORS: usize = 2048;
/// Dwords of an Rx queue context (`ICE_RXQ_CTX_SIZE_DWORDS`).
pub const RXQ_CTX_DWORDS: usize = 8;
/// Stride between the `QRX_CONTEXT(i, q)` banks.
pub const QRX_CONTEXT_BANK: usize = 8192;
/// Stride between the three `GLINT_ITR(i, n)` banks.
pub const GLINT_ITR_BANK: usize = 8192;
/// BAR0 size (the E810 maps 128 MiB; the registers here end below 4 MiB).
pub const BAR0_SIZE: usize = 0x0080_0000;

hw::regs! {
    /// E800 BAR0 (`ice_hw_autogen.h`).
    pub map ICE {
        /// Admin Tx queue base, low (`PF_FW_ATQBAL`).
        PF_FW_ATQBAL: u32 = 0x0008_0000;
        /// Admin Tx queue base, high.
        PF_FW_ATQBAH: u32 = 0x0008_0100;
        /// Admin Tx queue length and enable.
        PF_FW_ATQLEN: CqLen = 0x0008_0200;
        /// Admin Tx queue head (firmware's).
        PF_FW_ATQH: u32 = 0x0008_0300;
        /// Admin Tx queue tail: the doorbell.
        PF_FW_ATQT: u32 = 0x0008_0400;
        /// Admin Rx (event) queue base, low.
        PF_FW_ARQBAL: u32 = 0x0008_0080;
        /// Admin Rx queue base, high.
        PF_FW_ARQBAH: u32 = 0x0008_0180;
        /// Admin Rx queue length and enable.
        PF_FW_ARQLEN: CqLen = 0x0008_0280;
        /// Admin Rx queue head (firmware's).
        PF_FW_ARQH: u32 = 0x0008_0380;
        /// Admin Rx queue tail: the last posted descriptor.
        PF_FW_ARQT: u32 = 0x0008_0480;
        /// Mailbox Tx queue base, low (`PF_MBX_ATQBAL`).
        PF_MBX_ATQBAL: u32 = 0x0022_E100;
        /// Mailbox Tx queue base, high.
        PF_MBX_ATQBAH: u32 = 0x0022_E180;
        /// Mailbox Tx queue length.
        PF_MBX_ATQLEN: CqLen = 0x0022_E200;
        /// Mailbox Tx queue head.
        PF_MBX_ATQH: u32 = 0x0022_E280;
        /// Mailbox Tx queue tail.
        PF_MBX_ATQT: u32 = 0x0022_E300;
        /// Mailbox Rx queue base, low.
        PF_MBX_ARQBAL: u32 = 0x0022_E380;
        /// Mailbox Rx queue base, high.
        PF_MBX_ARQBAH: u32 = 0x0022_E400;
        /// Mailbox Rx queue length.
        PF_MBX_ARQLEN: CqLen = 0x0022_E480;
        /// Mailbox Rx queue head.
        PF_MBX_ARQH: u32 = 0x0022_E500;
        /// Mailbox Rx queue tail.
        PF_MBX_ARQT: u32 = 0x0022_E580;
        /// Global reset control.
        GLGEN_RSTCTL: Rstctl = 0x000B_8180;
        /// Global reset state.
        GLGEN_RSTAT: Rstat = 0x000B_8188;
        /// Global reset trigger.
        GLGEN_RTRIG: Rtrig = 0x000B_8190;
        /// PF control: the PF software reset.
        PFGEN_CTRL: PfgenCtrl = 0x0009_1000;
        /// Reset-time load status.
        GLNVM_ULD: NvmUld = 0x000B_6008;
        /// Shadow RAM size.
        GLNVM_GENS: NvmGens = 0x000B_6100;
        /// Flash access: normal or blank mode.
        GLNVM_FLA: NvmFla = 0x000B_6108;
        /// Manageability firmware status.
        GL_MNG_FWSM: MngFwsm = 0x000B_6134;
        /// Power mode: the maximum aggregate bandwidth.
        GL_PWR_MODE_CTL: PwrModeCtl = 0x000B_820C;
        /// This function's PF number.
        PF_FUNC_RID: FuncRid = 0x0009_E880;
        /// Interrupt control: ITR granularity, auto-mask.
        GLINT_CTL: IntCtl = 0x0016_CC54, unordered;
        /// Per-vector dynamic control. // linux: wr32(), no ordering
        GLINT_DYN_CTL: DynCtl = 0x0016_0000, array(MAX_VECTORS, 4), unordered;
        /// Rx ITR (index 0) per vector.
        GLINT_ITR0: u32 = 0x0015_4000, array(MAX_VECTORS, 4), unordered;
        /// Tx ITR (index 1) per vector.
        GLINT_ITR1: u32 = 0x0015_6000, array(MAX_VECTORS, 4), unordered;
        /// ITR index 2 per vector.
        GLINT_ITR2: u32 = 0x0015_8000, array(MAX_VECTORS, 4), unordered;
        /// Other interrupt causes, read to clear.
        PFINT_OICR: Oicr = 0x0016_CA00;
        /// Other interrupt cause enables.
        PFINT_OICR_ENA: Oicr = 0x0016_C900, unordered;
        /// Routing of the "other" causes.
        PFINT_OICR_CTL: CauseCtl = 0x0016_CA80, unordered;
        /// Routing of the admin queue cause.
        PFINT_FW_CTL: CauseCtl = 0x0016_C800, unordered;
        /// Routing of the mailbox cause.
        PFINT_MBX_CTL: CauseCtl = 0x0016_B280, unordered;
        /// Routing of the sideband queue cause.
        PFINT_SB_CTL: CauseCtl = 0x0016_B600, unordered;
        /// Routing of each Rx queue's cause.
        QINT_RQCTL: CauseCtl = 0x0015_0000, array(MAX_RX_QUEUES, 4), unordered;
        /// Routing of each Tx queue's cause.
        QINT_TQCTL: CauseCtl = 0x0014_0000, array(MAX_TX_QUEUES, 4), unordered;
        /// Tx queue doorbell: the tail (`QTX_COMM_DBELL`).
        QTX_COMM_DBELL: u32 = 0x002C_0000, array(MAX_TX_QUEUES, 4);
        /// Rx queue enable request and status.
        QRX_CTRL: QrxCtrl = 0x0012_0000, array(MAX_RX_QUEUES, 4);
        /// Rx queue tail: the doorbell.
        QRX_TAIL: u32 = 0x0029_0000, array(MAX_RX_QUEUES, 4);
        /// Rx queue flexible descriptor profile.
        QRXFLXP_CNTXT: QrxFlxp = 0x0048_0000, array(MAX_RX_QUEUES, 4);
        /// Rx queue context dword 0 (`QRX_CONTEXT(0, q)`).
        QRX_CONTEXT0: u32 = 0x0028_0000, array(MAX_RX_QUEUES, 4);
        /// Rx queue context dword 1.
        QRX_CONTEXT1: u32 = 0x0028_2000, array(MAX_RX_QUEUES, 4);
        /// Rx queue context dword 2.
        QRX_CONTEXT2: u32 = 0x0028_4000, array(MAX_RX_QUEUES, 4);
        /// Rx queue context dword 3.
        QRX_CONTEXT3: u32 = 0x0028_6000, array(MAX_RX_QUEUES, 4);
        /// Rx queue context dword 4.
        QRX_CONTEXT4: u32 = 0x0028_8000, array(MAX_RX_QUEUES, 4);
        /// Rx queue context dword 5.
        QRX_CONTEXT5: u32 = 0x0028_A000, array(MAX_RX_QUEUES, 4);
        /// Rx queue context dword 6.
        QRX_CONTEXT6: u32 = 0x0028_C000, array(MAX_RX_QUEUES, 4);
        /// Rx queue context dword 7.
        QRX_CONTEXT7: u32 = 0x0028_E000, array(MAX_RX_QUEUES, 4);
    }
}

/// `QTX_COMM_DBELL(q)`.
#[inline(always)]
#[must_use]
pub const fn qtx_comm_dbell(q: usize) -> Reg<u32> {
    QTX_COMM_DBELL.at(q, 4)
}
/// `QRX_TAIL(q)`.
#[inline(always)]
#[must_use]
pub const fn qrx_tail(q: usize) -> Reg<u32> {
    QRX_TAIL.at(q, 4)
}
/// `QRX_CTRL(q)`.
#[inline(always)]
#[must_use]
pub const fn qrx_ctrl(q: usize) -> Reg<QrxCtrl> {
    QRX_CTRL.at(q, 4)
}
/// `QRXFLXP_CNTXT(q)`.
#[inline(always)]
#[must_use]
pub const fn qrxflxp_cntxt(q: usize) -> Reg<QrxFlxp> {
    QRXFLXP_CNTXT.at(q, 4)
}
/// `QRX_CONTEXT(i, q)`: dword `i` (0..8) of Rx queue `q`'s context.
#[inline(always)]
#[must_use]
pub const fn qrx_context(i: usize, q: usize) -> Reg<u32> {
    Reg::new(QRX_CONTEXT0.offset + i * QRX_CONTEXT_BANK + q * 4)
}
/// `QINT_RQCTL(q)`.
#[inline(always)]
#[must_use]
pub const fn qint_rqctl(q: usize) -> Reg<CauseCtl> {
    QINT_RQCTL.at(q, 4)
}
/// `QINT_TQCTL(q)`.
#[inline(always)]
#[must_use]
pub const fn qint_tqctl(q: usize) -> Reg<CauseCtl> {
    QINT_TQCTL.at(q, 4)
}
/// `GLINT_DYN_CTL(v)`.
#[inline(always)]
#[must_use]
pub const fn glint_dyn_ctl(v: usize) -> Reg<DynCtl> {
    GLINT_DYN_CTL.at(v, 4)
}
/// `GLINT_ITR(i, v)`: ITR index `i` (0..3) of vector `v`.
#[inline(always)]
#[must_use]
pub const fn glint_itr(i: usize, v: usize) -> Reg<u32> {
    Reg::new(GLINT_ITR0.offset + i * GLINT_ITR_BANK + v * 4)
}

/// One control queue's ten registers (`ICE_CQ_INIT_REGS`): the admin
/// queue's and the mailbox's have the same layout at different offsets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CqRegs {
    /// Send queue base, low.
    pub atqbal: Reg<u32>,
    /// Send queue base, high.
    pub atqbah: Reg<u32>,
    /// Send queue length and enable.
    pub atqlen: Reg<CqLen>,
    /// Send queue head.
    pub atqh: Reg<u32>,
    /// Send queue tail.
    pub atqt: Reg<u32>,
    /// Receive queue base, low.
    pub arqbal: Reg<u32>,
    /// Receive queue base, high.
    pub arqbah: Reg<u32>,
    /// Receive queue length and enable.
    pub arqlen: Reg<CqLen>,
    /// Receive queue head.
    pub arqh: Reg<u32>,
    /// Receive queue tail.
    pub arqt: Reg<u32>,
}

/// `PF_FW_*`: the admin queue (`ice_adminq_init_regs()`).
pub const ADMINQ: CqRegs = CqRegs {
    atqbal: PF_FW_ATQBAL,
    atqbah: PF_FW_ATQBAH,
    atqlen: PF_FW_ATQLEN,
    atqh: PF_FW_ATQH,
    atqt: PF_FW_ATQT,
    arqbal: PF_FW_ARQBAL,
    arqbah: PF_FW_ARQBAH,
    arqlen: PF_FW_ARQLEN,
    arqh: PF_FW_ARQH,
    arqt: PF_FW_ARQT,
};

/// `PF_MBX_*`: the PF-VF mailbox (`ice_mailbox_init_regs()`).
pub const MAILBOXQ: CqRegs = CqRegs {
    atqbal: PF_MBX_ATQBAL,
    atqbah: PF_MBX_ATQBAH,
    atqlen: PF_MBX_ATQLEN,
    atqh: PF_MBX_ATQH,
    atqt: PF_MBX_ATQT,
    arqbal: PF_MBX_ARQBAL,
    arqbah: PF_MBX_ARQBAH,
    arqlen: PF_MBX_ARQLEN,
    arqh: PF_MBX_ARQH,
    arqt: PF_MBX_ARQT,
};

/// `PF_FW_ATQH_ATQH_M` (and the other heads): 10 bits.
pub const CQ_HEAD_MASK: u32 = 0x3FF;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_match_ice_hw_autogen() {
        assert_eq!(qtx_comm_dbell(3).offset, 0x002C_000C);
        assert_eq!(qrx_context(7, 2).offset, 0x0028_0000 + 7 * 8192 + 8);
        assert_eq!(qrx_context(1, 0), QRX_CONTEXT1);
        assert_eq!(glint_itr(1, 5).offset, 0x0015_4000 + 8192 + 20);
        assert_eq!(glint_itr(2, 0), GLINT_ITR2);
        assert_eq!(
            CqLen(0).with(CqLen::ENABLE, 1).with(CqLen::LEN, 192).0,
            0x8000_00C0
        );
        assert_eq!(RESET_DONE_MASK, 0x33B);
        assert_eq!(OICR_ENA_DEFAULT, 0x3C39_0000);
    }
}
