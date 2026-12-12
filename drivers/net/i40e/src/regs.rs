//! The register map: offsets, field positions and names from Linux
//! `i40e_register.h` (and the few `#define`s `i40e_main.c` keeps for
//! itself), without the `I40E_` prefix.
//!
//! BAR0 is the function's view of the CSR space
//! (`I40E_MAX_CSR_SPACE`, 4 MiB less 64 KiB). Registers named `PF*`/`Q*`
//! are the function's own (queue indexes are PF-relative); `GL*` are
//! global to the device and shared by every PF.
//!
//! Rows marked `unordered` are interrupt plumbing and never publish
//! memory (`audit::fences` exempts them); everything else is ordered, in
//! particular the queue tails, `QTX_ENA`/`QRX_ENA` (a queue enable makes
//! the device read the HMC context the driver wrote to host memory) and
//! `PFHMC_SD*` (the device starts using the backing page).

use hw::{Reg, bitfield};

/// `I40E_MAX_CSR_SPACE`: how much of BAR0 Linux maps.
pub const BAR0_SIZE: usize = 4 * 1024 * 1024 - 64 * 1024;

bitfield! {
    /// `PF_ATQLEN` / `PF_ARQLEN`: ring length, error latches and enable.
    pub struct AqLen(u32) {
        /// Descriptors in the ring (`ATQLEN`/`ARQLEN`, 10 bits).
        LEN: [0..10],
        /// A VF error (`ATQVFE`/`ARQVFE`).
        VFE: [28],
        /// The ring overflowed (`ATQOVFL`/`ARQOVFL`).
        OVFL: [29],
        /// A critical error (`ATQCRIT`/`ARQCRIT`; also `GL_ATQLEN_ATQCRIT`).
        CRIT: [30],
        /// The ring is enabled (`ATQENABLE`/`ARQENABLE`).
        ENABLE: [31],
    }
}

bitfield! {
    /// `GLGEN_RSTAT`: the device's reset state.
    pub struct Rstat(u32) {
        /// Non-zero while a global reset is in progress (`DEVSTATE`).
        DEVSTATE: [0..2],
        /// The last reset's kind (`RESET_TYPE`: `enum i40e_reset_type`).
        RESET_TYPE: [2..4],
    }
}

bitfield! {
    /// `GLGEN_RSTCTL`.
    pub struct Rstctl(u32) {
        /// Global reset delay in 100 ms units (`GRSTDEL`).
        GRSTDEL: [0..6],
    }
}

bitfield! {
    /// `GLGEN_RTRIG`: reset triggers.
    pub struct Rtrig(u32) {
        /// Core reset (`CORER`).
        CORER: [0],
        /// Global reset (`GLOBR`).
        GLOBR: [1],
    }
}

bitfield! {
    /// `PFGEN_CTRL`.
    pub struct PfgenCtrl(u32) {
        /// PF software reset, self-clearing (`PFSWR`).
        PFSWR: [0],
    }
}

bitfield! {
    /// `GLNVM_ULD`: what firmware has finished loading after a reset.
    pub struct Uld(u32) {
        /// Core configuration done (`CONF_CORE_DONE`).
        CONF_CORE_DONE: [3],
        /// Global configuration done (`CONF_GLOBAL_DONE`).
        CONF_GLOBAL_DONE: [4],
    }
}

bitfield! {
    /// `GL_FWSTS`.
    pub struct Fwsts(u32) {
        /// Firmware status byte 1 (`FWS1B`): EMP reset counts, recovery modes.
        FWS1B: [16..24],
    }
}

bitfield! {
    /// `PFGEN_PORTNUM`.
    pub struct Portnum(u32) {
        /// The port this PF drives (`PORT_NUM`).
        PORT_NUM: [0..2],
    }
}

bitfield! {
    /// `GLPCI_CAPSUP`.
    pub struct Capsup(u32) {
        /// ARI is enabled: the PF number is 8 bits wide (`ARI_EN`).
        ARI_EN: [4],
    }
}

bitfield! {
    /// `GLNVM_GENS`.
    pub struct Gens(u32) {
        /// Shadow RAM size as a power of two KiB (`SR_SIZE`).
        SR_SIZE: [5..8],
    }
}

bitfield! {
    /// `GLNVM_FLA`.
    pub struct Fla(u32) {
        /// The flash is locked: normal programming mode (`LOCKED`).
        LOCKED: [6],
    }
}

bitfield! {
    /// `GLNVM_SRCTL`: the shadow RAM word interface.
    pub struct Srctl(u32) {
        /// Word address (`ADDR`).
        ADDR: [14..29],
        /// Start a read (`START`).
        START: [30],
        /// The interface is idle / the read finished (`DONE`).
        DONE: [31],
    }
}

bitfield! {
    /// `GLNVM_SRDATA`.
    pub struct Srdata(u32) {
        /// The word read (`RDDATA`).
        RDDATA: [16..32],
    }
}

bitfield! {
    /// `GLLAN_RCTL_0`.
    pub struct RctlZero(u32) {
        /// Single descriptor fetch/write-back mode for PXE (`PXE_MODE`).
        PXE_MODE: [0],
    }
}

bitfield! {
    /// `GLPCI_CNF2`: interrupt vectors per function.
    pub struct Cnf2(u32) {
        /// MSI-X vectors per PF (`MSI_X_PF_N`).
        MSI_X_PF_N: [2..13],
        /// MSI-X vectors per VF (`MSI_X_VF_N`).
        MSI_X_VF_N: [13..24],
    }
}

bitfield! {
    /// `PFLAN_QALLOC`: the PF's absolute queue range.
    pub struct Qalloc(u32) {
        /// First queue (`FIRSTQ`).
        FIRSTQ: [0..11],
        /// Last queue (`LASTQ`).
        LASTQ: [16..27],
        /// The range is valid (`VALID`).
        VALID: [31],
    }
}

bitfield! {
    /// `PF_VT_PFALLOC`: the PF's VF range.
    pub struct Pfalloc(u32) {
        /// First VF (`FIRSTVF`).
        FIRSTVF: [0..8],
        /// Last VF (`LASTVF`).
        LASTVF: [8..16],
        /// The range is valid (`VALID`).
        VALID: [31],
    }
}

bitfield! {
    /// `PFINT_ICR0`: the "other causes" register, read to clear.
    pub struct Icr0(u32) {
        /// An interrupt event is pending (`INTEVENT`).
        INTEVENT: [0],
        /// Queue cause on vector 0 in MSI/legacy mode (`QUEUE_0`).
        QUEUE_0: [1],
        /// ECC error (`ECC_ERR`).
        ECC_ERR: [16],
        /// Malicious driver detection (`MAL_DETECT`).
        MAL_DETECT: [19],
        /// Global reset requested (`GRST`).
        GRST: [20],
        /// PCI exception (`PCI_EXCEPTION`).
        PCI_EXCEPTION: [21],
        /// GPIO (`GPIO`).
        GPIO: [22],
        /// Time sync (`TIMESYNC`).
        TIMESYNC: [23],
        /// HMC error (`HMC_ERR`).
        HMC_ERR: [26],
        /// Protocol engine critical error (`PE_CRITERR`).
        PE_CRITERR: [28],
        /// VF level reset (`VFLR`).
        VFLR: [29],
        /// Admin queue event (`ADMINQ`).
        ADMINQ: [30],
        /// Software interrupt (`SWINT`).
        SWINT: [31],
    }
}

bitfield! {
    /// `PFINT_DYN_CTL0` / `PFINT_DYN_CTLN`: per-vector enable and moderation.
    pub struct DynCtl(u32) {
        /// Enable the vector (`INTENA`).
        INTENA: [0],
        /// Clear the pending bit (`CLEARPBA`).
        CLEARPBA: [1],
        /// Trigger a software interrupt (`SWINT_TRIG`).
        SWINT_TRIG: [2],
        /// Which ITR the write updates (`ITR_INDX`; 3 = none).
        ITR_INDX: [3..5],
        /// The ITR interval (`INTERVAL`, 2 µs units).
        INTERVAL: [5..17],
        /// Enable the software ITR index (`SW_ITR_INDX_ENA`).
        SW_ITR_INDX_ENA: [24],
        /// Software ITR index (`SW_ITR_INDX`).
        SW_ITR_INDX: [25..27],
        /// Mask the `INTENA` write (`INTENA_MSK`).
        INTENA_MSK: [31],
    }
}

bitfield! {
    /// `PFINT_LNKLST0` / `PFINT_LNKLSTN`: the head of a vector's cause list.
    pub struct Lnklst(u32) {
        /// First queue (`FIRSTQ_INDX`; 0x7FF ends the list).
        FIRSTQ_INDX: [0..11],
        /// Its type (`FIRSTQ_TYPE`: `enum i40e_queue_type`).
        FIRSTQ_TYPE: [11..13],
    }
}

bitfield! {
    /// `QINT_RQCTL` / `QINT_TQCTL`: one queue cause in a vector's list.
    pub struct Qint(u32) {
        /// MSI-X vector (`MSIX_INDX`).
        MSIX_INDX: [0..8],
        /// ITR index (`ITR_INDX`).
        ITR_INDX: [11..13],
        /// `MSIX0_INDX`.
        MSIX0_INDX: [13..16],
        /// Next queue in the list (`NEXTQ_INDX`).
        NEXTQ_INDX: [16..27],
        /// Its type (`NEXTQ_TYPE`).
        NEXTQ_TYPE: [27..29],
        /// Enable the cause (`CAUSE_ENA`).
        CAUSE_ENA: [30],
        /// The cause fired (`INTEVENT`).
        INTEVENT: [31],
    }
}

bitfield! {
    /// `QTX_ENA` / `QRX_ENA`: queue enable request and status.
    pub struct Qena(u32) {
        /// Request (`QENA_REQ`).
        QENA_REQ: [0],
        /// Fast disable (`FAST_QDIS`).
        FAST_QDIS: [1],
        /// Status (`QENA_STAT`).
        QENA_STAT: [2],
    }
}

bitfield! {
    /// `QTX_CTL`: which function owns a Tx queue.
    pub struct QtxCtl(u32) {
        /// PF, VF or VM queue (`PFVF_Q`; `I40E_QTX_CTL_PF_QUEUE` = 2).
        PFVF_Q: [0..2],
        /// The PF (`PF_INDX`).
        PF_INDX: [2..6],
        /// The VF/VM (`VFVM_INDX`).
        VFVM_INDX: [7..16],
    }
}

bitfield! {
    /// `GLLAN_TXPRE_QDIS`: warn the Tx unit of a queue enable/disable.
    pub struct TxpreQdis(u32) {
        /// Absolute queue index within the 128-queue block (`QINDX`).
        QINDX: [0..11],
        /// About to disable (`SET_QDIS`).
        SET_QDIS: [30],
        /// About to enable (`CLEAR_QDIS`).
        CLEAR_QDIS: [31],
    }
}

bitfield! {
    /// `PFHMC_SDDATALOW`: a segment descriptor's low word.
    pub struct SdDataLow(u32) {
        /// The entry is valid (`PMSDVALID`).
        PMSDVALID: [0],
        /// Direct (1) or paged (0) (`PMSDTYPE`).
        PMSDTYPE: [1],
        /// Backing pages (`PMSDBPCOUNT`).
        PMSDBPCOUNT: [2..12],
        /// Address bits 31:12 (`PMSDDATALOW`).
        PMSDDATALOW: [12..32],
    }
}

bitfield! {
    /// `PFHMC_SDCMD`.
    pub struct SdCmd(u32) {
        /// Segment descriptor index (`PMSDIDX`).
        PMSDIDX: [0..12],
        /// Write (`PMSDWR`).
        PMSDWR: [31],
    }
}

bitfield! {
    /// `PFQF_CTL_0`: the PF's queue-filter control (only the field this
    /// driver changes is named).
    pub struct QfCtl0(u32) {
        /// A 512-entry hash lookup table instead of 128 (`HASHLUTSIZE`).
        HASHLUTSIZE: [16],
    }
}

hw::regs! {
    /// The i40e PF register map.
    pub map I40E {
        // Admin queue (i40e_adminq.c).
        /// `I40E_PF_ATQBAL`.
        PF_ATQBAL: u32 = 0x0008_0000;
        /// `I40E_PF_ARQBAL`.
        PF_ARQBAL: u32 = 0x0008_0080;
        /// `I40E_PF_ATQBAH`.
        PF_ATQBAH: u32 = 0x0008_0100;
        /// `I40E_PF_ARQBAH`.
        PF_ARQBAH: u32 = 0x0008_0180;
        /// `I40E_PF_ATQLEN`.
        PF_ATQLEN: AqLen = 0x0008_0200;
        /// `I40E_PF_ARQLEN`.
        PF_ARQLEN: AqLen = 0x0008_0280;
        /// `I40E_PF_ATQH`.
        PF_ATQH: u32 = 0x0008_0300;
        /// `I40E_PF_ARQH`.
        PF_ARQH: u32 = 0x0008_0380;
        /// `I40E_PF_ATQT`.
        PF_ATQT: u32 = 0x0008_0400;
        /// `I40E_PF_ARQT`.
        PF_ARQT: u32 = 0x0008_0480;
        // Reset and identity (i40e_common.c).
        /// `I40E_GL_FWSTS`.
        GL_FWSTS: Fwsts = 0x0008_3048;
        /// `I40E_GLVFGEN_TIMER`.
        GLVFGEN_TIMER: u32 = 0x0008_81BC, unordered;
        /// `I40E_PFGEN_CTRL`.
        PFGEN_CTRL: PfgenCtrl = 0x0009_2400;
        /// `I40E_PF_FUNC_RID`.
        PF_FUNC_RID: u32 = 0x0009_C000, unordered;
        /// `I40E_GLNVM_ULD`.
        GLNVM_ULD: Uld = 0x000B_6008, unordered;
        /// `I40E_GLNVM_GENS`.
        GLNVM_GENS: Gens = 0x000B_6100, unordered;
        /// `I40E_GLNVM_FLA`.
        GLNVM_FLA: Fla = 0x000B_6108, unordered;
        /// `I40E_GLNVM_SRCTL`.
        GLNVM_SRCTL: Srctl = 0x000B_6110;
        // `i40e_flush()` reads it.
        /// `I40E_GLGEN_STAT`.
        GLGEN_STAT: u32 = 0x000B_612C, unordered;
        /// `I40E_GLNVM_SRDATA`.
        GLNVM_SRDATA: Srdata = 0x000B_6114, unordered;
        /// `I40E_GLGEN_RSTCTL`.
        GLGEN_RSTCTL: Rstctl = 0x000B_8180, unordered;
        /// `I40E_GLGEN_RSTAT`.
        GLGEN_RSTAT: Rstat = 0x000B_8188, unordered;
        /// `I40E_GLGEN_RTRIG`.
        GLGEN_RTRIG: Rtrig = 0x000B_8190;
        /// `I40E_GLPCI_CNF2`.
        GLPCI_CNF2: Cnf2 = 0x000B_E494, unordered;
        /// `I40E_GLPCI_CAPSUP`.
        GLPCI_CAPSUP: Capsup = 0x000B_E4A8, unordered;
        /// `I40E_PFLAN_QALLOC`.
        PFLAN_QALLOC: Qalloc = 0x001C_0400, unordered;
        /// `I40E_PFGEN_PORTNUM`.
        PFGEN_PORTNUM: Portnum = 0x001C_0480, unordered;
        /// `I40E_PF_VT_PFALLOC`.
        PF_VT_PFALLOC: Pfalloc = 0x001C_0500, unordered;
        /// `I40E_GLLAN_RCTL_0`.
        GLLAN_RCTL_0: RctlZero = 0x0012_A500;
        // `I40E_REG_MSS` (i40e_main.c: the minimum TSO MSS).
        /// `I40E_REG_MSS`.
        REG_MSS: u32 = 0x000E_64DC, unordered;
        // HMC (i40e_hmc.h, i40e_lan_hmc.c).
        /// `I40E_PFHMC_SDCMD`.
        PFHMC_SDCMD: SdCmd = 0x000C_0000;
        /// `I40E_PFHMC_SDDATALOW`.
        PFHMC_SDDATALOW: SdDataLow = 0x000C_0100;
        /// `I40E_PFHMC_SDDATAHIGH`.
        PFHMC_SDDATAHIGH: u32 = 0x000C_0200;
        /// `I40E_PFHMC_PDINV`.
        PFHMC_PDINV: u32 = 0x000C_0300;
        /// `I40E_PFHMC_ERRORINFO`.
        PFHMC_ERRORINFO: u32 = 0x000C_0400, unordered;
        /// `I40E_PFHMC_ERRORDATA`.
        PFHMC_ERRORDATA: u32 = 0x000C_0500, unordered;
        /// `I40E_GLHMC_LANTXOBJSZ`.
        GLHMC_LANTXOBJSZ: u32 = 0x000C_2004, unordered;
        /// `I40E_GLHMC_LANQMAX`.
        GLHMC_LANQMAX: u32 = 0x000C_2008, unordered;
        /// `I40E_GLHMC_LANRXOBJSZ`.
        GLHMC_LANRXOBJSZ: u32 = 0x000C_200C, unordered;
        /// `I40E_GLHMC_FCOEDDPOBJSZ`.
        GLHMC_FCOEDDPOBJSZ: u32 = 0x000C_2010, unordered;
        /// `I40E_GLHMC_FCOEMAX`.
        GLHMC_FCOEMAX: u32 = 0x000C_2014, unordered;
        /// `I40E_GLHMC_FCOEFOBJSZ`.
        GLHMC_FCOEFOBJSZ: u32 = 0x000C_2018, unordered;
        /// `I40E_GLHMC_FCOEFMAX`.
        GLHMC_FCOEFMAX: u32 = 0x000C_20D0, unordered;
        /// `I40E_GLHMC_LANTXBASE`.
        GLHMC_LANTXBASE: u32 = 0x000C_6200, array(16, 4);
        /// `I40E_GLHMC_LANTXCNT`.
        GLHMC_LANTXCNT: u32 = 0x000C_6300, array(16, 4);
        /// `I40E_GLHMC_LANRXBASE`.
        GLHMC_LANRXBASE: u32 = 0x000C_6400, array(16, 4);
        /// `I40E_GLHMC_LANRXCNT`.
        GLHMC_LANRXCNT: u32 = 0x000C_6500, array(16, 4);
        /// `I40E_GLHMC_FCOEDDPBASE`.
        GLHMC_FCOEDDPBASE: u32 = 0x000C_6600, array(16, 4);
        /// `I40E_GLHMC_FCOEDDPCNT`.
        GLHMC_FCOEDDPCNT: u32 = 0x000C_6700, array(16, 4);
        /// `I40E_GLHMC_FCOEFBASE`.
        GLHMC_FCOEFBASE: u32 = 0x000C_6800, array(16, 4);
        /// `I40E_GLHMC_FCOEFCNT`.
        GLHMC_FCOEFCNT: u32 = 0x000C_6900, array(16, 4);
        // Interrupts (i40e_main.c). `PFINT_ITRN(i, n)` is 0x30000 +
        // 2048 i + 4 n: three 512-entry blocks, one array of 1536.
        /// `I40E_PFINT_ITRN`.
        PFINT_ITRN: u32 = 0x0003_0000, array(1536, 4), unordered;
        /// `I40E_PFINT_DYN_CTLN`.
        PFINT_DYN_CTLN: DynCtl = 0x0003_4800, array(512, 4), unordered;
        /// `I40E_PFINT_LNKLSTN`.
        PFINT_LNKLSTN: Lnklst = 0x0003_5000, array(512, 4), unordered;
        /// `I40E_PFINT_RATEN`.
        PFINT_RATEN: u32 = 0x0003_5800, array(512, 4), unordered;
        /// `I40E_PFINT_ITR0`.
        PFINT_ITR0: u32 = 0x0003_8000, array(3, 128), unordered;
        /// `I40E_PFINT_STAT_CTL0`.
        PFINT_STAT_CTL0: u32 = 0x0003_8400, unordered;
        /// `I40E_PFINT_DYN_CTL0`.
        PFINT_DYN_CTL0: DynCtl = 0x0003_8480, unordered;
        /// `I40E_PFINT_LNKLST0`.
        PFINT_LNKLST0: Lnklst = 0x0003_8500, unordered;
        /// `I40E_PFINT_ICR0`.
        PFINT_ICR0: Icr0 = 0x0003_8780, unordered;
        /// `I40E_PFINT_ICR0_ENA`.
        PFINT_ICR0_ENA: Icr0 = 0x0003_8800, unordered;
        /// `I40E_QINT_RQCTL`.
        QINT_RQCTL: Qint = 0x0003_A000, array(1536, 4), unordered;
        /// `I40E_QINT_TQCTL`.
        QINT_TQCTL: Qint = 0x0003_C000, array(1536, 4), unordered;
        /// `I40E_VPINT_LNKLSTN`.
        VPINT_LNKLSTN: Lnklst = 0x0002_5000, array(512, 4), unordered;
        /// `I40E_VPINT_LNKLST0`.
        VPINT_LNKLST0: Lnklst = 0x0002_A800, array(128, 4), unordered;
        // LAN queues.
        /// `I40E_QTX_HEAD`.
        QTX_HEAD: u32 = 0x000E_4000, array(1536, 4);
        /// `I40E_GLLAN_TXPRE_QDIS`.
        GLLAN_TXPRE_QDIS: TxpreQdis = 0x000E_6500, array(12, 4);
        /// `I40E_QTX_ENA`.
        QTX_ENA: Qena = 0x0010_0000, array(1536, 4);
        /// `I40E_QTX_CTL`.
        QTX_CTL: QtxCtl = 0x0010_4000, array(1536, 4);
        /// `I40E_QTX_TAIL`.
        QTX_TAIL: u32 = 0x0010_8000, array(1536, 4);
        /// `I40E_QRX_ENA`.
        QRX_ENA: Qena = 0x0012_0000, array(1536, 4);
        /// `I40E_QRX_TAIL`.
        QRX_TAIL: u32 = 0x0012_8000, array(1536, 4);
        // RSS (i40e_main.c i40e_pf_config_rss(), i40e_config_rss_reg()):
        // filter control, read by the Rx parser, never memory.
        /// `I40E_PFQF_CTL_0`.
        PFQF_CTL_0: QfCtl0 = 0x001C_0AC0, unordered;
        /// `I40E_PFQF_HLUT`.
        PFQF_HLUT: u32 = 0x0024_0000, array(128, 128), unordered;
        /// `I40E_PFQF_HKEY`.
        PFQF_HKEY: u32 = 0x0024_4800, array(13, 128), unordered;
        /// `I40E_PFQF_HENA`.
        PFQF_HENA: u32 = 0x0024_5900, array(2, 128), unordered;
        /// `I40E_GLGEN_STAT_CLEAR`.
        GLGEN_STAT_CLEAR: u32 = 0x0039_0004, unordered;
    }
}

/// `I40E_QTX_CTL_PF_QUEUE`.
pub const QTX_CTL_PF_QUEUE: u32 = 0x2;
/// `I40E_QUEUE_END_OF_LIST`.
pub const QUEUE_END_OF_LIST: u32 = 0x7FF;
/// `I40E_GL_FWSTS_FWS1B_EMPR_0 >> 16`.
pub const FWS1B_EMPR_0: u32 = 0x20;
/// `I40E_GL_FWSTS_FWS1B_EMPR_10 >> 16`.
pub const FWS1B_EMPR_10: u32 = 0x2A;
/// `I40E_REG_MSS_MIN_MASK`.
pub const REG_MSS_MIN_MASK: u32 = 0x03FF_0000;
/// `I40E_64BYTE_MSS`.
pub const MSS_64BYTE: u32 = 0x0040_0000;

/// `I40E_PFINT_ITRN(itr, n)`.
#[inline]
#[must_use]
pub const fn pfint_itrn(itr: usize, n: usize) -> Reg<u32> {
    PFINT_ITRN.at(itr * 512 + n, 4)
}
/// `I40E_PFINT_ITR0(itr)`.
#[inline]
#[must_use]
pub const fn pfint_itr0(itr: usize) -> Reg<u32> {
    PFINT_ITR0.at(itr, 128)
}
/// `I40E_PFINT_DYN_CTLN(n)`.
#[inline]
#[must_use]
pub const fn pfint_dyn_ctln(n: usize) -> Reg<DynCtl> {
    PFINT_DYN_CTLN.at(n, 4)
}
/// `I40E_PFINT_LNKLSTN(n)`.
#[inline]
#[must_use]
pub const fn pfint_lnklstn(n: usize) -> Reg<Lnklst> {
    PFINT_LNKLSTN.at(n, 4)
}
/// `I40E_PFINT_RATEN(n)`.
#[inline]
#[must_use]
pub const fn pfint_raten(n: usize) -> Reg<u32> {
    PFINT_RATEN.at(n, 4)
}
/// `I40E_QINT_RQCTL(q)`.
#[inline]
#[must_use]
pub const fn qint_rqctl(q: usize) -> Reg<Qint> {
    QINT_RQCTL.at(q, 4)
}
/// `I40E_QINT_TQCTL(q)`.
#[inline]
#[must_use]
pub const fn qint_tqctl(q: usize) -> Reg<Qint> {
    QINT_TQCTL.at(q, 4)
}
/// `I40E_VPINT_LNKLST0(vf)`.
#[inline]
#[must_use]
pub const fn vpint_lnklst0(vf: usize) -> Reg<Lnklst> {
    VPINT_LNKLST0.at(vf, 4)
}
/// `I40E_VPINT_LNKLSTN(n)`.
#[inline]
#[must_use]
pub const fn vpint_lnklstn(n: usize) -> Reg<Lnklst> {
    VPINT_LNKLSTN.at(n, 4)
}
/// `I40E_QTX_ENA(q)`.
#[inline]
#[must_use]
pub const fn qtx_ena(q: usize) -> Reg<Qena> {
    QTX_ENA.at(q, 4)
}
/// `I40E_QRX_ENA(q)`.
#[inline]
#[must_use]
pub const fn qrx_ena(q: usize) -> Reg<Qena> {
    QRX_ENA.at(q, 4)
}
/// `I40E_QTX_CTL(q)`.
#[inline]
#[must_use]
pub const fn qtx_ctl(q: usize) -> Reg<QtxCtl> {
    QTX_CTL.at(q, 4)
}
/// `I40E_QTX_TAIL(q)`.
#[inline]
#[must_use]
pub const fn qtx_tail(q: usize) -> Reg<u32> {
    QTX_TAIL.at(q, 4)
}
/// `I40E_QRX_TAIL(q)`.
#[inline]
#[must_use]
pub const fn qrx_tail(q: usize) -> Reg<u32> {
    QRX_TAIL.at(q, 4)
}
/// `I40E_QTX_HEAD(q)`.
#[inline]
#[must_use]
pub const fn qtx_head(q: usize) -> Reg<u32> {
    QTX_HEAD.at(q, 4)
}
/// `I40E_GLLAN_TXPRE_QDIS(block)`.
#[inline]
#[must_use]
pub const fn gllan_txpre_qdis(block: usize) -> Reg<TxpreQdis> {
    GLLAN_TXPRE_QDIS.at(block, 4)
}
/// `I40E_PFQF_HLUT(i)`.
#[inline]
#[must_use]
pub const fn pfqf_hlut(i: usize) -> Reg<u32> {
    PFQF_HLUT.at(i, 128)
}
/// `I40E_PFQF_HKEY(i)`.
#[inline]
#[must_use]
pub const fn pfqf_hkey(i: usize) -> Reg<u32> {
    PFQF_HKEY.at(i, 128)
}
/// `I40E_PFQF_HENA(i)`.
#[inline]
#[must_use]
pub const fn pfqf_hena(i: usize) -> Reg<u32> {
    PFQF_HENA.at(i, 128)
}
/// `I40E_GLHMC_LANTXBASE(fn)` and friends are indexed by the HMC
/// function id (the PF number).
#[inline]
#[must_use]
pub const fn glhmc(reg: Reg<u32>, hmc_fn: usize) -> Reg<u32> {
    reg.at(hmc_fn, 4)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::regmap::lookup;

    #[test]
    fn indexed_registers_match_linux_macros() {
        assert_eq!(pfint_itrn(0, 0).offset, 0x30000);
        assert_eq!(pfint_itrn(1, 3).offset, 0x30000 + 2048 + 12);
        assert_eq!(pfint_itrn(2, 511).offset, 0x30000 + 2 * 2048 + 511 * 4);
        assert_eq!(pfint_itr0(2).offset, 0x38000 + 256);
        assert_eq!(qtx_tail(5).offset, 0x0010_8014);
        assert_eq!(qrx_tail(5).offset, 0x0012_8014);
        assert_eq!(gllan_txpre_qdis(1).offset, 0xe6504);
        assert_eq!(glhmc(GLHMC_LANRXCNT, 3).offset, 0xC650C);
        assert_eq!(pfqf_hkey(12).offset, 0x0024_4800 + 12 * 128);
        assert_eq!(pfqf_hlut(127).offset, 0x0024_0000 + 127 * 128);
        assert_eq!(pfqf_hena(1).offset, 0x0024_5980);
        assert_eq!(QfCtl0(0).with(QfCtl0::HASHLUTSIZE, 1).0, 0x0001_0000);
        let h = lookup(I40E, pfint_itrn(1, 3).offset).unwrap();
        assert_eq!((h.reg.name, h.index), ("PFINT_ITRN", 515));
        assert_eq!(
            lookup(I40E, qrx_tail(7).offset).map(|h| h.reg.name),
            Some("QRX_TAIL")
        );
    }

    #[test]
    fn fields_sit_where_linux_puts_them() {
        assert_eq!(AqLen(0).with(AqLen::ENABLE, 1).0, 0x8000_0000);
        assert_eq!(Srctl(0).with(Srctl::DONE, 1).0, 1 << 31);
        assert_eq!(Qint(0).with(Qint::NEXTQ_INDX, 0x7FF).0, 0x7FF << 16);
        assert_eq!(Qena(0).with(Qena::QENA_STAT, 1).0, 4);
        assert_eq!(Icr0(0).with(Icr0::ADMINQ, 1).0, 0x4000_0000);
        assert_eq!(QtxCtl(0).with(QtxCtl::PF_INDX, 0xF).0, 0xF << 2);
    }
}
