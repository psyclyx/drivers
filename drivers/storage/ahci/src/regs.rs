//! HBA register map (AHCI 1.3.1 §3; Linux `drivers/ata/ahci.h`).
//!
//! Offsets are bytes from the start of ABAR (PCI BAR5 on every PCI HBA
//! Linux knows except the handful with non-standard BARs, see
//! `ahci_init_one()`). Generic host control registers live at 0x00..0x2c
//! (§3.1), the per-port blocks at `0x100 + 0x80 * n` (§3.3,
//! `__ahci_port_base()`). The `PORT_*` constants are port 0's absolute
//! offsets, declared as arrays in the [`AHCI`] map so a tracer names every
//! port's registers; the port code addresses port `n` through a
//! [`Window`](hw::Window) at [`port_offset(n)`](port_offset).
//!
//! Names follow `ahci.h` (`HOST_*`, `PORT_*`) with the spec's mnemonics in
//! the doc comments so either tree can be grepped. Every bit Linux reads or
//! writes is present.

use hw::bitfield;

// ---------------------------------------------------------------------------
// Generic host control (§3.1)
// ---------------------------------------------------------------------------

hw::regs! {
    /// The HBA's registers (AHCI 1.3.1 §3, `drivers/ata/ahci.h`): the
    /// generic host control block and port 0's register block, which
    /// repeats every [`PORT_STRIDE`] bytes for 32 ports.
    ///
    /// The `PORT_*` constants are port 0's absolute offsets; port `n` is
    /// `PORT_X.at(n, PORT_STRIDE)`, or `PORT_X` through a
    /// [`Window`](hw::Window) at [`port_offset(n)`](port_offset), which
    /// is what the driver does.
    pub map AHCI {
        /// Host Capabilities (`HOST_CAP`, CAP), read-only except `SSS`/`MPS`
        /// which are "HwInit" and written back after a reset.
        HOST_CAP: Cap = 0x00;
        /// Global Host Control (`HOST_CTL`, GHC).
        HOST_CTL: Ghc = 0x04;
        /// Interrupt Status (`HOST_IRQ_STAT`, IS): one RW1C bit per port.
        HOST_IRQ_STAT: u32 = 0x08, unordered;
        /// Ports Implemented (`HOST_PORTS_IMPL`, PI): one bit per implemented port.
        HOST_PORTS_IMPL: u32 = 0x0c;
        /// AHCI Version (`HOST_VERSION`, VS): major in bits 31:16, minor BCD in 15:0.
        HOST_VERSION: u32 = 0x10;
        /// Command Completion Coalescing Control (CCC_CTL).
        HOST_CCC_CTL: CccCtl = 0x14;
        /// Command Completion Coalescing Ports (CCC_PORTS).
        HOST_CCC_PORTS: u32 = 0x18;
        /// Enclosure Management Location (`HOST_EM_LOC`): buffer size in dwords
        /// (bits 15:0) and offset in dwords (bits 31:16).
        HOST_EM_LOC: u32 = 0x1c;
        /// Enclosure Management Control (`HOST_EM_CTL`).
        HOST_EM_CTL: EmCtl = 0x20;
        /// Host Capabilities Extended (`HOST_CAP2`, CAP2); only defined for AHCI
        /// 1.2 and later (`ahci_save_initial_config()` reads it only then).
        HOST_CAP2: Cap2 = 0x24;
        /// BIOS/OS Handoff Control and Status (BOHC), §10.6.3. Only present when
        /// `CAP2.BOH` is set.
        HOST_BOHC: Bohc = 0x28;

        /// Command List Base Address (`PORT_LST_ADDR`, PxCLB), 1 KiB aligned.
        PORT_LST_ADDR: u32 = PORT_BASE, array(MAX_PORTS, PORT_STRIDE);
        /// Command List Base Address Upper 32 bits (`PORT_LST_ADDR_HI`, PxCLBU).
        PORT_LST_ADDR_HI: u32 = PORT_BASE + 0x04, array(MAX_PORTS, PORT_STRIDE);
        /// FIS Base Address (`PORT_FIS_ADDR`, PxFB), 256 B aligned.
        PORT_FIS_ADDR: u32 = PORT_BASE + 0x08, array(MAX_PORTS, PORT_STRIDE);
        /// FIS Base Address Upper 32 bits (`PORT_FIS_ADDR_HI`, PxFBU).
        PORT_FIS_ADDR_HI: u32 = PORT_BASE + 0x0c, array(MAX_PORTS, PORT_STRIDE);
        /// Interrupt Status (`PORT_IRQ_STAT`, PxIS), RW1C.
        PORT_IRQ_STAT: PortIrq = PORT_BASE + 0x10, array(MAX_PORTS, PORT_STRIDE), unordered;
        /// Interrupt Enable (`PORT_IRQ_MASK`, PxIE); same layout as PxIS.
        PORT_IRQ_MASK: PortIrq = PORT_BASE + 0x14, array(MAX_PORTS, PORT_STRIDE), unordered;
        /// Command and Status (`PORT_CMD`, PxCMD).
        PORT_CMD: PortCmd = PORT_BASE + 0x18, array(MAX_PORTS, PORT_STRIDE);
        /// Task File Data (`PORT_TFDATA`, PxTFD): status in bits 7:0, error in 15:8.
        PORT_TFDATA: Tfd = PORT_BASE + 0x20, array(MAX_PORTS, PORT_STRIDE);
        /// Signature (`PORT_SIG`, PxSIG): the first D2H Register FIS's
        /// nsect/lbal/lbam/lbah.
        PORT_SIG: u32 = PORT_BASE + 0x24, array(MAX_PORTS, PORT_STRIDE);
        /// SATA Status (`PORT_SCR_STAT`, PxSSTS = SStatus).
        PORT_SCR_STAT: SStatus = PORT_BASE + 0x28, array(MAX_PORTS, PORT_STRIDE);
        /// SATA Control (`PORT_SCR_CTL`, PxSCTL = SControl).
        PORT_SCR_CTL: SControl = PORT_BASE + 0x2c, array(MAX_PORTS, PORT_STRIDE);
        /// SATA Error (`PORT_SCR_ERR`, PxSERR = SError), RW1C.
        PORT_SCR_ERR: SError = PORT_BASE + 0x30, array(MAX_PORTS, PORT_STRIDE), unordered;
        /// SATA Active (`PORT_SCR_ACT`, PxSACT): write sets, device completions
        /// clear.
        PORT_SCR_ACT: u32 = PORT_BASE + 0x34, array(MAX_PORTS, PORT_STRIDE);
        /// Command Issue (`PORT_CMD_ISSUE`, PxCI): write sets, HBA clears.
        PORT_CMD_ISSUE: u32 = PORT_BASE + 0x38, array(MAX_PORTS, PORT_STRIDE);
        /// SATA Notification (`PORT_SCR_NTF`, PxSNTF), RW1C, one bit per PMP port.
        PORT_SCR_NTF: u32 = PORT_BASE + 0x3c, array(MAX_PORTS, PORT_STRIDE), unordered;
        /// FIS-based Switching Control (`PORT_FBS`, PxFBS).
        PORT_FBS: PortFbs = PORT_BASE + 0x40, array(MAX_PORTS, PORT_STRIDE);
        /// Device Sleep (`PORT_DEVSLP`, PxDEVSLP).
        PORT_DEVSLP: PortDevslp = PORT_BASE + 0x44, array(MAX_PORTS, PORT_STRIDE);
    }
}

/// Size of the generic host control block.
pub const HOST_REGS_SIZE: usize = 0x2c;
/// Offset of port 0's register block (`ahci_port_base()`: `0x100`).
pub const PORT_BASE: usize = 0x100;
/// Stride between port register blocks (`0x80`).
pub const PORT_STRIDE: usize = 0x80;
/// Maximum number of ports an HBA can implement (`AHCI_MAX_PORTS`).
pub const MAX_PORTS: usize = 32;
/// Size of the whole register region when all 32 ports are implemented.
pub const ABAR_SIZE: usize = PORT_BASE + MAX_PORTS * PORT_STRIDE;

/// Byte offset of port `n`'s register block (`__ahci_port_base()`).
#[must_use]
#[inline(always)]
pub const fn port_base(n: usize) -> usize {
    PORT_BASE + n * PORT_STRIDE
}

/// Offset of port `n`'s register block from port 0's: the base of the
/// [`Window`](hw::Window) through which the `PORT_*` constants (port 0's
/// offsets) address port `n`.
#[must_use]
#[inline(always)]
pub const fn port_offset(n: usize) -> usize {
    n * PORT_STRIDE
}

/// `VS` value for AHCI version `major.minor` (minor is BCD: 1.3.1 is
/// `0x0001_0301`).
#[must_use]
pub const fn version(major: u16, minor: u16) -> u32 {
    ((major as u32) << 16) | minor as u32
}

/// `VS` for AHCI 1.2, the first version with `CAP2`
/// (`ahci_save_initial_config()`: `(vers >> 16) > 1 || ... >= 0x200`).
pub const VERSION_1_2: u32 = version(1, 0x0200);
/// `VS` for AHCI 1.3: `PI` is mandatory from here
/// (`ahci_save_initial_config()`: "fabricate port_map ... for < AHCI 1.3").
pub const VERSION_1_3: u32 = version(1, 0x0300);

bitfield! {
    /// Host Capabilities (CAP), §3.1.1.
    pub struct Cap(u32) {
        /// Number of Ports, 0's based (`ahci_nr_ports()` adds one).
        NP: [0..5],
        /// Supports External SATA (`HOST_CAP_SXS`).
        SXS: [5],
        /// Enclosure Management Supported (`HOST_CAP_EMS`).
        EMS: [6],
        /// Command Completion Coalescing Supported (`HOST_CAP_CCC`).
        CCCS: [7],
        /// Number of Command Slots, 0's based: slots per port minus one.
        NCS: [8..13],
        /// Partial State Capable (`HOST_CAP_PART`).
        PSC: [13],
        /// Slumber State Capable (`HOST_CAP_SSC`).
        SSC: [14],
        /// PIO Multiple DRQ Block (`HOST_CAP_PIO_MULTI`).
        PMD: [15],
        /// FIS-based Switching Supported (`HOST_CAP_FBS`).
        FBSS: [16],
        /// Supports Port Multiplier (`HOST_CAP_PMP`).
        SPM: [17],
        /// Supports AHCI mode only (`HOST_CAP_ONLY`): `GHC.AE` is read-only 1.
        SAM: [18],
        /// Interface Speed Support: 1 = Gen1, 2 = Gen2, 3 = Gen3.
        ISS: [20..24],
        /// Supports Command List Override (`HOST_CAP_CLO`).
        SCLO: [24],
        /// Supports Activity LED (`HOST_CAP_LED`).
        SAL: [25],
        /// Supports Aggressive Link Power Management (`HOST_CAP_ALPM`).
        SALP: [26],
        /// Supports Staggered Spin-up (`HOST_CAP_SSS`).
        SSS: [27],
        /// Supports Mechanical Presence Switch (`HOST_CAP_MPS`).
        SMPS: [28],
        /// Supports SNotification Register (`HOST_CAP_SNTF`).
        SSNTF: [29],
        /// Supports Native Command Queuing (`HOST_CAP_NCQ`).
        SNCQ: [30],
        /// Supports 64-bit Addressing (`HOST_CAP_64`).
        S64A: [31],
    }
}

impl Cap {
    /// Number of ports the HBA says it has (`ahci_nr_ports()`).
    #[must_use]
    pub const fn nr_ports(self) -> u32 {
        (self.0 & 0x1f) + 1
    }
    /// Command slots per port (`CAP.NCS + 1`), 1..=32.
    #[must_use]
    pub fn nr_cmd_slots(self) -> u32 {
        self.get(Self::NCS) + 1
    }
}

bitfield! {
    /// Global Host Control (GHC), §3.1.2.
    pub struct Ghc(u32) {
        /// HBA Reset (`HOST_RESET`): write 1 to reset, self-clearing.
        HR: [0],
        /// Interrupt Enable (`HOST_IRQ_EN`).
        IE: [1],
        /// MSI Revert to Single Message (`HOST_MRSM`), read-only.
        MRSM: [2],
        /// AHCI Enable (`HOST_AHCI_EN`): must be set before any other
        /// AHCI register is used.
        AE: [31],
    }
}

bitfield! {
    /// Host Capabilities Extended (CAP2), §3.1.9.
    pub struct Cap2(u32) {
        /// BIOS/OS Handoff (`HOST_CAP2_BOH`).
        BOH: [0],
        /// NVMHCI Present (`HOST_CAP2_NVMHCI`).
        NVMP: [1],
        /// Automatic Partial to Slumber Transitions (`HOST_CAP2_APST`).
        APST: [2],
        /// Supports Device Sleep (`HOST_CAP2_SDS`).
        SDS: [3],
        /// Supports Aggressive Device Sleep Management (`HOST_CAP2_SADM`).
        SADM: [4],
        /// DevSleep Entrance from Slumber Only (`HOST_CAP2_DESO`).
        DESO: [5],
    }
}

bitfield! {
    /// BIOS/OS Handoff Control and Status (BOHC), §3.1.10.
    pub struct Bohc(u32) {
        /// BIOS Owned Semaphore.
        BOS: [0],
        /// OS Owned Semaphore.
        OOS: [1],
        /// SMI on OS Ownership Change Enable.
        SOOE: [2],
        /// OS Ownership Change (RW1C).
        OOC: [3],
        /// BIOS Busy: BIOS is cleaning up and needs more than 25 ms.
        BB: [4],
    }
}

bitfield! {
    /// Command Completion Coalescing Control (CCC_CTL), §3.1.6.
    pub struct CccCtl(u32) {
        /// Enable.
        EN: [0],
        /// Interrupt: which port bit of `IS` the CCC interrupt uses.
        INT: [3..8],
        /// Command Completions before an interrupt.
        CC: [8..16],
        /// Timeout Value in 1 ms units.
        TV: [16..32],
    }
}

bitfield! {
    /// Enclosure Management Control (EM_CTL), §3.1.8.
    pub struct EmCtl(u32) {
        /// Message Received (`EM_CTL_MR`), RW1C.
        MR: [0],
        /// Transmit Message (`EM_CTL_TM`).
        TM: [8],
        /// Reset (`EM_CTL_RST`).
        RST: [9],
        /// LED Message Types supported (`EM_CTL_LED`).
        LED: [16],
        /// SAF-TE messages (`EM_CTL_SAFTE`).
        SAFTE: [17],
        /// SES-2 messages (`EM_CTL_SES`).
        SES: [18],
        /// SGPIO messages (`EM_CTL_SGPIO`).
        SGPIO: [19],
        /// Single Message Buffer (`EM_CTL_SMB`).
        SMB: [24],
        /// Transmit Only (`EM_CTL_XMT`).
        XMT: [25],
        /// Activity LED Hardware Driven (`EM_CTL_ALHD`).
        ALHD: [26],
        /// Port Multiplier Support.
        PM: [27],
    }
}

bitfield! {
    /// Port Interrupt Status / Enable (PxIS / PxIE), §3.3.5 and §3.3.6.
    pub struct PortIrq(u32) {
        /// Device to Host Register FIS received (`PORT_IRQ_D2H_REG_FIS`).
        DHRS: [0],
        /// PIO Setup FIS received (`PORT_IRQ_PIOS_FIS`).
        PSS: [1],
        /// DMA Setup FIS received (`PORT_IRQ_DMAS_FIS`).
        DSS: [2],
        /// Set Device Bits FIS received (`PORT_IRQ_SDB_FIS`).
        SDBS: [3],
        /// Unknown FIS received (`PORT_IRQ_UNK_FIS`).
        UFS: [4],
        /// Descriptor Processed (`PORT_IRQ_SG_DONE`).
        DPS: [5],
        /// Port Connect Change Status (`PORT_IRQ_CONNECT`).
        PCS: [6],
        /// Device Mechanical Presence Status (`PORT_IRQ_DMPS`).
        DMPS: [7],
        /// PhyRdy Change Status (`PORT_IRQ_PHYRDY`).
        PRCS: [22],
        /// Incorrect Port Multiplier Status (`PORT_IRQ_BAD_PMP`).
        IPMS: [23],
        /// Overflow Status (`PORT_IRQ_OVERFLOW`).
        OFS: [24],
        /// Interface Non-fatal Error Status (`PORT_IRQ_IF_NONFATAL`).
        INFS: [26],
        /// Interface Fatal Error Status (`PORT_IRQ_IF_ERR`).
        IFS: [27],
        /// Host Bus Data Error Status (`PORT_IRQ_HBUS_DATA_ERR`).
        HBDS: [28],
        /// Host Bus Fatal Error Status (`PORT_IRQ_HBUS_ERR`).
        HBFS: [29],
        /// Task File Error Status (`PORT_IRQ_TF_ERR`).
        TFES: [30],
        /// Cold Port Detect Status (`PORT_IRQ_COLD_PRES`).
        CPDS: [31],
    }
}

impl PortIrq {
    /// Conditions on which Linux freezes the port (`PORT_IRQ_FREEZE`):
    /// host bus fatal, interface fatal, connect change, PhyRdy change,
    /// unknown FIS, bad PMP.
    pub const FREEZE: Self = Self(
        1 << 29 /* HBFS */
            | 1 << 27 /* IFS */
            | 1 << 6 /* PCS */
            | 1 << 22 /* PRCS */
            | 1 << 4 /* UFS */
            | 1 << 23, /* IPMS */
    );
    /// Every error condition (`PORT_IRQ_ERROR`): `FREEZE` plus task file
    /// error and host bus data error.
    pub const ERROR: Self = Self(Self::FREEZE.0 | 1 << 30 | 1 << 28);
    /// Interrupts Linux enables on a port (`DEF_PORT_IRQ`): every error
    /// plus the five FIS-received / descriptor-processed bits.
    pub const DEFAULT: Self = Self(Self::ERROR.0 | 1 << 5 | 1 << 3 | 1 << 2 | 1 << 1 | 1);

    /// Is any `PORT_IRQ_ERROR` bit set?
    #[inline(always)]
    #[must_use]
    pub const fn has_error(self) -> bool {
        self.0 & Self::ERROR.0 != 0
    }
    /// Is any `PORT_IRQ_FREEZE` bit set?
    #[inline(always)]
    #[must_use]
    pub const fn needs_freeze(self) -> bool {
        self.0 & Self::FREEZE.0 != 0
    }
    /// Bitwise and with a mask, for `PxIS & PxIE`.
    #[inline(always)]
    #[must_use]
    pub const fn masked(self, mask: Self) -> Self {
        Self(self.0 & mask.0)
    }
}

bitfield! {
    /// Port Command and Status (PxCMD), §3.3.7.
    pub struct PortCmd(u32) {
        /// Start (`PORT_CMD_START`): process the command list.
        ST: [0],
        /// Spin-Up Device (`PORT_CMD_SPIN_UP`); only writable with `CAP.SSS`.
        SUD: [1],
        /// Power On Device (`PORT_CMD_POWER_ON`).
        POD: [2],
        /// Command List Override (`PORT_CMD_CLO`): clear BSY/DRQ in PxTFD.
        CLO: [3],
        /// FIS Receive Enable (`PORT_CMD_FIS_RX`).
        FRE: [4],
        /// Current Command Slot, read-only.
        CCS: [8..13],
        /// Mechanical Presence Switch State.
        MPSS: [13],
        /// FIS Receive Running (`PORT_CMD_FIS_ON`), read-only.
        FR: [14],
        /// Command List Running (`PORT_CMD_LIST_ON`), read-only.
        CR: [15],
        /// Cold Presence State.
        CPS: [16],
        /// Port Multiplier Attached (`PORT_CMD_PMP`).
        PMA: [17],
        /// Hot Plug Capable Port (`PORT_CMD_HPCP`).
        HPCP: [18],
        /// Mechanical Presence Switch Attached (`PORT_CMD_MPSP`).
        MPSP: [19],
        /// Cold Presence Detection (`PORT_CMD_CPD`).
        CPD: [20],
        /// External SATA Port (`PORT_CMD_ESP`).
        ESP: [21],
        /// FIS-based Switching Capable Port (`PORT_CMD_FBSCP`).
        FBSCP: [22],
        /// Automatic Partial to Slumber Transitions Enabled.
        APSTE: [23],
        /// Device is ATAPI (`PORT_CMD_ATAPI`): drive the activity LED
        /// differently.
        ATAPI: [24],
        /// Drive LED on ATAPI Enable.
        DLAE: [25],
        /// Aggressive Link Power Management Enable (`PORT_CMD_ALPE`).
        ALPE: [26],
        /// Aggressive Slumber / Partial (`PORT_CMD_ASP`): 1 = Slumber.
        ASP: [27],
        /// Interface Communication Control (`PORT_CMD_ICC_*`).
        ICC: [28..32],
    }
}

impl PortCmd {
    /// The capability bits of PxCMD that are HwInit and preserved across a
    /// reset (`PORT_CMD_CAP`: HPCP, MPSP, CPD, ESP, FBSCP).
    pub const CAP_MASK: u32 = 1 << 18 | 1 << 19 | 1 << 20 | 1 << 21 | 1 << 22;
    /// `ICC` value: no-op / idle.
    pub const ICC_IDLE: u32 = 0x0;
    /// `ICC` value: put the interface into Active (`PORT_CMD_ICC_ACTIVE`).
    pub const ICC_ACTIVE: u32 = 0x1;
    /// `ICC` value: Partial (`PORT_CMD_ICC_PARTIAL`).
    pub const ICC_PARTIAL: u32 = 0x2;
    /// `ICC` value: Slumber (`PORT_CMD_ICC_SLUMBER`).
    pub const ICC_SLUMBER: u32 = 0x6;
    /// `ICC` value: DevSleep.
    pub const ICC_DEVSLEEP: u32 = 0x8;
}

bitfield! {
    /// Port Task File Data (PxTFD), §3.3.8: a copy of the last status and
    /// error registers the device sent.
    pub struct Tfd(u32) {
        /// Status register (`ATA_BUSY`, `ATA_DRDY`, `ATA_DRQ`, `ATA_ERR` ...).
        STS: [0..8],
        /// Error register.
        ERR: [8..16],
    }
}

impl Tfd {
    /// The status byte, as `ahci_check_ready()` reads it.
    #[inline(always)]
    #[must_use]
    pub const fn status(self) -> u8 {
        self.0 as u8
    }
    /// The error byte.
    #[inline(always)]
    #[must_use]
    pub const fn error(self) -> u8 {
        (self.0 >> 8) as u8
    }
}

bitfield! {
    /// SATA Status (PxSSTS = SStatus), §3.3.10; SATA 3.x SCR0.
    pub struct SStatus(u32) {
        /// Device Detection: 0 none, 1 presence but no comm, 3 established,
        /// 4 PHY offline.
        DET: [0..4],
        /// Current Interface Speed: 1 Gen1, 2 Gen2, 3 Gen3.
        SPD: [4..8],
        /// Interface Power Management: 1 active, 2 partial, 6 slumber, 8 DevSleep.
        IPM: [8..12],
    }
}

impl SStatus {
    /// `DET`: no device, no PHY communication.
    pub const DET_NONE: u32 = 0;
    /// `DET`: device presence detected, PHY communication not established.
    pub const DET_PRESENT: u32 = 1;
    /// `DET`: device present and communication established.
    pub const DET_ONLINE: u32 = 3;
    /// `DET`: PHY in offline mode.
    pub const DET_OFFLINE: u32 = 4;

    /// Linux `ata_sstatus_online()`: `DET == 3`.
    #[inline(always)]
    #[must_use]
    pub const fn is_online(self) -> bool {
        self.0 & 0xf == Self::DET_ONLINE
    }
}

bitfield! {
    /// SATA Control (PxSCTL = SControl), §3.3.11; SATA 3.x SCR2.
    pub struct SControl(u32) {
        /// Device Detection Initialization: 1 = COMRESET, 4 = disable PHY.
        DET: [0..4],
        /// Speed Allowed: 0 no limit, 1 Gen1, 2 Gen2, 3 Gen3.
        SPD: [4..8],
        /// Interface Power Management Transitions Allowed: bit 0 disallows
        /// Partial, bit 1 Slumber, bit 2 DevSleep.
        IPM: [8..12],
        /// Select Power Management (SPM), SATA 3.x: 4 = transition to active.
        SPM: [12..16],
        /// Port Multiplier Port (for SCR writes through a PMP).
        PMP: [16..20],
    }
}

impl SControl {
    /// `DET`: no action.
    pub const DET_NONE: u32 = 0;
    /// `DET`: hold COMRESET.
    pub const DET_COMRESET: u32 = 1;
    /// `DET`: disable the PHY (listen mode off).
    pub const DET_DISABLE: u32 = 4;
    /// `IPM`: disallow Partial, Slumber and DevSleep.
    pub const IPM_DISABLE_ALL: u32 = 0x7;
}

bitfield! {
    /// SATA Error (PxSERR = SError), §3.3.12; SATA 3.x SCR1. Bits 15:0
    /// are `ERR`, 31:16 `DIAG`. Linux `SERR_*`.
    pub struct SError(u32) {
        /// Recovered Data Integrity Error (`SERR_DATA_RECOVERED`).
        ERR_I: [0],
        /// Recovered Communications Error (`SERR_COMM_RECOVERED`).
        ERR_M: [1],
        /// Transient Data Integrity Error (`SERR_DATA`).
        ERR_T: [8],
        /// Persistent Communication or Data Integrity Error (`SERR_PERSISTENT`).
        ERR_C: [9],
        /// Protocol Error (`SERR_PROTOCOL`).
        ERR_P: [10],
        /// Internal Error (`SERR_INTERNAL`).
        ERR_E: [11],
        /// PhyRdy Change (`SERR_PHYRDY_CHG`).
        DIAG_N: [16],
        /// Phy Internal Error (`SERR_PHY_INT_ERR`).
        DIAG_I: [17],
        /// Comm Wake (`SERR_COMM_WAKE`).
        DIAG_W: [18],
        /// 10B to 8B Decode Error (`SERR_10B_8B_ERR`).
        DIAG_B: [19],
        /// Disparity Error (`SERR_DISPARITY`).
        DIAG_D: [20],
        /// CRC Error (`SERR_CRC`).
        DIAG_C: [21],
        /// Handshake Error (`SERR_HANDSHAKE`).
        DIAG_H: [22],
        /// Link Sequence Error (`SERR_LINK_SEQ_ERR`).
        DIAG_S: [23],
        /// Transport state Transition Error (`SERR_TRANS_ST_ERROR`).
        DIAG_T: [24],
        /// Unknown FIS Type (`SERR_UNRECOG_FIS`).
        DIAG_F: [25],
        /// Exchanged (`SERR_DEV_XCHG`): a COMINIT was received.
        DIAG_X: [26],
    }
}

impl SError {
    /// `SERR_PHYRDY_CHG` as a mask, written to clear it.
    pub const PHYRDY_CHG: Self = Self(1 << 16);
    /// `SERR_INTERNAL` as a mask.
    pub const INTERNAL: Self = Self(1 << 11);
    /// Linux `ata_eh_analyze_serror()` hotplug mask for host links:
    /// `SERR_PHYRDY_CHG | SERR_DEV_XCHG`.
    pub const HOTPLUG: Self = Self(1 << 16 | 1 << 26);
    /// Bits `ata_eh_analyze_serror()` treats as an ATA bus error:
    /// `SERR_PERSISTENT | SERR_DATA`.
    pub const ATA_BUS: Self = Self(1 << 9 | 1 << 8);
}

bitfield! {
    /// FIS-based Switching Control (PxFBS), §3.3.16.
    pub struct PortFbs(u32) {
        /// Enable (`PORT_FBS_EN`).
        EN: [0],
        /// Device Error Clear (`PORT_FBS_DEC`).
        DEC: [1],
        /// Single Device Error (`PORT_FBS_SDE`).
        SDE: [2],
        /// Device To Issue (`PORT_FBS_DEV_*`).
        DEV: [8..12],
        /// Active Device Optimization (`PORT_FBS_ADO_OFFSET`).
        ADO: [12..16],
        /// Device With Error (`PORT_FBS_DWE_OFFSET`).
        DWE: [16..20],
    }
}

bitfield! {
    /// Device Sleep (PxDEVSLP), §3.3.17.
    pub struct PortDevslp(u32) {
        /// Aggressive Device Sleep Enable (`PORT_DEVSLP_ADSE`).
        ADSE: [0],
        /// Device Sleep Present (`PORT_DEVSLP_DSP`).
        DSP: [1],
        /// Device Sleep Exit Timeout, ms (`PORT_DEVSLP_DETO_OFFSET`).
        DETO: [2..10],
        /// Minimum Device Sleep Assertion Time, ms (`PORT_DEVSLP_MDAT_OFFSET`).
        MDAT: [10..15],
        /// Device Sleep Idle Timeout (`PORT_DEVSLP_DITO_OFFSET`).
        DITO: [15..25],
        /// DITO Multiplier (`PORT_DEVSLP_DM_OFFSET`).
        DM: [25..29],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_match_ahci_h() {
        assert_eq!(HOST_CAP.offset, 0x00);
        assert_eq!(HOST_CTL.offset, 0x04);
        assert_eq!(HOST_IRQ_STAT.offset, 0x08);
        assert_eq!(HOST_PORTS_IMPL.offset, 0x0c);
        assert_eq!(HOST_VERSION.offset, 0x10);
        assert_eq!(HOST_EM_LOC.offset, 0x1c);
        assert_eq!(HOST_EM_CTL.offset, 0x20);
        assert_eq!(HOST_CAP2.offset, 0x24);
        assert_eq!(HOST_BOHC.offset, 0x28);
        assert_eq!(port_base(0), 0x100);
        assert_eq!(port_base(31), 0x100 + 31 * 0x80);
        assert_eq!(ABAR_SIZE, 0x1100);
        assert_eq!(PORT_CMD_ISSUE.offset - PORT_BASE, 0x38);
        assert_eq!(PORT_SCR_STAT.offset - PORT_BASE, 0x28);
        assert_eq!(PORT_DEVSLP.offset - PORT_BASE, 0x44);
        assert_eq!(PORT_CMD.at(3, PORT_STRIDE).offset, port_base(3) + 0x18);
        assert_eq!(port_base(5), PORT_BASE + port_offset(5));
        let hit = hw::regmap::lookup(AHCI, port_base(2) + 0x38).unwrap();
        assert_eq!((hit.reg.name, hit.index), ("PORT_CMD_ISSUE", 2));
        assert!(
            !hw::regmap::lookup(AHCI, port_base(2) + 0x10)
                .unwrap()
                .reg
                .ordered
        );
    }

    #[test]
    fn linux_bit_constants() {
        assert_eq!(Ghc(0).with(Ghc::HR, 1).raw(), 1);
        assert_eq!(Ghc(0).with(Ghc::IE, 1).raw(), 2);
        assert_eq!(Ghc(0).with(Ghc::AE, 1).raw(), 1 << 31);
        assert_eq!(Cap(0).with(Cap::S64A, 1).raw(), 1 << 31);
        assert_eq!(Cap(0).with(Cap::SNCQ, 1).raw(), 1 << 30);
        assert_eq!(Cap(0).with(Cap::SSS, 1).raw(), 1 << 27);
        assert_eq!(Cap(0).with(Cap::SCLO, 1).raw(), 1 << 24);
        assert_eq!(Cap(0x1f).nr_ports(), 32);
        assert_eq!(Cap(0).with(Cap::NCS, 31).nr_cmd_slots(), 32);
        assert_eq!(PortCmd(0).with(PortCmd::ST, 1).raw(), 1);
        assert_eq!(PortCmd(0).with(PortCmd::FRE, 1).raw(), 1 << 4);
        assert_eq!(PortCmd(0).with(PortCmd::FR, 1).raw(), 1 << 14);
        assert_eq!(PortCmd(0).with(PortCmd::CR, 1).raw(), 1 << 15);
        assert_eq!(
            PortCmd(0).with(PortCmd::ICC, PortCmd::ICC_SLUMBER).raw(),
            0x6 << 28
        );
        assert_eq!(
            PortCmd::CAP_MASK,
            (1 << 18) | (1 << 19) | (1 << 20) | (1 << 21) | (1 << 22)
        );
        // PORT_IRQ_FREEZE / ERROR / DEF_PORT_IRQ from ahci.h
        assert_eq!(
            PortIrq::FREEZE.raw(),
            (1 << 29) | (1 << 27) | (1 << 6) | (1 << 22) | (1 << 4) | (1 << 23)
        );
        assert_eq!(
            PortIrq::ERROR.raw(),
            PortIrq::FREEZE.raw() | (1 << 30) | (1 << 28)
        );
        assert_eq!(PortIrq::DEFAULT.raw(), PortIrq::ERROR.raw() | 0x2f);
        assert!(PortIrq(1 << 30).has_error());
        assert!(!PortIrq(1 << 30).needs_freeze());
        assert!(PortIrq(1 << 27).needs_freeze());
        assert!(!PortIrq(1 << 3).has_error());
        assert_eq!(Tfd(0x0451).status(), 0x51);
        assert_eq!(Tfd(0x0451).error(), 0x04);
        assert!(SStatus(0x133).is_online());
        assert!(!SStatus(0x131).is_online());
        assert_eq!(SError::PHYRDY_CHG.raw(), 1 << 16);
        assert_eq!(SError::INTERNAL.raw(), 1 << 11);
        assert_eq!(SError::HOTPLUG.raw(), (1 << 16) | (1 << 26));
    }
}
