//! The DWC_usb3 register map (Linux `drivers/usb/dwc3/core.h`), names and
//! bit positions as Linux's `#define`s with the `DWC3_` prefix dropped
//! (`DWC3_GCTL` is [`GCTL`], `DWC3_GCTL_CORESOFTRESET` is
//! [`Gctl::CORESOFTRESET`]).
//!
//! Offsets are from the start of the controller's register block (BAR 0 of
//! a PCI function, the `reg` window of a platform device), which is where
//! the xHCI capability registers start: the global block is at `0xc100`,
//! the device block at `0xc700`, the OTG block at `0xcc00`
//! (`DWC3_GLOBALS_REGS_START` and friends). Linux maps the global block
//! only and gives `0x0..0x7fff` to `xhci-plat`; here the driver takes the
//! whole block and hands [`XHCI_REGS_START`]`..`[`XHCI_REGS_END`] to the
//! caller in host role.
//!
//! Every register but the endpoint command register, the generic command
//! register and the event buffer address is `unordered`: writing it never
//! hands the controller memory the CPU wrote. `DEPCMD` does (Start and
//! Update Transfer publish TRBs), so the driver fences before it.

use hw::bitfield;

/// `DWC3_XHCI_REGS_START`: the xHCI register window starts the block.
pub const XHCI_REGS_START: usize = 0x0;
/// `DWC3_XHCI_REGS_END`: last byte of the xHCI register window.
pub const XHCI_REGS_END: usize = 0x7fff;
/// `DWC3_GLOBALS_REGS_START`.
pub const GLOBALS_REGS_START: usize = 0xc100;
/// `DWC3_DEVICE_REGS_START`.
pub const DEVICE_REGS_START: usize = 0xc700;
/// `DWC3_OTG_REGS_START`.
pub const OTG_REGS_START: usize = 0xcc00;
/// Size of the whole register block a caller maps (through `DWC3_OTG_REGS_END`
/// and the link-layer `LLUCTL` registers).
pub const REGS_SIZE: usize = 0x1_0000;

/// `DWC3_GSNPSID_MASK` >> 16 for DWC_usb3: `"U3"`.
pub const DWC3_IP: u16 = 0x5533;
/// DWC_usb31: `"31"`.
pub const DWC31_IP: u16 = 0x3331;
/// DWC_usb32: `"32"`.
pub const DWC32_IP: u16 = 0x3332;
/// DWC_usb4 (`DWC4_IP`), driven as DWC_usb32.
pub const DWC4_IP: u16 = 0x3430;

/// `DWC3_EVENT_BUFFERS_SIZE`: bytes of one event buffer.
pub const EVENT_BUFFERS_SIZE: usize = 4096;
/// `DWC3_ENDPOINTS_NUM`: physical endpoints (direction is bit 0).
pub const ENDPOINTS_NUM: usize = 32;
/// `DWC3_USB2_MAX_PORTS`.
pub const USB2_MAX_PORTS: usize = 15;
/// `DWC3_USB3_MAX_PORTS`.
pub const USB3_MAX_PORTS: usize = 4;

bitfield! {
    /// `DWC3_GSBUSCFG0`: SoC bus configuration (burst types, request info).
    pub struct Gsbuscfg0(u32) {
        /// `DWC3_GSBUSCFG0_INCRBRST_MASK`: the INCRx burst enables.
        INCRBRST: [0..8],
        /// `DWC3_GSBUSCFG0_REQINFO`: AHB-prot / AXI-cache / OCP-ReqInfo.
        REQINFO: [16..32],
    }
}

bitfield! {
    /// `DWC3_GCTL`: global control.
    pub struct Gctl(u32) {
        /// `DWC3_GCTL_DSBLCLKGTNG`: disable clock gating.
        DSBLCLKGTNG: [0],
        /// `DWC3_GCTL_GBLHIBERNATIONEN`.
        GBLHIBERNATIONEN: [1],
        /// `DWC3_GCTL_U2EXIT_LFPS`.
        U2EXIT_LFPS: [2],
        /// `DWC3_GCTL_DISSCRAMBLE`.
        DISSCRAMBLE: [3],
        /// `DWC3_GCTL_SCALEDOWN(n)`.
        SCALEDOWN: [4..6],
        /// `DWC3_GCTL_RAMCLKSEL(x)`.
        RAMCLKSEL: [6..8],
        /// `DWC3_GCTL_SOFITPSYNC`.
        SOFITPSYNC: [10],
        /// `DWC3_GCTL_CORESOFTRESET`.
        CORESOFTRESET: [11],
        /// `DWC3_GCTL_PRTCAPDIR(n)`: port capability direction (role).
        PRTCAPDIR: [12..14],
        /// `DWC3_GCTL_U2RSTECN`.
        U2RSTECN: [16],
        /// `DWC3_GCTL_PWRDNSCALE(n)`.
        PWRDNSCALE: [19..32],
    }
}

/// `DWC3_GCTL_PRTCAP_HOST`.
pub const GCTL_PRTCAP_HOST: u32 = 1;
/// `DWC3_GCTL_PRTCAP_DEVICE`.
pub const GCTL_PRTCAP_DEVICE: u32 = 2;
/// `DWC3_GCTL_PRTCAP_OTG`.
pub const GCTL_PRTCAP_OTG: u32 = 3;

bitfield! {
    /// `DWC3_GUCTL1`.
    pub struct Guctl1(u32) {
        /// `DWC3_GUCTL1_RESUME_OPMODE_HS_HOST`.
        RESUME_OPMODE_HS_HOST: [10],
        /// `DWC3_GUCTL1_PARKMODE_DISABLE_HS`.
        PARKMODE_DISABLE_HS: [16],
        /// `DWC3_GUCTL1_PARKMODE_DISABLE_SS`.
        PARKMODE_DISABLE_SS: [17],
        /// `DWC3_GUCTL1_DEV_L1_EXIT_BY_HW`.
        DEV_L1_EXIT_BY_HW: [24],
        /// `DWC3_GUCTL1_DEV_FORCE_20_CLK_FOR_30_CLK`.
        DEV_FORCE_20_CLK_FOR_30_CLK: [26],
        /// `DWC3_GUCTL1_TX_IPGAP_LINECHECK_DIS`.
        TX_IPGAP_LINECHECK_DIS: [28],
        /// `DWC3_GUCTL1_DEV_DECOUPLE_L1L2_EVT`.
        DEV_DECOUPLE_L1L2_EVT: [31],
    }
}

bitfield! {
    /// `DWC3_GUCTL`.
    pub struct Guctl(u32) {
        /// `DWC3_GUCTL_REFCLKPER_MASK`: reference clock period in ns.
        REFCLKPER: [22..32],
    }
}

bitfield! {
    /// `DWC3_GUCTL2`.
    pub struct Guctl2(u32) {
        /// `DWC3_GUCTL2_RST_ACTBITLATER`: End Transfer completes on CMDACT
        /// (3.10a and later).
        RST_ACTBITLATER: [14],
        /// `DWC3_GUCTL2_LC_TIMER`: the PM timer ECN.
        LC_TIMER: [19],
    }
}

bitfield! {
    /// `DWC3_GUCTL3`.
    pub struct Guctl3(u32) {
        /// `DWC3_GUCTL3_SPLITDISABLE`.
        SPLITDISABLE: [14],
        /// `DWC3_GUCTL3_USB20_RETRY_DISABLE`.
        USB20_RETRY_DISABLE: [16],
    }
}

bitfield! {
    /// `DWC3_GSTS`: global status.
    pub struct Gsts(u32) {
        /// `DWC3_GSTS_CURMOD(n)`: 0 device, 1 host.
        CURMOD: [0..2],
        /// `DWC3_GSTS_BUS_ERR_ADDR_VLD`.
        BUS_ERR_ADDR_VLD: [4],
        /// `DWC3_GSTS_CSR_TIMEOUT`.
        CSR_TIMEOUT: [5],
        /// `DWC3_GSTS_DEVICE_IP`.
        DEVICE_IP: [6],
        /// `DWC3_GSTS_HOST_IP`.
        HOST_IP: [7],
        /// `DWC3_GSTS_OTG_IP`.
        OTG_IP: [10],
    }
}

bitfield! {
    /// `DWC3_GUSB2PHYCFG(n)`: USB 2 PHY configuration.
    pub struct Gusb2phycfg(u32) {
        /// `DWC3_GUSB2PHYCFG_PHYIF`: 0 8-bit, 1 16-bit UTMI+.
        PHYIF: [3],
        /// `DWC3_GUSB2PHYCFG_ULPI_UTMI`: ULPI (1) or UTMI+ (0).
        ULPI_UTMI: [4],
        /// `DWC3_GUSB2PHYCFG_SUSPHY`: suspend the USB 2 PHY.
        SUSPHY: [6],
        /// `DWC3_GUSB2PHYCFG_ENBLSLPM`: enable utmi_sleep_n / l1_suspend_n.
        ENBLSLPM: [8],
        /// `DWC3_GUSB2PHYCFG_XCVRDLY`: transceiver delay.
        XCVRDLY: [9],
        /// `DWC3_GUSB2PHYCFG_USBTRDTIM`: USB 2 turnaround time.
        USBTRDTIM: [10..14],
        /// `DWC3_GUSB2PHYCFG_ULPIEXTVBUSDRV`.
        ULPIEXTVBUSDRV: [17],
        /// `DWC3_GUSB2PHYCFG_U2_FREECLK_EXISTS`.
        U2_FREECLK_EXISTS: [30],
        /// `DWC3_GUSB2PHYCFG_PHYSOFTRST`.
        PHYSOFTRST: [31],
    }
}

/// `USBTRDTIM_UTMI_8_BIT`.
pub const USBTRDTIM_UTMI_8_BIT: u32 = 9;
/// `USBTRDTIM_UTMI_16_BIT`.
pub const USBTRDTIM_UTMI_16_BIT: u32 = 5;
/// `UTMI_PHYIF_8_BIT`.
pub const UTMI_PHYIF_8_BIT: u32 = 0;
/// `UTMI_PHYIF_16_BIT`.
pub const UTMI_PHYIF_16_BIT: u32 = 1;

bitfield! {
    /// `DWC3_GUSB3PIPECTL(n)`: USB 3 PIPE control.
    pub struct Gusb3pipectl(u32) {
        /// `DWC3_GUSB3PIPECTL_TX_DEEPH(n)`: transmit de-emphasis.
        TX_DEEPH: [1..3],
        /// `DWC3_GUSB3PIPECTL_RX_DETOPOLL`.
        RX_DETOPOLL: [8],
        /// `DWC3_GUSB3PIPECTL_LFPSFILT`.
        LFPSFILT: [9],
        /// `DWC3_GUSB3PIPECTL_SUSPHY`: suspend the USB 3 PHY.
        SUSPHY: [17],
        /// `DWC3_GUSB3PIPECTL_DEPOCHANGE`.
        DEPOCHANGE: [18],
        /// `DWC3_GUSB3PIPECTL_DEP1P2P3(n)`.
        DEP1P2P3: [19..22],
        /// `DWC3_GUSB3PIPECTL_REQP1P2P3`.
        REQP1P2P3: [24],
        /// `DWC3_GUSB3PIPECTL_UX_EXIT_PX`.
        UX_EXIT_PX: [27],
        /// `DWC3_GUSB3PIPECTL_DISRXDETINP3`.
        DISRXDETINP3: [28],
        /// `DWC3_GUSB3PIPECTL_U2SSINP3OK`.
        U2SSINP3OK: [29],
        /// `DWC3_GUSB3PIPECTL_PHYSOFTRST`.
        PHYSOFTRST: [31],
    }
}

bitfield! {
    /// `DWC3_GEVNTSIZ(n)`: event buffer size and interrupt mask.
    pub struct Gevntsiz(u32) {
        /// `DWC3_GEVNTSIZ_SIZE(n)`: size in bytes.
        SIZE: [0..16],
        /// `DWC3_GEVNTSIZ_INTMASK`: mask the event interrupt.
        INTMASK: [31],
    }
}

bitfield! {
    /// `DWC3_GEVNTCOUNT(n)`: bytes of valid events; writing `n` consumes `n`.
    pub struct Gevntcount(u32) {
        /// `DWC3_GEVNTCOUNT_MASK`: event byte count (a multiple of 4).
        COUNT: [0..16],
        /// `DWC3_GEVNTCOUNT_EHB`: event handler busy (interrupt moderation).
        EHB: [31],
    }
}

bitfield! {
    /// `DWC3_GFLADJ`: frame length adjustment.
    pub struct Gfladj(u32) {
        /// `DWC3_GFLADJ_30MHZ_MASK`.
        FLADJ_30MHZ: [0..6],
        /// `DWC3_GFLADJ_30MHZ_SDBND_SEL`.
        FLADJ_30MHZ_SDBND_SEL: [7],
        /// `DWC3_GFLADJ_REFCLK_FLADJ_MASK`.
        REFCLK_FLADJ: [8..22],
        /// `DWC3_GFLADJ_REFCLK_LPM_SEL`.
        REFCLK_LPM_SEL: [23],
        /// `DWC3_GFLADJ_240MHZDECR`.
        DECR_240MHZ: [24..31],
        /// `DWC3_GFLADJ_240MHZDECR_PLS1`.
        DECR_240MHZ_PLS1: [31],
    }
}

bitfield! {
    /// `DWC3_GRXTHRCFG` (DWC_usb3 layout; DWC_usb31 moves the fields, see
    /// [`GRXTHRCFG31_PKTCNTSEL`] and [`crate::wire::threshold`]).
    pub struct Grxthrcfg(u32) {
        /// `DWC3_GRXTHRCFG_MAXRXBURSTSIZE(n)`.
        MAXRXBURSTSIZE: [19..24],
        /// `DWC3_GRXTHRCFG_RXPKTCNT(n)`.
        RXPKTCNT: [24..28],
        /// `DWC3_GRXTHRCFG_PKTCNTSEL`.
        PKTCNTSEL: [29],
    }
}

/// `DWC31_GRXTHRCFG_PKTCNTSEL`.
pub const GRXTHRCFG31_PKTCNTSEL: u32 = 1 << 26;

bitfield! {
    /// `DWC3_DCFG`: device configuration.
    pub struct Dcfg(u32) {
        /// `DWC3_DCFG_SPEED_MASK`: the speed to connect at.
        SPEED: [0..3],
        /// `DWC3_DCFG_DEVADDR(addr)`.
        DEVADDR: [3..10],
        /// `DWC3_DCFG_NUMP`: packets per ACK TP / burst budget.
        NUMP: [17..22],
        /// `DWC3_DCFG_LPM_CAP`.
        LPM_CAP: [22],
        /// `DWC3_DCFG_IGNSTRMPP`.
        IGNSTRMPP: [23],
        /// `DWC3_DCFG_NUMLANES(n)` (DWC_usb32).
        NUMLANES: [30..32],
    }
}

/// `DWC3_DCFG_HIGHSPEED` / `DWC3_DSTS_HIGHSPEED`.
pub const SPEED_HIGH: u32 = 0;
/// `DWC3_DCFG_FULLSPEED` / `DWC3_DSTS_FULLSPEED`.
pub const SPEED_FULL: u32 = 1;
/// `DWC3_DCFG_SUPERSPEED` / `DWC3_DSTS_SUPERSPEED`.
pub const SPEED_SUPER: u32 = 4;
/// `DWC3_DCFG_SUPERSPEED_PLUS` / `DWC3_DSTS_SUPERSPEED_PLUS`.
pub const SPEED_SUPER_PLUS: u32 = 5;

bitfield! {
    /// `DWC3_DCTL`: device control.
    pub struct Dctl(u32) {
        /// `DWC3_DCTL_TSTCTRL_MASK`: test mode.
        TSTCTRL: [1..5],
        /// `DWC3_DCTL_ULSTCHNGREQ_MASK`: link state change request.
        ULSTCHNGREQ: [5..9],
        /// `DWC3_DCTL_ACCEPTU1ENA`.
        ACCEPTU1ENA: [9],
        /// `DWC3_DCTL_INITU1ENA`.
        INITU1ENA: [10],
        /// `DWC3_DCTL_ACCEPTU2ENA`.
        ACCEPTU2ENA: [11],
        /// `DWC3_DCTL_INITU2ENA`.
        INITU2ENA: [12],
        /// `DWC3_DCTL_CSS`.
        CSS: [16],
        /// `DWC3_DCTL_CRS`.
        CRS: [17],
        /// `DWC3_DCTL_L1_HIBER_EN`.
        L1_HIBER_EN: [18],
        /// `DWC3_DCTL_KEEP_CONNECT`.
        KEEP_CONNECT: [19],
        /// `DWC3_DCTL_NYET_THRES_MASK` (1.94a and later).
        NYET_THRES: [20..24],
        /// `DWC3_DCTL_HIRD_THRES_MASK`.
        HIRD_THRES: [24..29],
        /// `DWC3_DCTL_LSFTRST`.
        LSFTRST: [29],
        /// `DWC3_DCTL_CSFTRST`: core soft reset (device side).
        CSFTRST: [30],
        /// `DWC3_DCTL_RUN_STOP`.
        RUN_STOP: [31],
    }
}

/// `DWC3_DCTL_TRGTULST_MASK` (1.87a and earlier: target link state; the
/// bits are `CRS`, `L1_HIBER_EN`, `KEEP_CONNECT` and `NYET_THRES` on later
/// cores, so it is not a [`Dctl`] field).
pub const DCTL_TRGTULST_MASK: u32 = 0x0f << 17;
/// `DWC3_DCTL_TRGTULST_RX_DET`.
pub const DCTL_TRGTULST_RX_DET: u32 = 5 << 17;
/// `DWC3_DCTL_APPL1RES` (inside `NYET_THRES` on later cores).
pub const DCTL_APPL1RES: u32 = 1 << 23;

bitfield! {
    /// `DWC3_DEVTEN`: device event enables.
    pub struct Devten(u32) {
        /// `DWC3_DEVTEN_DISCONNEVTEN`.
        DISCONNEVTEN: [0],
        /// `DWC3_DEVTEN_USBRSTEN`.
        USBRSTEN: [1],
        /// `DWC3_DEVTEN_CONNECTDONEEN`.
        CONNECTDONEEN: [2],
        /// `DWC3_DEVTEN_ULSTCNGEN`.
        ULSTCNGEN: [3],
        /// `DWC3_DEVTEN_WKUPEVTEN`.
        WKUPEVTEN: [4],
        /// `DWC3_DEVTEN_HIBERNATIONREQEVTEN`.
        HIBERNATIONREQEVTEN: [5],
        /// `DWC3_DEVTEN_U3L2L1SUSPEN` (EOPF before 2.30a).
        U3L2L1SUSPEN: [6],
        /// `DWC3_DEVTEN_SOFEN`.
        SOFEN: [7],
        /// `DWC3_DEVTEN_ERRTICERREN`.
        ERRTICERREN: [9],
        /// `DWC3_DEVTEN_CMDCMPLTEN`.
        CMDCMPLTEN: [10],
        /// `DWC3_DEVTEN_EVNTOVERFLOWEN`.
        EVNTOVERFLOWEN: [11],
        /// `DWC3_DEVTEN_VNDRDEVTSTRCVEDEN`.
        VNDRDEVTSTRCVEDEN: [12],
    }
}

bitfield! {
    /// `DWC3_DSTS`: device status.
    pub struct Dsts(u32) {
        /// `DWC3_DSTS_CONNECTSPD`: the speed connected at.
        CONNECTSPD: [0..3],
        /// `DWC3_DSTS_SOFFN_MASK`: (micro)frame number.
        SOFFN: [3..17],
        /// `DWC3_DSTS_RXFIFOEMPTY`.
        RXFIFOEMPTY: [17],
        /// `DWC3_DSTS_USBLNKST_MASK`: link state.
        USBLNKST: [18..22],
        /// `DWC3_DSTS_DEVCTRLHLT`: the device controller is halted.
        DEVCTRLHLT: [22],
        /// `DWC3_DSTS_COREIDLE`.
        COREIDLE: [23],
        /// `DWC3_DSTS_SSS` (`PWRUPREQ` before 1.94a).
        SSS: [24],
        /// `DWC3_DSTS_RSS`.
        RSS: [25],
        /// `DWC3_DSTS_DCNRD`.
        DCNRD: [29],
        /// `DWC3_DSTS_CONNLANES(n)` (DWC_usb32).
        CONNLANES: [30..32],
    }
}

bitfield! {
    /// `DWC3_DGCMD`: device generic command.
    pub struct Dgcmd(u32) {
        /// The command (`DWC3_DGCMD_SET_PERIODIC_PAR`, ...).
        CMD: [0..8],
        /// `DWC3_DGCMD_CMDIOC`.
        CMDIOC: [8],
        /// `DWC3_DGCMD_CMDACT`.
        CMDACT: [10],
        /// `DWC3_DGCMD_STATUS(n)`.
        STATUS: [12..16],
    }
}

bitfield! {
    /// `DWC3_DEPCMD(n)`: device endpoint command.
    pub struct Depcmd(u32) {
        /// `DWC3_DEPCMD_CMD(x)`: the command type.
        CMD: [0..4],
        /// `DWC3_DEPCMD_CMDIOC`: raise a Command Complete event.
        CMDIOC: [8],
        /// `DWC3_DEPCMD_CMDACT`: set to issue, cleared by the controller.
        CMDACT: [10],
        /// `DWC3_DEPCMD_HIPRI_FORCERM` / `DWC3_DEPCMD_CLEARPENDIN`.
        HIPRI_FORCERM: [11],
        /// `DWC3_DEPCMD_STATUS(x)`.
        STATUS: [12..16],
        /// `DWC3_DEPCMD_PARAM(x)`: resource index, stream id or frame.
        PARAM: [16..32],
    }
}

bitfield! {
    /// `DWC3_OCFG`: OTG configuration.
    pub struct Ocfg(u32) {
        /// `DWC3_OCFG_SRPCAP`.
        SRPCAP: [0],
        /// `DWC3_OCFG_HNPCAP`.
        HNPCAP: [1],
        /// `DWC3_OCFG_OTGVERSION`.
        OTGVERSION: [2],
        /// `DWC3_OCFG_SFTRSTMASK`.
        SFTRSTMASK: [3],
        /// `DWC3_OCFG_HIBDISMASK`.
        HIBDISMASK: [4],
        /// `DWC3_OCFG_DISPWRCUTTOFF`.
        DISPWRCUTTOFF: [5],
    }
}

bitfield! {
    /// `DWC3_OSTS`: OTG status.
    pub struct Osts(u32) {
        /// `DWC3_OSTS_CONIDSTS`: connector ID (1 = B-device).
        CONIDSTS: [0],
        /// `DWC3_OSTS_VBUSVLD`.
        VBUSVLD: [1],
        /// `DWC3_OSTS_BSESVLD`.
        BSESVLD: [2],
        /// `DWC3_OSTS_XHCIPRTPOWER`.
        XHCIPRTPOWER: [3],
        /// `DWC3_OSTS_PERIPHERALSTATE`.
        PERIPHERALSTATE: [4],
        /// `DWC3_OSTS_XHCIRUNSTP`.
        XHCIRUNSTP: [12],
        /// `DWC3_OSTS_DEVRUNSTP`.
        DEVRUNSTP: [13],
    }
}

bitfield! {
    /// `DWC3_LLUCTL(n)`: link-layer control.
    pub struct Lluctl(u32) {
        /// `DWC3_LLUCTL_FORCE_GEN1`.
        FORCE_GEN1: [10],
    }
}

hw::regs! {
    /// The DWC_usb3 global, device and OTG registers (`core.h`).
    pub map DWC3 {
        /// `DWC3_GSBUSCFG0`.
        GSBUSCFG0: Gsbuscfg0 = 0xc100, unordered;
        /// `DWC3_GSBUSCFG1`.
        GSBUSCFG1: u32 = 0xc104, unordered;
        /// `DWC3_GTXTHRCFG`.
        GTXTHRCFG: u32 = 0xc108, unordered;
        /// `DWC3_GRXTHRCFG`.
        GRXTHRCFG: Grxthrcfg = 0xc10c, unordered;
        /// `DWC3_GCTL`.
        GCTL: Gctl = 0xc110, unordered;
        /// `DWC3_GEVTEN`.
        GEVTEN: u32 = 0xc114, unordered;
        /// `DWC3_GSTS`.
        GSTS: Gsts = 0xc118, unordered;
        /// `DWC3_GUCTL1`.
        GUCTL1: Guctl1 = 0xc11c, unordered;
        /// `DWC3_GSNPSID`.
        GSNPSID: u32 = 0xc120, unordered;
        /// `DWC3_GGPIO`.
        GGPIO: u32 = 0xc124, unordered;
        /// `DWC3_GUID`.
        GUID: u32 = 0xc128, unordered;
        /// `DWC3_GUCTL`.
        GUCTL: Guctl = 0xc12c, unordered;
        /// `DWC3_GBUSERRADDR0`.
        GBUSERRADDR0: u32 = 0xc130, unordered;
        /// `DWC3_GBUSERRADDR1`.
        GBUSERRADDR1: u32 = 0xc134, unordered;
        /// `DWC3_GHWPARAMS0`.
        GHWPARAMS0: u32 = 0xc140, unordered;
        /// `DWC3_GHWPARAMS1`.
        GHWPARAMS1: u32 = 0xc144, unordered;
        /// `DWC3_GHWPARAMS2`.
        GHWPARAMS2: u32 = 0xc148, unordered;
        /// `DWC3_GHWPARAMS3`.
        GHWPARAMS3: u32 = 0xc14c, unordered;
        /// `DWC3_GHWPARAMS4`.
        GHWPARAMS4: u32 = 0xc150, unordered;
        /// `DWC3_GHWPARAMS5`.
        GHWPARAMS5: u32 = 0xc154, unordered;
        /// `DWC3_GHWPARAMS6`.
        GHWPARAMS6: u32 = 0xc158, unordered;
        /// `DWC3_GHWPARAMS7`.
        GHWPARAMS7: u32 = 0xc15c, unordered;
        /// `DWC3_GDBGFIFOSPACE`.
        GDBGFIFOSPACE: u32 = 0xc160, unordered;
        /// `DWC3_GDBGLTSSM`.
        GDBGLTSSM: u32 = 0xc164, unordered;
        /// `DWC3_GUCTL2`.
        GUCTL2: Guctl2 = 0xc19c, unordered;
        /// `DWC3_VER_NUMBER`.
        VER_NUMBER: u32 = 0xc1a0, unordered;
        /// `DWC3_VER_TYPE`.
        VER_TYPE: u32 = 0xc1a4, unordered;
        /// `DWC3_GUSB2PHYCFG`.
        GUSB2PHYCFG: Gusb2phycfg = 0xc200, array(16, 0x04), unordered;
        /// `DWC3_GUSB2I2CCTL`.
        GUSB2I2CCTL: u32 = 0xc240, array(16, 0x04), unordered;
        /// `DWC3_GUSB2PHYACC`.
        GUSB2PHYACC: u32 = 0xc280, array(16, 0x04), unordered;
        /// `DWC3_GUSB3PIPECTL`.
        GUSB3PIPECTL: Gusb3pipectl = 0xc2c0, array(16, 0x04), unordered;
        /// `DWC3_GTXFIFOSIZ`.
        GTXFIFOSIZ: u32 = 0xc300, array(32, 0x04), unordered;
        /// `DWC3_GRXFIFOSIZ`.
        GRXFIFOSIZ: u32 = 0xc380, array(32, 0x04), unordered;
        /// Event buffer address: programming it hands the controller a buffer.
        GEVNTADRLO: u32 = 0xc400, array(32, 0x10);
        /// Event buffer address, high half.
        GEVNTADRHI: u32 = 0xc404, array(32, 0x10);
        /// `DWC3_GEVNTSIZ`.
        GEVNTSIZ: Gevntsiz = 0xc408, array(32, 0x10), unordered;
        /// `unordered`: writing it hands back event space the controller
        /// wrote, after the CPU read it (like xHCI's ERDP).
        GEVNTCOUNT: Gevntcount = 0xc40c, array(32, 0x10), unordered;
        /// `DWC3_GHWPARAMS8`.
        GHWPARAMS8: u32 = 0xc600, unordered;
        /// `DWC3_GUCTL3`.
        GUCTL3: Guctl3 = 0xc60c, unordered;
        /// `DWC3_GFLADJ`.
        GFLADJ: Gfladj = 0xc630, unordered;
        /// `DWC3_GHWPARAMS9`.
        GHWPARAMS9: u32 = 0xc6e0, unordered;
        /// `DWC3_DCFG`.
        DCFG: Dcfg = 0xc700, unordered;
        /// `DWC3_DCTL`.
        DCTL: Dctl = 0xc704, unordered;
        /// `DWC3_DEVTEN`.
        DEVTEN: Devten = 0xc708, unordered;
        /// `DWC3_DSTS`.
        DSTS: Dsts = 0xc70c, unordered;
        /// `DWC3_DGCMDPAR`.
        DGCMDPAR: u32 = 0xc710, unordered;
        /// Device generic command (`SET_SCRATCHPAD_ADDR` publishes memory).
        DGCMD: Dgcmd = 0xc714;
        /// `DWC3_DALEPENA`.
        DALEPENA: u32 = 0xc720, unordered;
        /// `DWC3_DCFG1`.
        DCFG1: u32 = 0xc740, unordered;
        /// `DWC3_DEPCMDPAR2`.
        DEPCMDPAR2: u32 = 0xc800, array(32, 0x10), unordered;
        /// `DWC3_DEPCMDPAR1`.
        DEPCMDPAR1: u32 = 0xc804, array(32, 0x10), unordered;
        /// `DWC3_DEPCMDPAR0`.
        DEPCMDPAR0: u32 = 0xc808, array(32, 0x10), unordered;
        /// Endpoint command: Start and Update Transfer publish TRBs.
        DEPCMD: Depcmd = 0xc80c, array(32, 0x10);
        /// `DWC3_DEV_IMOD`.
        DEV_IMOD: u32 = 0xca00, array(8, 0x04), unordered;
        /// `DWC3_OCFG`.
        OCFG: Ocfg = 0xcc00, unordered;
        /// `DWC3_OCTL`.
        OCTL: u32 = 0xcc04, unordered;
        /// `DWC3_OEVT`.
        OEVT: u32 = 0xcc08, unordered;
        /// `DWC3_OEVTEN`.
        OEVTEN: u32 = 0xcc0c, unordered;
        /// `DWC3_OSTS`.
        OSTS: Osts = 0xcc10, unordered;
        /// `DWC3_LLUCTL`.
        LLUCTL: Lluctl = 0xd024, array(4, 0x80), unordered;
    }
}

/// `DWC3_DCFG1_DIS_MST_ENH`.
pub const DCFG1_DIS_MST_ENH: u32 = 1 << 1;

/// The xHCI registers dwc3 itself touches before handing the window over
/// (`host.c`: `XHCI_HCSPARAMS1`, `XHCI_PORTSC_BASE`, `HC_LENGTH`,
/// `HCS_MAX_PORTS`, `PORT_POWER`).
pub mod xhci {
    /// `CAPLENGTH` is the low byte of the first dword (`HC_LENGTH`).
    pub const CAPLENGTH: usize = 0x0;
    /// `XHCI_HCSPARAMS1`.
    pub const HCSPARAMS1: usize = 0x4;
    /// Capability header through HCCPARAMS2, before the operational registers.
    pub const MIN_CAPLENGTH: usize = 0x20;
    /// Capability flags and extended capability pointer.
    pub const HCCPARAMS1: usize = 0x10;
    /// Port power control present.
    pub const PPC: u32 = 1 << 3;
    /// Run/Stop and controller reset in USBCMD.
    pub const BUSY: u32 = 3;
    /// Operational USBSTS offset.
    pub const STATUS: usize = 4;
    /// USBSTS.HCHalted.
    pub const HALTED: u32 = 1;
    /// USBSTS.Controller Not Ready.
    pub const NOT_READY: u32 = 1 << 11;
    /// `XHCI_PORTSC_BASE`: from the operational base.
    pub const PORTSC_BASE: usize = 0x400;
    /// Stride between port register sets.
    pub const PORTSC_STRIDE: usize = 0x10;
    /// `PORT_POWER` in PORTSC.
    pub const PORT_POWER: u32 = 1 << 9;
    /// Clear power without acknowledging changes or reissuing a reset.
    /// Keep only the neutral RO and RWS fields, with PP forced low.
    /// linux: xhci_port_state_to_neutral, XHCI_PORT_RO and XHCI_PORT_RWS.
    #[must_use]
    pub const fn power_off(portsc: u32) -> u32 {
        const RO: u32 = 1 | (1 << 3) | (15 << 10) | (1 << 30);
        const RWS: u32 = (15 << 5) | (3 << 14) | (7 << 25);
        portsc & (RO | RWS)
    }
    /// `HCS_MAX_PORTS(p)`: bits 31:24 of HCSPARAMS1.
    #[must_use]
    pub const fn max_ports(hcsparams1: u32) -> u32 {
        hcsparams1 >> 24
    }
    /// `HC_LENGTH(p)`: bits 7:0 of the first capability dword.
    #[must_use]
    pub const fn caplength(dword0: u32) -> usize {
        (dword0 & 0xff) as usize
    }
}
