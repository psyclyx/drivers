//! Shared DWC3 controls with offsets from the whole DWC3 aperture.
//! linux: `drivers/usb/dwc3/core.h`, `core-exynos.h` and `include/linux/usb/dwc3-exynos.h`.

hw::regs! {
    /// Shared DWC3 controls with offsets from the whole DWC3 aperture.
    pub map EXYNOS {
        /// AXI burst lengths and request attributes.
        GSBUSCFG0: Burst = 0xc100, unordered;
        /// Outstanding requests.
        GSBUSCFG1: Requests = 0xc104, unordered;
        /// Legacy USB receive thresholds.
        GRXTHRCFG: Threshold = 0xc10c, unordered;
        /// SOF synchronization and port capability.
        GCTL: Control = 0xc110, unordered;
        /// Interpacket gap.
        GUCTL1: Gap = 0xc11c, unordered;
        /// Core ID.
        GSNPSID: u32 = 0xc120, unordered;
        /// Host timeout, control retries and reference period.
        GUCTL: User = 0xc12c, unordered;
        /// Synthesized role capability.
        GHWPARAMS0: Parameters = 0xc140, unordered;
        /// USB 3.1 version number.
        VER_NUMBER: u32 = 0xc1a0, unordered;
        /// UTMI configuration for port zero.
        GUSB2PHYCFG: Utmi = 0xc200, unordered;
        /// PIPE configuration for port zero.
        GUSB3PIPECTL: Pipe = 0xc2c0, unordered;
        /// Frame-length adjustment.
        GFLADJ: Frame = 0xc630, unordered;
        /// Device-initiated U1/U2 requests.
        DCTL: Device = 0xc704, unordered;
        /// Link power management timing.
        LSKIPFREQ: Skip = 0xd020, unordered;
        /// Link timer overrides and Gen1 forcing.
        PDWC3_LLUCTL: Link = 0xd024, unordered;
        /// Root hub timeout control.
        BU31RHBDBG: RootHub = 0xd800, unordered;
    }
}
hw::bitfield! {
    /// AXI burst lengths and request attributes.
    pub struct Burst(u32) {
        INCR: [0],
        INCR4: [1],
        INCR8: [2],
        INCR16: [3],
        DESWRREQINFO: [16..20],
        DATWRREQINFO: [20..24],
        DESRDREQINFO: [24..28],
        DATRDREQINFO: [28..32],
    }
}
hw::bitfield! {
    /// Outstanding requests.
    pub struct Requests(u32) {
        BREQLIMIT: [8..12],
    }
}
hw::bitfield! {
    /// Legacy USB receive thresholds.
    pub struct Threshold(u32) {
        MAXRXBURSTSIZE: [19..24],
        RXPKTCNT: [24..28],
        RXPKTCNTSEL: [29],
    }
}
hw::bitfield! {
    /// SOF synchronization and port capability.
    pub struct Control(u32) {
        SOFITPSYNC: [10],
        PRTCAPDIR: [12..14],
    }
}
hw::bitfield! {
    /// Interpacket gap.
    pub struct Gap(u32) {
        IP_GAP_ADD_ON: [21..24],
    }
}
hw::bitfield! {
    /// Host timeout, control retries and reference period.
    pub struct User(u32) {
        DTOUT: [0..11],
        USBHSTINAUTORETRYEN: [14],
        SPRSCTRLTRANSEN: [17],
        NOEXTRDL: [21],
        REFCLKPER: [22..32],
    }
}
hw::bitfield! {
    /// Synthesized role capability.
    pub struct Parameters(u32) {
        MODE: [0..2],
    }
}
hw::bitfield! {
    /// UTMI configuration for port zero.
    pub struct Utmi(u32) {
        PHYIF: [3],
        SUSPHY: [6],
        ENBLSLPM: [8],
        U2_FREECLK_EXISTS: [30],
    }
}
hw::bitfield! {
    /// PIPE configuration for port zero.
    pub struct Pipe(u32) {
        ELASTIC: [0],
        RX_DETOPOLL: [8],
        SUSPHY: [17],
        DEP1P2P3: [19..22],
        U1U2EXITFAIL_TO_RECOV: [25],
        UX_EXIT_PX: [27],
        DISRXDETINP3: [28],
    }
}
hw::bitfield! {
    /// Frame-length adjustment.
    pub struct Frame(u32) {
        FLADJ_30MHZ: [0..6],
        SDBND_SEL: [7],
        REFCLK_FLADJ: [8..22],
        REFCLK_LPM_SEL: [23],
        REFCLK_DECR: [24..31],
        REFCLK_DECR_PLS1: [31],
    }
}
hw::bitfield! {
    /// Device-initiated U1/U2 requests.
    pub struct Device(u32) {
        INITU1ENA: [10],
        INITU2ENA: [12],
    }
}
hw::bitfield! {
    /// Link power management timing.
    pub struct Skip(u32) {
        PM_ENTRY_TIMER_US: [20..24],
        PM_LC_TIMER_US: [24..27],
        EN_PM_TIMER_US: [27],
    }
}
hw::bitfield! {
    /// Link timer overrides and Gen1 forcing.
    pub struct Link(u32) {
        TX_TS1_CNT: [0..5],
        PIPE_RESET: [7],
        FORCE_GEN1: [10],
        EN_US_HP_TIMER: [15],
        PENDING_HP_TIMER_US: [16..20],
        LTSSM_TIMER_OVRRD: [23],
    }
}
hw::bitfield! {
    /// Root hub timeout control.
    pub struct RootHub(u32) {
        TOUTCTL: [3],
    }
}
