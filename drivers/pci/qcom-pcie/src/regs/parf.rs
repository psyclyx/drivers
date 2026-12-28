//! Qualcomm wrapper around the `DesignWare` core.
//! linux: `pci-msm.c` `PCIE20_PARF_*`.

hw::regs! {
    /// PCIe wrapper.
    pub map PARF {
        /// Core control, including the ECAM blocker.
        SYS_CTRL: Sys = 0x000, unordered;
        /// L1 requests.
        PM_CTRL: Pm = 0x020, unordered;
        /// Link power state.
        PM_STTS1: Power = 0x028, unordered;
        /// PHY power.
        PHY_CTRL: Phy = 0x040, unordered;
        /// Wrapper revision.
        VERSION: u32 = 0x170, unordered;
        /// Clock and reset gating.
        CLOCK_RESET: ClockReset = 0x174, unordered;
        /// Time in an L1 substate before the state manager may sleep.
        L1SS_TIMER: Timer = 0x180, unordered;
        /// Halt reads while writes are pending.
        READ_HALT: Halt = 0x1a4, unordered;
        /// Halt writes on an address boundary.
        WRITE_HALT: WriteHalt = 0x1a8, unordered;
        /// Training enable and state.
        LTSSM: Training = 0x1b0, unordered;
        /// Pending events.
        INT_STATUS: Events = 0x224, unordered;
        /// Write one to clear an event.
        INT_CLEAR: Events = 0x228, unordered;
        /// Enabled events.
        INT_MASK: Events = 0x22c, unordered;
        /// Forced CLKREQ# input.
        CLKREQ_OVERRIDE: ClkreqOverride = 0x2b0, unordered;
        /// Low power veto.
        CONFIG3: Config3 = 0x2c4, unordered;
        /// Root port registers in the system address map.
        DBI_BASE: u32 = 0x350, unordered;
        /// High dword.
        DBI_BASE_HIGH: u32 = 0x354, unordered;
        /// Decoded slave address space.
        SPACE: u32 = 0x358, unordered;
        /// High dword.
        SPACE_HIGH: u32 = 0x35c, unordered;
        /// First blocked write address.
        BLOCK_WRITE: u32 = 0x360, unordered;
        /// High dword.
        BLOCK_WRITE_HIGH: u32 = 0x364, unordered;
        /// Last blocked write address.
        BLOCK_WRITE_LIMIT: u32 = 0x368, unordered;
        /// High dword.
        BLOCK_WRITE_LIMIT_HIGH: u32 = 0x36c, unordered;
        /// First blocked read address.
        BLOCK_READ: u32 = 0x370, unordered;
        /// High dword.
        BLOCK_READ_HIGH: u32 = 0x374, unordered;
        /// Last blocked read address.
        BLOCK_READ_LIMIT: u32 = 0x378, unordered;
        /// High dword.
        BLOCK_READ_LIMIT_HIGH: u32 = 0x37c, unordered;
        /// Start of the configuration aperture.
        ECAM: u32 = 0x380, unordered;
        /// High dword.
        ECAM_HIGH: u32 = 0x384, unordered;
        /// Halt when the requester changes.
        REQUESTER_HALT: Halt = 0x4a0, unordered;
        /// Trigger type of the second event word.
        INT2_TYPE: Second = 0x50c, unordered;
        /// Translation registers in the system address map.
        ATU_BASE: u32 = 0x634, unordered;
        /// High dword.
        ATU_BASE_HIGH: u32 = 0x638, unordered;
        /// Port role.
        DEVICE_TYPE: u32 = 0x1000, unordered;
        /// Requester ID to stream hash table.
        STREAM: Stream = 0x2000, array(256, 4), unordered;
        /// Stream table bypass.
        STREAM_CONFIG: StreamConfig = 0x2c00, unordered;
        /// Signals shared with the state manager
        /// (`qcom,pcie-clkreq-offset`).
        MANAGER: Manager = 0x2c48, unordered;
    }
}
hw::bitfield! {
    /// Core control.
    pub struct Sys(u32) {
        /// Block the configuration aperture's unused root bus.
        BLOCK_ECAM: [26],
    }
}
hw::bitfield! {
    /// L1 requests.
    pub struct Pm(u32) {
        /// `REQ_NOT_ENTR_L1`.
        REFUSE_L1: [5],
    }
}
hw::bitfield! {
    /// Link power state.
    pub struct Power(u32) {
        /// 0 L0, 1 L0s, 2 L1, 3 L2.
        LINK: [7..10],
    }
}
hw::bitfield! {
    /// PHY power.
    pub struct Phy(u32) {
        POWER_DOWN: [0],
    }
}
hw::bitfield! {
    /// Clock and reset gating.
    pub struct ClockReset(u32) {
        ENABLE: [4],
    }
}
hw::bitfield! {
    /// L1 substate timer, in auxiliary clock ticks.
    pub struct Timer(u32) {
        TICKS: [0..31],
        /// Restart the count.
        RESET: [31],
    }
}
hw::bitfield! {
    /// Single halt enable.
    pub struct Halt(u32) {
        ENABLE: [0],
    }
}
hw::bitfield! {
    /// Write halt.
    pub struct WriteHalt(u32) {
        ENABLE: [31],
    }
}
hw::bitfield! {
    /// Training enable and state.
    pub struct Training(u32) {
        STATE: [0..6],
        ENABLE: [8],
    }
}
hw::bitfield! {
    /// Global interrupt events, `MSM_PCIE_INT_EVT_*`.
    pub struct Events(u32) {
        LINK_DOWN: [1],
        L1SS_TIMEOUT: [9],
        BRIDGE_FLUSH: [12],
        AER_LEGACY: [14],
        AER: [15],
    }
}
hw::bitfield! {
    /// Forced CLKREQ# input.
    pub struct ClkreqOverride(u32) {
        ENABLE: [1],
        VALUE: [3],
    }
}
hw::bitfield! {
    /// Low power veto.
    pub struct Config3(u32) {
        /// Keep the bus interface active.
        VETO: [0],
        /// Width upgrades before `0x13c0`.
        UPCONFIGURE: [8],
    }
}
hw::bitfield! {
    /// Second event word.
    pub struct Second(u32) {
        BANDWIDTH: [25],
        AUTONOMOUS: [26],
    }
}
hw::bitfield! {
    /// One hash entry.
    pub struct Stream(u32) {
        NEXT: [0..8],
        SID: [8..16],
        REQUESTER: [16..32],
    }
}
hw::bitfield! {
    /// Stream table bypass.
    pub struct StreamConfig(u32) {
        BYPASS: [0],
    }
}
hw::bitfield! {
    /// Signals shared with the state manager.
    pub struct Manager(u32) {
        /// Take CLKREQ# from the state manager.
        CLKREQ: [0],
        /// Report L1 substate timeouts to it.
        L1SS_TIMEOUT: [3],
    }
}
/// Root complex role.
pub const ROOT_COMPLEX: u32 = 4;
/// `PCIE20_PARF_SYS_CTRL` for a root complex.
pub const SYS_ROOT: u32 = 0x365e;
/// `PARF_VER_WITH_NO_LANE_UPCONFIG_BIT`.
pub const VERSION_UPCONFIGURE: u32 = 0x13c0;
/// Highest power of two: decode without mirrors.
pub const SPACE_TOP: u32 = 0x8000_0000;
