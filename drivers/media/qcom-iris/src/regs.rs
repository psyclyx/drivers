//! Registers of the fourth-generation core. Linux `msm_vidc_iris4.c`.
hw::regs! {
    /// Video core register aperture.
    pub map IRIS {
        /// Idle state of the codec subsystem.
        CODEC_IDLE: u32 = 0x0000_0070, unordered;
        /// Reset request per network-on-chip segment.
        NOC_RESET_REQ: u32 = 0x0001_f000;
        /// Accepted reset requests.
        NOC_RESET_ACK: u32 = 0x0001_f004, unordered;
        /// Synchronous reset per network-on-chip segment.
        NOC_RESET_SYNC: u32 = 0x0001_f008;
        /// Acknowledge the firmware interrupt.
        SOFT_CLR: u32 = 0x000a_001c, unordered;
        /// Start the firmware handshake.
        CTRL_INIT: u32 = 0x000a_0048;
        /// Ready, error, idle and collapse flags.
        CTRL_STATUS: u32 = 0x000a_004c, unordered;
        /// Queue table present.
        QTBL_INFO: u32 = 0x000a_0050, unordered;
        /// Address of the queue table.
        QTBL_ADDR: u32 = 0x000a_0054, unordered;
        /// Address of the failure reason page.
        SFR_ADDR: u32 = 0x000a_005c, unordered;
        /// Address of the register window table.
        MMAP_ADDR: u32 = 0x000a_0060, unordered;
        /// Address of the shared region.
        UC_REGION_ADDR: u32 = 0x000a_0064, unordered;
        /// Size of the shared region.
        UC_REGION_SIZE: u32 = 0x000a_0068, unordered;
        /// Host-to-firmware interrupt enable.
        SOFT_EN: u32 = 0x000a_0148, unordered;
        /// Host-to-firmware doorbell.
        SOFT_INT: u32 = 0x000a_0150;
        /// Reset of both sides of the register bridges.
        BRIDGE_RESET: u32 = 0x000a_0160;
        /// Handshake with the power controller.
        X2RPMH: u32 = 0x000a_0168;
        /// Reset of both sides of the APV bridges.
        APV_BRIDGE_RESET: u32 = 0x000a_0174;
        /// Wrapper revision.
        VERSION: u32 = 0x000b_0004, unordered;
        /// Fused-off engines.
        EFUSE: u32 = 0x000b_0008, unordered;
        /// Interrupt sources.
        INTR_STATUS: u32 = 0x000b_000c, unordered;
        /// Interrupt masks, set bits are quiet.
        INTR_MASK: u32 = 0x000b_0010, unordered;
        /// Debug bridge low-power request.
        BRIDGE_LPI: u32 = 0x000b_0054;
        /// Debug bridge low-power state.
        BRIDGE_LPI_STATUS: u32 = 0x000b_0058, unordered;
        /// Controller NoC low-power request.
        CPU_NOC_LPI: u32 = 0x000b_005c;
        /// Controller NoC low-power state.
        CPU_NOC_LPI_STATUS: u32 = 0x000b_0060, unordered;
        /// Mode word read by the firmware at boot.
        SPARE_0: u32 = 0x000b_0078, unordered;
        /// Power state of the codec domain.
        CORE_POWER: u32 = 0x000b_0080, unordered;
        /// Halted clock branches.
        CORE_CLOCK: u32 = 0x000b_0088;
        /// Processor state.
        CPU_STATUS: u32 = 0x000c_0010, unordered;
        /// Media NoC low-power request.
        CODEC_NOC_LPI: u32 = 0x000e_0000;
        /// Media NoC low-power state.
        CODEC_NOC_LPI_STATUS: u32 = 0x000e_0004, unordered;
        /// Clock gating of the media NoC.
        NOC_ARCG: u32 = 0x000e_0010;
        /// Video control NoC low-power request.
        CTL_NOC_LPI: u32 = 0x000e_002c;
        /// Video control NoC low-power state.
        CTL_NOC_LPI_STATUS: u32 = 0x000e_0030, unordered;
    }
}

hw::flags! {
    /// Interrupt sources.
    pub struct Sources(u32) {
        /// Message queue updated, or the firmware waits for queue space.
        MESSAGE = 2, "WRAPPER_INTR_STATUS_A2H";
        /// Firmware watchdog.
        WATCHDOG = 3, "WRAPPER_INTR_STATUS_A2HWD";
        /// Idle notice.
        IDLE = 30, "CTRL_INIT_IDLE_MSG";
    }
}

/// Firmware started.
pub const READY: u32 = 1;
/// Firmware start failed. The queue bit reports missing fence queues.
pub const BOOT_ERROR: u32 = 0xe;
/// Firmware ready for power collapse.
pub const PC_READY: u32 = 1 << 8;
/// Firmware idle.
pub const IDLE: u32 = 1 << 30;
/// Processor in wait-for-interrupt.
pub const WFI: u32 = 1;
/// The codec domain has power.
pub const POWERED: u32 = 1 << 1;
/// Low-power request bit and its acknowledgement.
pub const LPI: u32 = 1;
/// The APV engine is fused off.
pub const NO_APV: u32 = 1 << 27;
/// The first pixel pipe is fused off.
pub const NO_PIPE0: u32 = 1 << 29;

/// Quality-of-service and arbitration values the tuning tables of the canoe
/// platform write after each power-up.
/// linux: `canoe_reg_preset` in `msm_vidc_canoe.c`.
pub const CANOE_PRESETS: [(u32, u32); 14] = [
    (0x000b_0088, 0),
    (0x0001_3030, 0x3333_2211),
    (0x0001_3034, 0x4444_4444),
    (0x0001_3038, 0x1001),
    (0x0001_3040, 0),
    (0x0001_3048, 0xffff),
    (0x0001_3430, 0x3333_2211),
    (0x0001_3434, 0x4444_4444),
    (0x0001_3438, 0x1001),
    (0x0001_3440, 0),
    (0x0001_3448, 0xffff),
    (0x0001_3830, 0x3333_2211),
    (0x0001_3834, 0x4444_4444),
    (0x0001_3838, 0x1010),
];
/// Last preset, separate since it belongs to the controller.
pub const CANOE_CONTROLLER_PRESET: (u32, u32) = (0x000a_013c, 0x99);
