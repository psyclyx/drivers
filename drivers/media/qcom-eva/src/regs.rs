//! Registers of the vision engine. Linux `cvp_kaanapali_io.h` in the EVA driver.
hw::regs! {
    /// Vision engine register aperture.
    pub map EVA {
        /// Idle state of the engines.
        CORE_IDLE: u32 = 0x0000_0050, unordered;
        /// Traffic shaping of media NoC port A.
        QOSGEN_A: u32 = 0x0001_0008;
        /// Traffic shaping of media NoC port B.
        QOSGEN_B: u32 = 0x0001_0088;
        /// Traffic shaping of media NoC port C.
        QOSGEN_C: u32 = 0x0001_0108;
        /// Compression decoder of the first interface unit.
        NIU_DEC_0: u32 = 0x0001_3108;
        /// Compression encoder of the first interface unit.
        NIU_ENC_0: u32 = 0x0001_3188;
        /// Compression decoder of the second interface unit.
        NIU_DEC_1: u32 = 0x0001_3508;
        /// Compression encoder of the second interface unit.
        NIU_ENC_1: u32 = 0x0001_3588;
        /// Fault reports of the media NoC.
        CORE_FAULT_ENABLE: u32 = 0x0001_7040;
        /// Error logger control of the media NoC.
        CORE_ERR_CTL: u32 = 0x0001_a008;
        /// Clears the error log of the media NoC.
        CORE_ERR_CLEAR: u32 = 0x0001_a018;
        /// Idle time before the NoC clock stops.
        RCG_HYSTERESIS: u32 = 0x0001_c010;
        /// Requests that wake the NoC clock.
        RCG_WAKEUP: u32 = 0x0001_c018;
        /// Keeps the NoC clock running.
        RCG_FORCE: u32 = 0x0001_e018;
        /// Lets the NoC clock stop.
        RCG_ENABLE: u32 = 0x0001_e028;
        /// Reset request per network-on-chip segment.
        NOC_RESET_REQ: u32 = 0x0001_f000;
        /// Accepted reset requests.
        NOC_RESET_ACK: u32 = 0x0001_f004, unordered;
        /// Synchronous reset per network-on-chip segment.
        NOC_RESET_SYNC: u32 = 0x0001_f008;
        /// Acknowledge the firmware interrupt.
        SOFT_CLR: u32 = 0x000a_001c, unordered;
        /// Queue table of the signal processor.
        DSP_QTBL_ADDR: u32 = 0x000a_0034, unordered;
        /// Shared region of the signal processor.
        DSP_UC_ADDR: u32 = 0x000a_0038, unordered;
        /// Size of the shared region of the signal processor.
        DSP_UC_SIZE: u32 = 0x000a_003c, unordered;
        /// Start the firmware handshake.
        CTRL_INIT: u32 = 0x000a_0048;
        /// Ready, error, idle and collapse flags.
        CTRL_STATUS: u32 = 0x000a_004c, unordered;
        /// Queue table present.
        QTBL_INFO: u32 = 0x000a_0050, unordered;
        /// Address of the queue table.
        QTBL_ADDR: u32 = 0x000a_0054, unordered;
        /// Interface version of the firmware.
        VERSION: u32 = 0x000a_0058, unordered;
        /// Address of the failure reason region.
        SFR_ADDR: u32 = 0x000a_005c, unordered;
        /// Address of the mapped fence registers.
        MMAP_ADDR: u32 = 0x000a_0060, unordered;
        /// Address of the shared region.
        UC_REGION_ADDR: u32 = 0x000a_0064, unordered;
        /// Size of the shared region.
        UC_REGION_SIZE: u32 = 0x000a_0068, unordered;
        /// Chip identity for the firmware.
        SOC_VERSION: u32 = 0x000a_006c, unordered;
        /// Host-to-firmware interrupt enable.
        SOFT_EN: u32 = 0x000a_0148, unordered;
        /// Host-to-firmware doorbell.
        SOFT_INT: u32 = 0x000a_0150;
        /// Reset of both sides of the register bridges.
        BRIDGE_RESET: u32 = 0x000a_0160;
        /// Handshake with the power controller.
        X2RPMH: u32 = 0x000a_0168;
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
        /// Chip revision for the firmware.
        SPARE_0: u32 = 0x000b_0078, unordered;
        /// Gates of the engine clocks.
        CORE_CLOCK: u32 = 0x000b_0088;
        /// Processor state.
        CPU_STATUS: u32 = 0x000c_0010, unordered;
        /// Error logger control of the controller NoC.
        CPU_ERR_CTL: u32 = 0x000d_0008;
        /// Clears the error log of the controller NoC.
        CPU_ERR_CLEAR: u32 = 0x000d_0018;
        /// Fault reports of the controller NoC.
        CPU_FAULT_ENABLE: u32 = 0x000d_0240;
        /// Media NoC low-power request.
        CORE_NOC_LPI: u32 = 0x000e_0008;
        /// Media NoC low-power state.
        CORE_NOC_LPI_STATUS: u32 = 0x000e_000c, unordered;
        /// Clock gating of the media NoC.
        NOC_ARCG: u32 = 0x000e_0014;
        /// Control NoC low-power request.
        CTL_NOC_LPI: u32 = 0x000e_002c;
        /// Control NoC low-power state.
        CTL_NOC_LPI_STATUS: u32 = 0x000e_0030, unordered;
        /// Power switch of the controller domain.
        CTL_GDSCR: u32 = 0x000f_8034, unordered;
        /// Controller clock branch.
        CTL_CBCR: u32 = 0x000f_804c, unordered;
        /// Power switch of the engine domain.
        CORE_GDSCR: u32 = 0x000f_8068, unordered;
        /// Engine clock branch.
        CORE_CBCR: u32 = 0x000f_807c, unordered;
        /// Clock controller correction of the second chip revision.
        CC_SPARE_1: u32 = 0x000f_9f24;
    }
}

hw::flags! {
    /// Interrupt sources.
    pub struct Sources(u32) {
        /// Message queue updated, or the firmware waits for queue space.
        MESSAGE = 2, "CVP_WRAPPER_INTR_STATUS_A2H";
        /// Firmware watchdog, also on an interrupt line of its own.
        WATCHDOG = 3, "CVP_WRAPPER_INTR_STATUS_A2HWD";
        /// Bus error on the media NoC.
        CORE_NOC = 5, "CVP_WRAPPER_INTR_MASK_CORE_NOC";
        /// Bus error on the controller NoC.
        CPU_NOC = 6, "CVP_WRAPPER_INTR_MASK_CPU_NOC";
    }
}

/// Firmware started.
pub const READY: u32 = 1;
/// Error field of the status, and the value of a failed queue setup.
/// linux: `__boot_firmware`
pub const ERROR_MASK: u32 = 0xfe;
/// The firmware could not use the queues.
pub const BOOT_ERROR: u32 = 4;
/// Firmware ready for power collapse.
pub const PC_READY: u32 = 1 << 8;
/// Firmware idle.
pub const IDLE: u32 = 1 << 30;
/// Processor in wait-for-interrupt.
pub const WFI: u32 = 1;
/// Low-power request bit and its acknowledgement.
pub const LPI: u32 = 1;
/// The segment denies the request or is active.
pub const LPI_DENIED: u32 = 6;
/// Engines at rest.
pub const CORE_IDLE_ALL: u32 = 0x0040_0000;
/// Power switch closed.
pub const SWITCH_ON: u32 = 1 << 31;
/// Hardware controls the power switch.
pub const SWITCH_AUTO: u32 = 1 << 1;
/// Clock branch stopped.
pub const BRANCH_OFF: u32 = 1 << 31;

/// Quality of service of the three media NoC ports and of the controller,
/// written after each power-up.
/// linux: `pakala_noc_qos` in `msm_cvp_platform.c`, `__set_registers_kaanapali`.
pub const CANOE_QOS: [(u32, u32); 16] = [
    (0x000a_013c, 0x99),
    (0x0001_3030, 0x3333_3333),
    (0x0001_3034, 0x3333_3333),
    (0x0001_3038, 0x1033),
    (0x0001_3040, 0),
    (0x0001_3048, 0xffff),
    (0x0001_3430, 0x3333_3333),
    (0x0001_3434, 0x3333_3333),
    (0x0001_3438, 0x1033),
    (0x0001_3440, 0),
    (0x0001_3448, 0xffff),
    (0x0001_3830, 0x3333_3333),
    (0x0001_3834, 0x3333_3333),
    (0x0001_3838, 0x1003),
    (0x0001_3840, 0),
    (0x0001_3848, 0xffff),
];
