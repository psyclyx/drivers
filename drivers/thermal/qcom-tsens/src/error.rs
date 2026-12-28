//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// First conversion round.
        FirstRound => "First conversion round",
        /// Interrupt control register to latch.
        Write => "Interrupt control register to latch",
        /// All controllers enabled by firmware.
        Reinit => "All controllers enabled by firmware",
    }
    /// Request errors.
    pub enum Invalid {
        /// The IRQ belongs to a previous handoff or firmware reset.
        Stale => "TSENS interrupt from a previous configuration",
        /// Finish servicing this sensor's masked events before programming it.
        Pending(u8) => "TSENS interrupt pending for sensor {}",
        /// Controller not available.
        State => "Controller not available",
        /// No such enabled sensor.
        Sensor(u8) => "sensor {}",
        /// Temperature outside 12-bit range.
        Temperature(i32) => "invalid millidegrees {}",
        /// Non-increasing threshold window.
        Window => "Non-increasing threshold window",
        /// Invalid recovery group.
        Group => "Invalid recovery group",
        /// Invalid recovery policy or watchdog limit.
        Config => "Invalid recovery policy or watchdog limit",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// TSENS disabled in SROT.
        Disabled => "TSENS disabled in SROT",
        /// No freezing comparator.
        Zero => "No freezing comparator",
        /// No record of the highest and lowest temperature.
        Peaks => "No temperature record",
    }
    /// Device faults.
    pub enum Fault {
        /// A stable register field did not latch at this TM offset.
        Readback(usize) => "TSENS readback at {:#x}",
        /// The redundant reads for this sensor did not agree.
        Unstable(u8) => "TSENS unstable sensor {}",
        /// Sensor layout changed during recovery.
        Layout => "Sensor layout changed during recovery",
        /// Interrupt enable did not latch.
        Enable(u32) => "interrupt enable {:#x}",
        /// TSENS reinitialization refused.
        Firmware(u64) => "reinit status {:#x}",
        /// Firmware transport error.
        Transport(hw::Kind) => "transport {:?}",
    }
}
