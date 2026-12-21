//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// adapter identification.
        Apsd => "adapter identification",
        /// APSD and QC detection.
        ChargeAdapter => "QC detection",
        /// Supply voltage after a request.
        Vbus => "adapter voltage",
        /// External connector discharge.
        Bleed => "connector discharge",
        /// input current measurement.
        Aicl => "input current measurement",
    }
    /// Request errors.
    pub enum Invalid {
        /// inactive charger.
        State => "inactive charger",
        /// limit outside approved range.
        Limit => "limit outside approved range",
        /// unrepresentable setting.
        Step => "unrepresentable setting",
        /// inconsistent thresholds.
        Range => "inconsistent thresholds",
        /// incompatible active paths.
        Conflict => "incompatible active paths",
        /// no eligible CC attachment.
        Port => "no eligible CC attachment",
        /// invalid peripheral pages.
        Pages => "invalid peripheral pages",
        /// The current agreement does not cover this request.
        Grant => "invalid secondary grant",
        /// charge profile required.
        Profile => "charge profile required",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// micro USB configuration.
        Micro => "micro USB configuration",
    }
    /// Device faults.
    pub enum Fault {
        /// External cable detect or discharge line.
        Gpio(hw::Kind) => "GPIO {:?}",
        /// External enable line disagrees with its commanded level.
        Discharge => "discharge level did not settle",
        /// NTC channel outside its usable measurement range.
        Thermistor(crate::connector::Side) => "Invalid thermistor {:?}",
        /// Waiting for connector cooldown and cable removal.
        Cooling => "connector not yet cool and detached",
        /// Voltage monitor failed.
        Adc(hw::Kind) => "ADC {:?}",
        /// Input disagrees with the programmed level in microvolts.
        Voltage(u32) => "Unexpected VBUS {} uV",
        /// Manual high voltage protocol was lost or never authenticated.
        Adapter => "Adapter detection or authorization lost",
        /// Secondary branch did not accept or retain its settings.
        Secondary(hw::Kind) => "Secondary charger {:?}",
        /// Current shunt provider failed.
        Sense(hw::Kind) => "Current shunt {:?}",
        /// Unexpected charge state during secondary operation.
        Phase(crate::Phase) => "Unexpected charge phase {:?}",
        /// SPMI adapter failure.
        Bus(hw::error::Kind) => "SPMI {:?}",
        /// battery fault.
        Battery(u8) => "battery status {:#04x}",
        /// hard thermal limit.
        Temperature(u8) => "temperature status {:#04x}",
        /// input unavailable.
        Input(u8) => "input status {:#04x}",
        /// charger overvoltage.
        Fault(u8) => "charger status {:#04x}",
        /// Connection changed during status read.
        Unstable => "connection changed",
        /// Connector water detection.
        Water => "connector water detection",
        /// configuration did not latch.
        Readback(u8) => "readback at {:#04x}",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::error::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
