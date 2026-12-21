//! Radio signal levels and report selection. The modem can use special
//! negative or maximum values when no measurement is available. Preserve
//! the raw signed and unsigned units before any user-interface conversion.
use crate::{
    packed::Sequence,
    radio::{Short, Wide, fields, structure},
};

structure! {
    /// Threshold change trigger.
    #[derive(Debug)]
    Delta {
        enabled: bool => "Enable reporting.",
        change: u8 => "Minimum change.",
    }
}

structure! {
    /// Signal level triggers.
    #[derive(Debug)]
    Levels<'a> {
        enabled: bool => "Enable reporting.",
        levels: Sequence<'a, i8> => "Threshold values.",
    }
}

structure! {
    /// Pilot energy triggers.
    #[derive(Debug)]
    Ecio<'a> {
        enabled: bool => "Enable reporting.",
        levels: Sequence<'a, i16> => "Threshold values.",
    }
}

structure! {
    /// Signal ratio triggers.
    #[derive(Debug)]
    Sinr<'a> {
        enabled: bool => "Enable reporting.",
        levels: Short<'a> => "Threshold values.",
    }
}

fields! {
    /// Radio event report selection.
    #[derive(Debug, Default)]
    Selection<'a> {
        required {}
        optional {
            0x10 signal: Levels<'a> => "Signal thresholds.",
            0x11 band: bool => "Band information.",
            0x12 rejection: bool => "Registration rejection reason.",
            0x13 rssi: Delta => "RSSI change.",
            0x14 ecio: Delta => "Ec/Io change.",
            0x15 io: Delta => "Interference change.",
            0x16 sinr: Delta => "Signal ratio change.",
            0x17 error: bool => "Error rate.",
            0x19 energy: Ecio<'a> => "Ec/Io thresholds.",
            0x1a ratio: Sinr<'a> => "Signal ratio thresholds.",
            0x1b snr: Delta => "LTE SNR change.",
            0x1c rsrp: Delta => "LTE RSRP change.",
        }
    }
}

structure! {
    /// Signed radio level.
    #[derive(Debug, PartialEq, Eq)]
    Level {
        value: i8 => "Measured level.",
        radio: i8 => "Radio technology.",
    }
}

structure! {
    /// Unsigned radio measurement.
    #[derive(Debug)]
    Metric {
        value: u8 => "Measured level.",
        radio: i8 => "Radio technology.",
    }
}

structure! {
    /// Radio error rate.
    #[derive(Debug)]
    Rate {
        rate: u16 => "Error rate.",
        radio: i8 => "Radio technology.",
    }
}

structure! {
    /// Service rejection.
    #[derive(Debug)]
    Rejection {
        domain: u8 => "Service domain.",
        cause: u16 => "Rejection cause.",
    }
}

structure! {
    /// Active radio band.
    #[derive(Debug)]
    Band {
        radio: i8 => "Radio technology.",
        band: u16 => "Band class.",
        channel: u16 => "Active channel.",
    }
}

structure! {
    /// Extended radio channel.
    #[derive(Debug)]
    Extended {
        radio: i8 => "Radio technology.",
        band: u16 => "Band class.",
        channel: u32 => "Active channel.",
    }
}

structure! {
    /// Channel bandwidth.
    #[derive(Debug)]
    Bandwidth {
        radio: i8 => "Radio technology.",
        width: u32 => "Bandwidth code.",
    }
}

fields! {
    /// Active signal reports.
    #[derive(Debug, Default)]
    Event<'a> {
        required {}
        optional {
            0x10 strength: Level => "Signal strength.",
            0x11 bands: Sequence<'a, Band> => "Active radio bands.",
            0x12 rejection: Rejection => "Registration rejection.",
            0x13 rssi: Metric => "Received signal indicator.",
            0x14 ecio: Metric => "Pilot energy ratio.",
            0x15 io: i32 => "Interference.",
            0x16 sinr: u8 => "Signal ratio.",
            0x17 error: Rate => "Error rate.",
            0x18 rsrq: Level => "Reference signal quality.",
            0x19 snr: i16 => "LTE SNR.",
            0x1a rsrp: i16 => "LTE reference signal power.",
        }
    }
}

fields! {
    /// Signal report request.
    #[derive(Debug, Default)]
    Request {
        required {}
        optional { 0x10 mask: u16 => "Requested measurement mask." }
    }
}

fields! {
    /// Received signal data.
    #[derive(Debug)]
    Strengths<'a> {
        required { 0x01 strength: Level => "Serving signal level." }
        optional {
            0x10 levels: Wide<'a, Level> => "Signal levels by radio.",
            0x11 rssi: Wide<'a, Metric> => "RSSI by radio.",
            0x12 ecio: Wide<'a, Metric> => "Ec/Io by radio.",
            0x13 io: i32 => "Interference.",
            0x14 sinr: u8 => "Signal ratio.",
            0x15 errors: Wide<'a, Rate> => "Error rates by radio.",
            0x16 rsrq: Level => "Reference signal quality.",
            0x17 snr: i16 => "LTE SNR.",
            0x18 rsrp: i16 => "LTE reference signal power.",
        }
    }
}

fields! {
    /// Radio band information.
    #[derive(Debug)]
    Bands<'a> {
        required { 0x01 bands: Sequence<'a, Band> => "Active bands." }
        optional {
            0x11 extended: Sequence<'a, Extended> => "Extended channel numbers.",
            0x12 bandwidth: Sequence<'a, Bandwidth> => "Channel widths.",
        }
    }
}

structure! {
    /// Wideband pilot measurements.
    #[derive(Debug, PartialEq, Eq)]
    Pilot {
        rssi: i8 => "Received signal strength.",
        ecio: i16 => "Pilot energy ratio.",
    }
}

structure! {
    /// EV-DO measurements.
    #[derive(Debug, PartialEq, Eq)]
    Hdr {
        pilot: Pilot => "Received signal and energy.",
        sinr: u8 => "Signal ratio.",
        io: i32 => "Interference.",
    }
}

structure! {
    /// LTE measurements.
    #[derive(Debug, PartialEq, Eq)]
    Lte {
        rssi: i8 => "Signal strength.",
        rsrq: i8 => "Reference signal quality.",
        rsrp: i16 => "Reference signal power.",
        snr: i16 => "Signal to noise ratio.",
    }
}

structure! {
    /// Extended TD-SCDMA measurements.
    #[derive(Debug, PartialEq, Eq)]
    Td {
        rssi: i32 => "Signal strength.",
        rscp: i32 => "Received code power.",
        ecio: i32 => "Pilot energy ratio.",
        sinr: i32 => "Signal ratio.",
    }
}

structure! {
    /// 5G NR measurements.
    #[derive(Debug, PartialEq, Eq)]
    Nr {
        rsrp: i16 => "Reference signal power.",
        snr: i16 => "Signal to noise ratio.",
    }
}

fields! {
    /// Signal strengths on each radio.
    #[derive(Debug, Default, PartialEq, Eq)]
    Info {
        required {}
        optional {
            0x10 cdma: Pilot => "CDMA.",
            0x11 hdr: Hdr => "EV-DO.",
            0x12 gsm: i8 => "GSM.",
            0x13 wcdma: Pilot => "WCDMA.",
            0x14 lte: Lte => "LTE.",
            0x15 td: i8 => "TD-SCDMA.",
            0x16 td_ext: Td => "Extended TD-SCDMA.",
            0x17 nr: Nr => "5G NR.",
            0x18 nr_rsrq: i16 => "5G NR reference signal quality.",
            0x19 rscp: i16 => "WCDMA received code power.",
        }
    }
}

structure! {
    /// Report timing.
    #[derive(Debug)]
    Timing {
        rate: u8 => "Reporting rate.",
        average: u8 => "Averaging period.",
    }
}

fields! {
    /// Signal reporting parameters.
    #[derive(Debug, Default)]
    Thresholds<'a> {
        required {}
        optional {
            0x10 rssi: Sequence<'a, i8> => "RSSI thresholds.",
            0x11 ecio: Sequence<'a, i16> => "Pilot energy thresholds.",
            0x12 sinr: Short<'a> => "Signal ratio thresholds.",
            0x13 snr: Sequence<'a, i16> => "LTE SNR thresholds.",
            0x14 io: Sequence<'a, i32> => "Interference thresholds.",
            0x15 rsrq: Sequence<'a, i8> => "Reference signal quality thresholds.",
            0x16 rsrp: Sequence<'a, i16> => "Reference signal power thresholds.",
            0x17 lte: Timing => "LTE report timing.",
            0x18 rscp: Sequence<'a, i8> => "Received code power thresholds.",
        }
    }
}

fields! {
    /// Technology-specific signal reporting parameters.
    #[derive(Debug, Default)]
    ThresholdsV2<'a> {
        required {}
        optional {
            0x10 cdma_rssi: Sequence<'a, i16> => "CDMA RSSI reporting thresholds.",
            0x11 cdma_rssi_delta: u16 => "CDMA RSSI delta.",
            0x12 cdma_ecio: Sequence<'a, i16> => "CDMA ECIO reporting thresholds.",
            0x13 cdma_ecio_delta: u16 => "CDMA ECIO delta.",
            0x14 hdr_rssi: Sequence<'a, i16> => "HDR RSSI reporting thresholds.",
            0x15 hdr_rssi_delta: u16 => "HDR RSSI delta.",
            0x16 hdr_ecio: Sequence<'a, i16> => "HDR ECIO reporting thresholds.",
            0x17 hdr_ecio_delta: u16 => "HDR ECIO delta.",
            0x18 hdr_sinr: Sequence<'a, i16> => "HDR SINR reporting thresholds.",
            0x19 hdr_sinr_delta: u16 => "HDR SINR delta.",
            0x1a hdr_io: Sequence<'a, i16> => "HDR IO reporting thresholds.",
            0x1b hdr_io_delta: u16 => "HDR IO delta.",
            0x1c gsm_rssi: Sequence<'a, i16> => "GSM RSSI reporting thresholds.",
            0x1d gsm_rssi_delta: u16 => "GSM RSSI delta.",
            0x1e wcdma_rssi: Sequence<'a, i16> => "WCDMA RSSI reporting thresholds.",
            0x1f wcdma_rssi_delta: u16 => "WCDMA RSSI delta.",
            0x20 wcdma_ecio: Sequence<'a, i16> => "WCDMA ECIO reporting thresholds.",
            0x21 wcdma_ecio_delta: u16 => "WCDMA ECIO delta.",
            0x22 lte_rssi: Sequence<'a, i16> => "LTE RSSI reporting thresholds.",
            0x23 lte_rssi_delta: u16 => "LTE RSSI delta.",
            0x24 lte_snr: Sequence<'a, i16> => "LTE SNR reporting thresholds.",
            0x25 lte_snr_delta: u16 => "LTE SNR delta.",
            0x26 lte_rsrq: Sequence<'a, i16> => "LTE RSRQ reporting thresholds.",
            0x27 lte_rsrq_delta: u16 => "LTE RSRQ delta.",
            0x28 lte_rsrp: Sequence<'a, i16> => "LTE RSRP reporting thresholds.",
            0x29 lte_rsrp_delta: u16 => "LTE RSRP delta.",
            0x2a lte: Timing => "LTE report timing.",
            0x33 nr_snr: Sequence<'a, i16> => "NR SNR reporting thresholds.",
            0x34 nr_snr_delta: u16 => "NR SNR delta.",
            0x35 nr_rsrp: Sequence<'a, i16> => "NR RSRP reporting thresholds.",
            0x36 nr_rsrp_delta: u16 => "NR RSRP delta.",
            0x37 nr: Timing => "NR report timing.",
            0x38 nr_rsrq: Sequence<'a, i16> => "NR RSRQ reporting thresholds.",
            0x39 nr_rsrq_delta: u16 => "NR RSRQ delta.",
            0x3a wcdma_rscp: Sequence<'a, i16> => "WCDMA RSCP reporting thresholds.",
            0x3b wcdma_rscp_delta: u16 => "WCDMA RSCP delta.",
        }
    }
}

fields! {
    /// Active radio interface selector.
    #[derive(Debug, PartialEq, Eq)]
    Radio {
        required { 0x01 radio: i8 => "Interface code." }
        optional {}
    }
}

structure! {
    /// Receive chain measurements.
    #[derive(Debug)]
    Rx {
        tuned: bool => "Receiver tuned.",
        power: i32 => "Received power.",
        ecio: i32 => "Pilot energy ratio.",
        rscp: i32 => "Received code power.",
        rsrp: i32 => "Reference signal power.",
        phase: u32 => "Signal phase.",
    }
}

structure! {
    /// Transmitter measurements.
    #[derive(Debug)]
    Tx {
        active: bool => "Transmitter in traffic.",
        power: i32 => "Transmitted power.",
    }
}

fields! {
    /// RF chain measurements.
    #[derive(Debug, Default)]
    Chains {
        required {}
        optional {
            0x10 rx0: Rx => "First receiver.",
            0x11 rx1: Rx => "Second receiver.",
            0x12 tx: Tx => "Transmitter.",
            0x15 rx2: Rx => "Third receiver.",
            0x16 rx3: Rx => "Fourth receiver.",
        }
    }
}

fields! {
    /// Discontinuous reception information.
    #[derive(Debug, Default)]
    Drx {
        required {}
        optional { 0x10 info: u32 => "DRX setting." }
    }
}
