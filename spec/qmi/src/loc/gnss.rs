//! Satellite status, raw observables and broadcast polynomials.
//! Fractional quantities use binary32 bits unless marked binary64.
//! Check validity masks before using individual fields.
use crate::{
    packed::Sequence,
    radio::{fields, structure},
};

structure! {
    /// One visible satellite.
    #[derive(Default)]
    Satellite {
        valid: u32 => "Valid fields in declaration order, least significant first.",
        system: u32 => "Constellation.",
        id: u16 => "Satellite number.",
        health: u8 => "Health.",
        status: u32 => "Tracking state.",
        data: u8 => "Navigation data flags.",
        elevation: u32 => "Elevation in degrees.",
        azimuth: u32 => "Azimuth in degrees.",
        snr: u32 => "Signal to noise ratio in dB Hz.",
    }
}

fields! {
    /// Satellites in view.
    #[derive(Default)]
    Sky<'a> {
        required { 0x01 assumed: bool => "Altitude assumed." }
        optional {
            0x10 satellites: Sequence<'a, Satellite> => "Satellite information.",
        }
    }
}

fields! {
    /// One NMEA notification.
    Sentence<'a> {
        required { 0x01 text: &'a [u8] => "NMEA sentence." }
        optional {}
    }
}

fields! {
    /// Constellation masks.
    #[derive(Debug, Default)]
    Constellations {
        required {}
        optional {
            0x10 observations: u64 => "Raw measurements.",
            0x11 polynomials: u64 => "Satellite polynomials.",
        }
    }
}

structure! {
    /// Receiver oscillator.
    #[derive(Default)]
    Clock {
        drift: u32 => "Clock drift in metres per second.",
        error: u32 => "Uncertainty in metres per second.",
        source: u32 => "Frequency source.",
    }
}

structure! {
    /// UTC adjustment.
    #[derive(Default)]
    Leap {
        seconds: u8 => "GPS to UTC adjustment.",
        error: u8 => "Zero when known.",
    }
}

structure! {
    /// Inter-system bias.
    #[derive(Default)]
    Bias {
        valid: u8 => "Valid fields.",
        offset: u32 => "Time bias.",
        error: u32 => "Uncertainty.",
    }
}

structure! {
    /// System-specific time.
    #[derive(Default)]
    Time {
        system: u32 => "Constellation.",
        week: u16 => "Current week.",
        millis: u32 => "Milliseconds.",
        bias: u32 => "Receiver clock bias.",
        error: u32 => "Time uncertainty.",
    }
}

structure! {
    /// GLONASS time.
    #[derive(Default)]
    Glonass {
        cycle: u8 => "Four-year cycle.",
        days: u16 => "Days.",
        millis: u32 => "Milliseconds.",
        bias: u32 => "Receiver clock bias.",
        error: u32 => "Time uncertainty.",
    }
}

structure! {
    /// Modem reference time.
    #[derive(Default)]
    Reference {
        counter: u32 => "Frequency counter.",
        valid: u8 => "RTC valid.",
        rtc: u64 => "RTC in milliseconds.",
        source: u32 => "Time reference.",
    }
}

structure! {
    /// Satellite time and range rate.
    #[derive(Default)]
    Tracking {
        millis: u32 => "Integer milliseconds.",
        fraction: u32 => "Fractional milliseconds.",
        error: u32 => "Timing uncertainty.",
        doppler: u32 => "Doppler shift.",
        doppler_error: u32 => "Doppler uncertainty.",
        acceleration_valid: u8 => "Doppler acceleration present.",
        acceleration: u32 => "Doppler acceleration.",
    }
}

structure! {
    /// One satellite observable.
    #[derive(Default)]
    Measurement {
        id: u16 => "Satellite ID.",
        frequency: u8 => "GLONASS frequency.",
        state: u32 => "Processing status.",
        valid: u16 => "Valid fields.",
        health: u8 => "Satellite health.",
        data: u8 => "Navigation data.",
        valid_status: u64 => "Defined status bits.",
        status: u64 => "Measurement flags, including exclusions.",
        cno: u16 => "Carrier to noise ratio in tenths of a dB Hz.",
        loss: u16 => "GLONASS RF loss in tenths of a dB.",
        latency: i32 => "Age in milliseconds.",
        tracking: Tracking => "Time and Doppler.",
        lost_lock: u8 => "Signal lock lost.",
        multipath: u32 => "Multipath estimate in metres.",
        speed: u32 => "Carrier speed in metres per second.",
        speed_error: u32 => "Speed uncertainty.",
        phase: u64 => "Carrier phase (binary64).",
        slips: u8 => "Cycle slip count.",
        azimuth: u32 => "Satellite azimuth.",
        elevation: u32 => "Satellite elevation.",
    }
}

impl Measurement {
    /// Any of the ten high exclusion bits disqualifies a measurement.
    /// Other validity fields must be checked separately.
    pub const fn excluded(&self) -> bool {
        self.status >> 54 != 0
    }
}
fields! {
    /// One fragment of an observation epoch.
    #[derive(Default)]
    Epoch<'a> {
        required {
            0x01 sequence: u8 => "Message sequence number.",
            0x02 total: u8 => "Messages in this epoch.",
            0x03 system: u32 => "Constellation.",
        }
        optional {
            0x10 clock: Clock => "Clock frequency.",
            0x11 leap: Leap => "Leap second data.",
            0x12 gps_glonass: Bias => "GPS and GLONASS bias.",
            0x13 gps_beidou: Bias => "GPS and BeiDou bias.",
            0x14 gps_galileo: Bias => "GPS and Galileo bias.",
            0x15 beidou_glonass: Bias => "BeiDou and GLONASS bias.",
            0x16 galileo_glonass: Bias => "Galileo and GLONASS bias.",
            0x17 galileo_beidou: Bias => "Galileo and BeiDou bias.",
            0x18 time: Time => "System clock.",
            0x19 glonass: Glonass => "GLONASS clock.",
            0x1a reference: Reference => "Reference counter.",
            0x1b measurements: Sequence<'a, Measurement> => "Measurements.",
            0x1c resets: u32 => "Clock discontinuity counter.",
        }
    }
}

fields! {
    /// Satellite position and clock model.
    #[derive(Default)]
    Polynomial {
        required {
            0x01 id: u16 => "Satellite ID.",
            0x02 reference: u64 => "Reference time (binary64).",
            0x03 valid: u16 => "Valid flags.",
            0x04 flags: u16 => "Polynomial status.",
        }
        optional {
            0x10 xyz: [u8; 24] => "Three little-endian binary64 origin coefficients.",
            0x11 position: [u8; 72] => "Nine little-endian binary64 higher-order coefficients.",
            0x12 clock: [u8; 16] => "Four little-endian binary32 clock bias coefficients.",
            0x13 frequency: u8 => "GLONASS frequency.",
            0x14 issue: u16 => "Ephemeris issue.",
            0x15 enhanced_issue: u32 => "Enhanced issue.",
            0x16 error: u32 => "Satellite position uncertainty.",
            0x17 ionosphere: u32 => "Ionospheric delay.",
            0x18 ionosphere_rate: u32 => "Ionospheric delay rate.",
            0x19 sbas: u32 => "SBAS ionospheric delay.",
            0x1a sbas_rate: u32 => "SBAS delay rate.",
            0x1b troposphere: u32 => "Tropospheric delay.",
            0x1c elevation: u32 => "Elevation.",
            0x1d elevation_rate: u32 => "Elevation rate.",
            0x1e elevation_error: u32 => "Elevation uncertainty.",
            0x1f velocity: [u8; 96] => "Twelve little-endian binary64 velocity coefficients.",
        }
    }
}
