//! IMS application registration and service availability.
//!
//! Protocol reference: libqmi data/qmi-service-imsa.json.
use crate::radio::{Bound, Empty, fields, methods, notices};
/// QRTR IMS application service.
pub const SERVICE: u32 = 0x21;
/// Registered with IMS.
pub const REGISTERED: u32 = 2;
/// Service available.
pub const AVAILABLE: u32 = 2;

fields! {
    /// Registration query result.
    #[derive(Default)]
    Registration<'a> {
        required {}
        optional {
            0x11 error: u16 => "Registration error code.",
            0x12 status: u32 => "IMS registration state.",
            0x13 detail: &'a [u8] => "Registration error string.",
            0x14 technology: u32 => "Access technology.",
        }
    }
}

fields! {
    /// Registration indication.
    #[derive(Default)]
    Update<'a> {
        required {}
        optional {
            0x10 error: u16 => "Registration error code.",
            0x11 status: u32 => "IMS registration state.",
            0x12 detail: &'a [u8] => "Registration error string.",
            0x13 technology: u32 => "Access technology.",
        }
    }
}

fields! {
    /// Service availability and transport.
    #[derive(Debug, Default, PartialEq, Eq)]
    Services {
        required {}
        optional {
            0x10 sms: u32 => "SMS status.",
            0x11 voice: u32 => "Voice status.",
            0x12 video: u32 => "Video telephony status.",
            0x13 sms_rat: u32 => "SMS access technology.",
            0x14 voice_rat: u32 => "Voice access technology.",
            0x15 video_rat: u32 => "Video telephony access technology.",
            0x16 tas: u32 => "UE to telephony application server status.",
            0x17 tas_rat: u32 => "Telephony server access technology.",
            0x18 sharing: u32 => "Video sharing status.",
            0x19 sharing_rat: u32 => "Video sharing access technology.",
        }
    }
}

fields! {
    /// Report registration and availability.
    #[derive(Debug, Default)]
    Indications {
        required {}
        optional {
            0x10 registration: bool => "IMS registration.",
            0x11 services: bool => "Service availability.",
        }
    }
}

methods! { SERVICE, 'a;
    /// Query IMS registration.
    GetRegistration 0x0020 (Empty => Registration<'a>)
    /// Query service availability.
    GetServices 0x0021 (Empty => Services)
    /// Set event subscriptions.
    Register 0x0022 (Indications => Empty)
    /// Select the IMS application subscription.
    BindSubscription 0x0033 (Bound => Empty)
    /// Query the selected subscription.
    GetSubscription 0x0034 (Empty => Bound)
}

notices! { SERVICE, 'a;
    /// IMS registration update.
    RegistrationChanged 0x0023 (Update<'a>)
    /// Service availability update.
    ServicesChanged 0x0024 (Services)
}
