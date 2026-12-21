//! IMS presence service (libqmi data/qmi-service-imsp.json).
use crate::radio::{Empty, fields, methods};
/// QRTR IMS presence service.
pub const SERVICE: u32 = 0x1f;
fields! {
    /// IMS presence state.
    #[derive(Debug, Default)]
    Presence {
        required {}
        optional { 0x10 state: u32 => "Enabler state." }
    }
}

methods! { SERVICE, 'a;
    /// Query the presence enabler state.
    GetPresence 0x0024 (Empty => Presence)
}
