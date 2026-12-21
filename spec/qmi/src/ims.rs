//! IP multimedia subsystem configuration. APNs are a fixed sequence
//! of six length-prefixed strings with no array count.
//!
//! Protocol reference: libqmi data/qmi-service-ims.json.
use crate::{
    ServiceResult,
    packed::{Element, Reader, Writer},
    radio::{Bind, Empty, Octets, Short, fields, methods, notices},
};
/// QRTR IMS settings service.
pub const SERVICE: u32 = 0x12;
/// Fixed policy access point table.
#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub struct Apns<'a>(pub [Short<'a>; 6]);
impl<'a> Element<'a> for Apns<'a> {
    fn read(r: &mut Reader<'a>) -> ServiceResult<Self> {
        let mut names = [Octets(&[]); 6];
        for name in &mut names {
            *name = Short::read(r)?;
        }
        Ok(Self(names))
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        for name in self.0 {
            name.write(w)?;
        }
        Ok(())
    }
}
fields! {
    /// Policy update or indication.
    #[derive(Default)]
    Policy<'a> {
        required {}
        optional {
            0x14 acs: u8 => "Auto-configuration priority.",
            0x15 isim: u8 => "IMS application priority.",
            0x16 nv: u8 => "Nonvolatile storage priority.",
            0x17 pco: u8 => "Protocol configuration priority.",
            0x18 services: u64 => "Service selection mask.",
            0x19 apns: Apns<'a> => "Access points by role.",
        }
    }
}

fields! {
    /// Additional IMS settings failure details.
    #[derive(Debug, Default)]
    Result {
        required {}
        optional { 0x10 error: u32 => "IMS settings error." }
    }
}

fields! {
    /// Current IMS policy.
    #[derive(Default)]
    Current<'a> {
        required {}
        optional {
            0x10 error: u32 => "IMS settings error.",
            0x15 acs: u8 => "Auto-configuration priority.",
            0x16 isim: u8 => "IMS application priority.",
            0x17 nv: u8 => "Nonvolatile storage priority.",
            0x18 pco: u8 => "Protocol configuration priority.",
            0x19 services: u64 => "Service selection mask.",
            0x1a apns: Apns<'a> => "Access points by role.",
        }
    }
}

fields! {
    /// IMS service selection.
    #[derive(Debug, Default, PartialEq, Eq)]
    Settings {
        required {}
        optional {
            0x10 voice: bool => "IMS voice over LTE.",
            0x11 video: bool => "IMS video telephony.",
            0x14 wifi: bool => "IMS voice over WLAN.",
            0x15 mode: u32 => "Call mode preference.",
            0x18 registration: bool => "IMS registration.",
            0x19 ut: bool => "Supplementary services over UT.",
            0x1a sms: bool => "SMS over IMS.",
            0x1c ussd: bool => "USSD over IMS.",
            0x1e presence: bool => "Presence service.",
            0x1f auto: bool => "Automatic configuration.",
            0x20 xdm: bool => "XML document management.",
            0x21 rcs: bool => "Rich communication services.",
            0x25 carrier: bool => "Carrier configuration.",
        }
    }
}

fields! {
    /// IMS service configuration response.
    #[derive(Debug, Default, PartialEq, Eq)]
    Services {
        required {}
        optional {
            0x11 voice: bool => "IMS voice.",
            0x12 video: bool => "IMS video telephony.",
            0x15 wifi: bool => "IMS voice over WLAN.",
            0x19 registration: bool => "IMS registration.",
            0x1a ut: bool => "Supplementary services over UT.",
            0x1b sms: bool => "SMS over IMS.",
            0x1d ussd: bool => "USSD over IMS.",
        }
    }
}

methods! { SERVICE, 'a;
    /// Apply policy source priorities.
    SetPolicy 0x0047 (Policy<'a> => Result)
    /// Query policy source priorities.
    GetPolicy 0x0048 (Empty => Current<'a>)
    /// Apply selected service options.
    SetServices 0x008f (Settings => Empty)
    /// Query active service options.
    GetServices 0x0090 (Empty => Services)
    /// Bind an IMS subscription.
    BindSubscription 0x0098 (Bind => Empty)
}

notices! { SERVICE, 'a;
    /// IMS policy notification.
    PolicyChanged 0x0049 (Policy<'a>)
    /// IMS service configuration notification.
    ServicesChanged 0x0091 (Settings)
}
