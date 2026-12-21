//! Radio service state and detailed registration reports. A field with a
//! validity flag occupies the same bytes even while marked unavailable.
use super::{Barring, Base, CdmaId, Digits, Plmn};
use crate::{
    ServiceResult,
    packed::{Element, Reader, Writer},
    radio::{fields, structure},
};

/// One explicitly qualified value within a packed record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Valid<T> {
    /// Whether the service supplied a current value.
    pub valid: bool,
    /// Encoded contents, including when unavailable.
    pub raw: T,
}
impl<T> Valid<T> {
    /// Discard unspecified contents of an absent value.
    pub fn get(self) -> Option<T> {
        self.valid.then_some(self.raw)
    }
}
impl<'a, T: Element<'a>> Element<'a> for Valid<T> {
    fn read(r: &mut Reader<'a>) -> ServiceResult<Self> {
        Ok(Self {
            valid: bool::read(r)?,
            raw: T::read(r)?,
        })
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        self.valid.write(w)?;
        self.raw.write(w)
    }
}

structure! {
    /// CDMA service status.
    #[derive(Debug, PartialEq, Eq)]
    Service {
        status: u8 => "Service status.",
        preferred: u8 => "Preferred data path.",
    }
}

structure! {
    /// 3GPP service status.
    #[derive(Debug, PartialEq, Eq)]
    Status {
        status: u8 => "Service status.",
        actual: u8 => "Unrestricted status.",
        preferred: u8 => "Preferred data path.",
    }
}

structure! {
    /// Common registration information.
    #[derive(Debug, PartialEq, Eq)]
    Common {
        domain: Valid<u8> => "Selected service domain.",
        capability: Valid<u8> => "Available service domains.",
        roaming: Valid<u8> => "Roaming state.",
        forbidden: Valid<u8> => "Forbidden network indication.",
    }
}

structure! {
    /// Country and network identifiers.
    #[derive(Debug, PartialEq, Eq)]
    Identity {
        mcc: [u8; 3] => "Country digits.",
        mnc: [u8; 3] => "Network digits with optional filler.",
    }
}

impl Identity {
    /// Convert ASCII digits while retaining the width of the network code.
    pub fn digits(self) -> Option<Digits> {
        fn parse(v: &[u8]) -> Option<u16> {
            v.iter().try_fold(0u16, |n, &d| {
                d.is_ascii_digit().then(|| 10 * n + u16::from(d - b'0'))
            })
        }
        let three = self.mnc[2] != 0xff;
        let plmn = Plmn {
            mcc: parse(&self.mcc)?,
            mnc: parse(&self.mnc[..if three { 3 } else { 2 }])?,
        };
        Some(Digits { plmn, three })
    }
}
structure! {
    /// CDMA registration details.
    #[derive(Debug, PartialEq, Eq)]
    Cdma {
        service: Common => "Common state.",
        prl: Valid<u8> => "Preferred roaming list match.",
        revision: Valid<u8> => "Protocol revision.",
        base_revision: Valid<u8> => "Base station protocol revision.",
        concurrent: Valid<u8> => "Concurrent service support.",
        system: Valid<CdmaId> => "System and network identifiers.",
        base: Valid<Base> => "Base station location.",
        zone: Valid<u16> => "Packet zone.",
        identity: Valid<Identity> => "Country and network.",
    }
}

structure! {
    /// EV-DO registration details.
    #[derive(Debug, PartialEq, Eq)]
    Hdr {
        service: Common => "Common state.",
        prl: Valid<u8> => "Preferred roaming list match.",
        personality: Valid<u8> => "Operational personality.",
        revision: Valid<u8> => "Protocol revision.",
        system: Valid<[u8;16]> => "IS-856 system identifier.",
    }
}

structure! {
    /// Registration rejection.
    #[derive(Debug, PartialEq, Eq)]
    Reject {
        domain: u8 => "Service domain.",
        cause: u8 => "Rejection reason.",
    }
}

structure! {
    /// 3GPP registration.
    #[derive(Debug, PartialEq, Eq)]
    Registration {
        service: Common => "Common state.",
        lac: Valid<u16> => "Location area code.",
        cell: Valid<u32> => "Cell identifier.",
        reject: Valid<Reject> => "Network rejection.",
        identity: Valid<Identity> => "Country and network.",
    }
}

structure! {
    /// GSM details.
    #[derive(Debug, PartialEq, Eq)]
    Gsm {
        registration: Registration => "Registration state.",
        egprs: Valid<u8> => "Enhanced packet data.",
        dtm: Valid<u8> => "Dual transfer support.",
    }
}

structure! {
    /// WCDMA details.
    #[derive(Debug, PartialEq, Eq)]
    Wcdma {
        registration: Registration => "Registration state.",
        call: Valid<u8> => "High speed call status.",
        service: Valid<u8> => "High speed service.",
        scrambling: Valid<u16> => "Primary scrambling code.",
    }
}

structure! {
    /// LTE or NR details.
    #[derive(Debug, PartialEq, Eq)]
    Broadband {
        registration: Registration => "Registration state.",
        tac: Valid<u16> => "Tracking area code.",
    }
}

structure! {
    /// TD-SCDMA details.
    #[derive(Debug, PartialEq, Eq)]
    Td {
        registration: Registration => "Registration state.",
        call: Valid<u8> => "High speed call status.",
        service: Valid<u8> => "High speed service.",
        parameter: Valid<u16> => "Cell parameter identifier.",
        broadcast: Valid<u32> => "Broadcast support.",
        cs: Valid<i32> => "Circuit call barring.",
        ps: Valid<i32> => "Packet call barring.",
        cipher: Valid<u8> => "Cipher domain.",
    }
}

structure! {
    /// CDMA area details.
    #[derive(Debug, PartialEq, Eq)]
    CdmaArea {
        index: u16 => "Geographic index.",
        period: u16 => "Registration period.",
    }
}

structure! {
    /// Cell broadcast details.
    #[derive(Debug, PartialEq, Eq)]
    Area {
        index: u16 => "Geographic index.",
        broadcast: u32 => "Cell broadcast support.",
    }
}

fields! {
    /// System information query response.
    #[derive(Debug, Default)]
    Info {
        required {}
        optional {
            0x10 cdma: Service => "CDMA service.",
            0x11 hdr: Service => "EV-DO service.",
            0x12 gsm: Status => "GSM service.",
            0x13 wcdma: Status => "WCDMA service.",
            0x14 lte: Status => "LTE service.",
            0x15 cdma_info: Cdma => "CDMA registration.",
            0x16 hdr_info: Hdr => "EV-DO registration.",
            0x17 gsm_info: Gsm => "GSM registration.",
            0x18 wcdma_info: Wcdma => "WCDMA registration.",
            0x19 lte_info: Broadband => "LTE registration.",
            0x1a cdma_area: CdmaArea => "CDMA geographic area.",
            0x1b hdr_area: u16 => "EV-DO geographic index.",
            0x1c gsm_area: Area => "GSM geographic area.",
            0x1d wcdma_area: Area => "WCDMA geographic area.",
            0x1e lte_area: u16 => "LTE geographic index.",
            0x1f gsm_barring: Barring => "GSM call barring.",
            0x20 wcdma_barring: Barring => "WCDMA call barring.",
            0x21 lte_voice: u8 => "LTE voice support.",
            0x22 gsm_cipher: u8 => "GSM cipher domain.",
            0x23 wcdma_cipher: u8 => "WCDMA cipher domain.",
            0x24 td: Status => "TD-SCDMA service.",
            0x25 td_info: Td => "TD-SCDMA registration.",
            0x26 embms: u8 => "LTE broadcast coverage.",
            0x27 sim_reject: u32 => "SIM rejection reason.",
            0x29 ims_voice: u8 => "IMS voice support.",
            0x2a lte_domain: u32 => "LTE voice domain.",
            0x2b registration_zone: u16 => "CDMA registration zone.",
            0x2c gsm_rac: u8 => "GSM routing area code.",
            0x2d wcdma_rac: u8 => "WCDMA routing area code.",
            0x2e cdma_mcc: u16 => "Resolved CDMA country code.",
            0x2f restriction: u32 => "Network selection restriction.",
            0x31 lte_registration: u32 => "LTE registration domain.",
            0x34 trace: u16 => "Broadcast trace identifier.",
            0x44 lte_access: u32 => "LTE cell access state.",
            0x4a nr: Status => "NR service.",
            0x4b nr_info: Broadband => "NR registration.",
            0x4e endc: u8 => "Dual connectivity availability.",
            0x4f restriction_nr: u8 => "NR dual connectivity restriction.",
            0x50 tac_nr: [u8; 3] => "Full NR tracking area code.",
        }
    }
}

fields! {
    /// System information indication.
    #[derive(Debug, Default)]
    Update {
        required {}
        optional {
            0x10 cdma: Service => "CDMA service.",
            0x11 hdr: Service => "EV-DO service.",
            0x12 gsm: Status => "GSM service.",
            0x13 wcdma: Status => "WCDMA service.",
            0x14 lte: Status => "LTE service.",
            0x15 cdma_info: Cdma => "CDMA registration.",
            0x16 hdr_info: Hdr => "EV-DO registration.",
            0x17 gsm_info: Gsm => "GSM registration.",
            0x18 wcdma_info: Wcdma => "WCDMA registration.",
            0x19 lte_info: Broadband => "LTE registration.",
            0x1a cdma_area: CdmaArea => "CDMA geographic area.",
            0x1b hdr_area: u16 => "EV-DO geographic index.",
            0x1c gsm_area: Area => "GSM geographic area.",
            0x1d wcdma_area: Area => "WCDMA geographic area.",
            0x1e lte_area: u16 => "LTE geographic index.",
            0x1f gsm_barring: Barring => "GSM call barring.",
            0x20 wcdma_barring: Barring => "WCDMA call barring.",
            0x21 lte_voice: u8 => "LTE voice support.",
            0x22 gsm_cipher: u8 => "GSM cipher domain.",
            0x23 wcdma_cipher: u8 => "WCDMA cipher domain.",
            0x24 unchanged: u8 => "PLMN unchanged flag.",
            0x25 td: Status => "TD-SCDMA service.",
            0x26 td_info: Td => "TD-SCDMA registration.",
            0x27 embms: u8 => "LTE broadcast coverage.",
            0x28 sim_reject: u32 => "SIM rejection reason.",
            0x4c nr: Status => "NR service.",
            0x4d nr_info: Broadband => "NR registration.",
            0x50 endc: u8 => "Dual connectivity availability.",
            0x51 restriction_nr: u8 => "NR dual connectivity restriction.",
            0x52 tac_nr: [u8; 3] => "Full NR tracking area code.",
        }
    }
}
