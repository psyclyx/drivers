//! Independent IMS service peers.
use crate::{Engine, Events, refuse};
use qcom_modem::ims::{Policy, Status};
use qmi::{
    Message, ServiceResult, code, ims, imsa, imsdcm as dcm, imsp,
    radio::{Bound, Empty, Octets},
};
use std::collections::BTreeSet;

/// IMS policy and service settings.
#[derive(Default)]
pub struct Ims {
    /// Current subscription.
    pub binding: Option<u32>,
    /// Settings applied by successful service changes.
    pub settings: ims::Settings,
    /// Reported policy.
    pub policy: Policy,
    /// Synthetic access point table.
    pub apns: Option<[Vec<u8>; 6]>,
    /// Setting-specific error. A nonzero value prevents policy changes.
    pub error: Option<u32>,
}
impl Engine for Ims {
    type Client = qcom_modem::Ims;
    fn respond(
        &mut self,
        msg: Message<'_>,
        dst: &mut [u8],
        events: &mut Events,
    ) -> ServiceResult<usize> {
        exchange!(msg, dst;
            ims::BindSubscription => |v| {
                self.binding = Some(v.subscription);
                Empty
            },
            ims::SetPolicy => |v| {
                if self.error.unwrap_or(0) == 0 {
                    let p = &mut self.policy;
                    p.acs = v.acs.or(p.acs);
                    p.isim = v.isim.or(p.isim);
                    p.nv = v.nv.or(p.nv);
                    p.pco = v.pco.or(p.pco);
                    p.services = v.services.or(p.services);
                    if let Some(names) = v.apns {
                        self.apns = Some(names.0.map(|n| n.0.to_vec()));
                    }
                    events.post(ims::PolicyChanged, v)?;
                }
                ims::Result { error: self.error }
            },
            ims::GetPolicy => |_| {
                let p = self.policy;
                let apns = self
                    .apns
                    .as_ref()
                    .map(|v| ims::Apns(v.each_ref().map(|n| Octets(n.as_slice()))));
                ims::Current {
                    error: self.error,
                    acs: p.acs,
                    isim: p.isim,
                    nv: p.nv,
                    pco: p.pco,
                    services: p.services,
                    apns,
                }
            },
            ims::SetServices => |v| {
                let s = &mut self.settings;
                s.voice = v.voice.or(s.voice);
                s.video = v.video.or(s.video);
                s.wifi = v.wifi.or(s.wifi);
                s.mode = v.mode.or(s.mode);
                s.registration = v.registration.or(s.registration);
                s.ut = v.ut.or(s.ut);
                s.sms = v.sms.or(s.sms);
                s.ussd = v.ussd.or(s.ussd);
                s.presence = v.presence.or(s.presence);
                s.auto = v.auto.or(s.auto);
                s.xdm = v.xdm.or(s.xdm);
                s.rcs = v.rcs.or(s.rcs);
                s.carrier = v.carrier.or(s.carrier);
                events.post(ims::ServicesChanged, v)?;
                Empty
            },
            ims::GetServices => |_| {
                let s = self.settings;
                ims::Services {
                    voice: s.voice,
                    video: s.video,
                    wifi: s.wifi,
                    registration: s.registration,
                    ut: s.ut,
                    sms: s.sms,
                    ussd: s.ussd,
                }
            },
        )
    }
}
/// IMS application notifications and status.
#[derive(Default)]
pub struct Registration {
    /// Active subscription.
    pub binding: Option<u32>,
    /// Notification configuration.
    pub selected: imsa::Indications,
    /// Application status.
    pub status: Status,
    /// Optional diagnostic text.
    pub detail: Option<Vec<u8>>,
    /// Reported availability.
    pub services: imsa::Services,
}
impl Engine for Registration {
    type Client = qcom_modem::Registration;
    fn respond(
        &mut self,
        msg: Message<'_>,
        dst: &mut [u8],
        _: &mut Events,
    ) -> ServiceResult<usize> {
        exchange!(msg, dst;
            imsa::GetRegistration => |_| imsa::Registration {
                error: self.status.error,
                status: self.status.status,
                technology: self.status.technology,
                detail: self.detail.as_deref(),
            },
            imsa::GetServices => |_| self.services,
            imsa::Register => |v| {
                self.selected.registration = v.registration.or(self.selected.registration);
                self.selected.services = v.services.or(self.selected.services);
                Empty
            },
            imsa::BindSubscription => |v| {
                self.binding = v.subscription;
                self.selected = imsa::Indications::default();
                Empty
            },
            imsa::GetSubscription => |_| Bound {
                subscription: self.binding,
            },
        )
    }
}
/// IMS presence enabler state.
#[derive(Default)]
pub struct Presence(pub Option<u32>);
impl Engine for Presence {
    type Client = qcom_modem::Presence;
    fn respond(
        &mut self,
        msg: Message<'_>,
        dst: &mut [u8],
        _: &mut Events,
    ) -> ServiceResult<usize> {
        exchange!(msg, dst;
            imsp::GetPresence => |_| imsp::Presence { state: self.0 },
        )
    }
}
/// IMS packet data contexts. The same identifier can occur in separate instances.
#[derive(Default)]
pub struct Contexts {
    /// Live modem assignments.
    pub active: BTreeSet<(Option<u32>, u8)>,
    /// Optional address supplied to each activation indication.
    pub address: Option<Vec<u8>>,
    /// Omit the optional identity fields on command responses.
    pub omit_identity: bool,
}
impl Engine for Contexts {
    type Client = qcom_modem::Contexts;
    fn respond(
        &mut self,
        msg: Message<'_>,
        dst: &mut [u8],
        events: &mut Events,
    ) -> ServiceResult<usize> {
        exchange!(msg, dst;
            dcm::Activate => |v| {
                let Some(id) = (1..=u8::MAX).find(|&id| !self.active.contains(&(v.instance, id)))
                else {
                    return refuse(dst, msg.header, code::NO_MEMORY);
                };
                self.active.insert((v.instance, id));
                let address = self.address.as_deref().map(|bytes| dcm::Address {
                    family: v.connection.family,
                    address: Octets(bytes),
                });
                events.post(
                    dcm::Activated,
                    dcm::Context {
                        id,
                        sequence: v.sequence,
                        address,
                        instance: v.instance,
                    },
                )?;
                if self.omit_identity {
                    dcm::Pending::default()
                } else {
                    dcm::Pending {
                        id: Some(id),
                        sequence: v.sequence,
                        instance: v.instance,
                    }
                }
            },
            dcm::Deactivate => |v| {
                if !self.active.remove(&(v.instance, v.id)) {
                    return refuse(dst, msg.header, code::INVALID_ID);
                }
                if self.omit_identity {
                    dcm::Closed::default()
                } else {
                    dcm::Closed {
                        id: Some(v.id),
                        instance: v.instance,
                    }
                }
            },
        )
    }
}
