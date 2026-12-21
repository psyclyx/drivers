//! QoS and DSD peers.
use super::reject;
use ipc_model::radio::Service;
use qmi::{
    Message, ServiceResult, Status, dsd,
    packed::Sequence,
    qos,
    radio::{Bound, Method},
};

/// Modem QoS service.
#[derive(Default)]
pub struct Qos {
    /// Bound endpoint.
    pub mapping: Option<qos::Mux>,
    /// Subscription in use.
    pub subscription: Option<u32>,
    /// Advertised network support.
    pub supported: bool,
    /// Queryable flow states.
    pub flows: Vec<(u32, u8)>,
}
impl Service for Qos {
    fn respond(&mut self, m: Message<'_>, b: &mut [u8]) -> ServiceResult<usize> {
        let h = m.header;
        match h.id {
            qos::Reset::ID => {
                qos::Reset.request(m)?;
                self.subscription = None;
                self.mapping = None;
            }
            qos::BindSubscription::ID => {
                self.subscription = Some(qos::BindSubscription.request(m)?.subscription);
            }
            qos::GetSubscription::ID => {
                qos::GetSubscription.request(m)?;
                return qos::GetSubscription.success(
                    b,
                    h,
                    Bound {
                        subscription: self.subscription,
                    },
                );
            }
            qos::BindMux::ID => self.mapping = Some(qos::BindMux.request(m)?),
            qos::GetNetwork::ID => {
                qos::GetNetwork.request(m)?;
                return qos::GetNetwork.success(
                    b,
                    h,
                    qos::Network {
                        supported: self.supported,
                    },
                );
            }
            qos::GetFlow::ID => {
                let id = qos::GetFlow.request(m)?.id;
                let status = self.flows.iter().find(|f| f.0 == id).map_or(3, |f| f.1);
                return qos::GetFlow.success(b, h, qos::Status { status });
            }
            _ => return reject(b, h, qmi::code::NOT_SUPPORTED),
        }
        qmi::respond(b, h, Status::OK)
    }
}
/// Modem data system determination service.
#[derive(Default)]
pub struct Systems {
    /// Available data systems, highest priority first.
    pub available: Vec<dsd::System>,
    /// Status notifications requested.
    pub reports: bool,
    /// Configured access point names and type masks.
    pub apns: Vec<(Vec<u8>, u64)>,
}
impl Service for Systems {
    fn respond(&mut self, m: Message<'_>, b: &mut [u8]) -> ServiceResult<usize> {
        let h = m.header;
        match h.id {
            dsd::GetSystems::ID => {
                dsd::GetSystems.request(m)?;
                return dsd::GetSystems.success(
                    b,
                    h,
                    dsd::Systems {
                        available: Some(Sequence::new(&self.available)),
                    },
                );
            }
            dsd::Register::ID => {
                if let Some(v) = dsd::Register.request(m)?.enabled {
                    self.reports = v;
                }
            }
            dsd::SetApn::ID => {
                let v = dsd::SetApn.request(m)?.entry;
                self.apns.retain(|a| a.0 != v.name.0);
                self.apns.push((v.name.0.to_vec(), v.kinds));
            }
            dsd::GetApn::ID => {
                let kind = dsd::GetApn.request(m)?.kind;
                let mask = 1u64.checked_shl(kind).unwrap_or(0);
                let name = self
                    .apns
                    .iter()
                    .find(|a| a.1 & mask != 0)
                    .map(|a| a.0.as_slice());
                return dsd::GetApn.success(b, h, dsd::Apn { name });
            }
            _ => return reject(b, h, qmi::code::NOT_SUPPORTED),
        }
        qmi::respond(b, h, Status::OK)
    }
}
