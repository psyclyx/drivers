//! Packet service emulation with deferred activation, profile updates,
//! bearer selection, packet counters and notifications.
#![forbid(unsafe_code)]
mod others;
mod profiles;
use ipc_model::radio::Service;
pub use ipc_model::radio::{Mode, Peer};
pub use others::{Qos, Systems};
pub use profiles::Profiles;
use qcom_wds::{Binding, Map};
use qmi::{
    Builder, Header, Message, ServiceResult, Status,
    radio::{Bound, Fields, Method, Octets, Supported},
    wds::{self, runtime},
};

/// Independent modem-side WDS client.
pub struct Modem {
    /// Bound data endpoint.
    pub binding: Binding,
    /// Subscription chosen by this service.
    pub subscription: Option<u32>,
    /// Selected IP family.
    pub family: Option<u8>,
    /// Current packet handle.
    pub handle: Option<u32>,
    /// Next handle allocated on activation.
    pub next: u32,
    /// Active service state.
    pub state: u8,
    /// Delay a start until [`Self::complete`].
    pub defer: bool,
    /// Reject a start with the supplied termination detail.
    pub failure: Option<wds::End>,
    /// Access point used for the last start.
    pub apn: Vec<u8>,
    /// Optional status reports enabled by the client.
    pub indications: wds::Indications,
    /// Event selection.
    pub events: wds::events::Selection,
    /// Packet statistics returned on query.
    pub counters: runtime::Statistics,
    /// Current IPv4 address and routing parameters.
    pub v4: qcom_wds::V4,
    /// Current IPv6 address and routing parameters.
    pub v6: qcom_wds::V6,
    /// Negotiated MTU.
    pub mtu: Option<u32>,
    /// Automatic connection policy.
    pub autoconnect: wds::Autoconnect,
    /// Dormancy state.
    pub dormancy: u8,
    /// Stored packet data profiles.
    pub profiles: Profiles,
    /// Queryable current bearer.
    pub bearer: runtime::Bearer,
    /// Current and peak channel rates.
    pub rates: runtime::Channels,
    pending: Option<Header>,
    aborted: bool,
}
impl Default for Modem {
    fn default() -> Self {
        Self {
            binding: Binding::Implicit,
            subscription: None,
            family: None,
            handle: None,
            next: 1,
            state: wds::DISCONNECTED,
            defer: false,
            failure: None,
            apn: Vec::new(),
            indications: wds::Indications::default(),
            events: wds::events::Selection::default(),
            counters: runtime::Statistics::default(),
            v4: qcom_wds::V4 {
                address: Some(0xc000_0202),
                gateway: Some(0xc000_0201),
                prefix: Some(24),
                dns: [None, None],
            },
            v6: qcom_wds::V6 {
                address: Some(runtime::Ipv6 {
                    address: [0x20, 1, 0x0d, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
                    prefix: 64,
                }),
                gateway: None,
                dns: [None, None],
            },
            mtu: Some(1500),
            autoconnect: wds::Autoconnect {
                status: 0,
                roaming: None,
            },
            dormancy: 2,
            profiles: Profiles::default(),
            bearer: runtime::Bearer {
                network: 2,
                rat: 0x10,
                options: 0,
            },
            rates: runtime::Channels {
                tx: 0,
                rx: 0,
                peak_tx: 1_000_000,
                peak_rx: 2_000_000,
            },
            pending: None,
            aborted: false,
        }
    }
}
fn reject(b: &mut [u8], h: Header, code: u16) -> ServiceResult<usize> {
    qmi::respond(b, h, Status::failure(code))
}
impl Modem {
    fn dial(&mut self, b: &mut [u8], h: Header) -> ServiceResult<usize> {
        if self.aborted {
            self.aborted = false;
            self.state = wds::DISCONNECTED;
            return reject(b, h, 4);
        }
        if let Some(end) = self.failure {
            let mut w = Builder::new(b, h.response())?;
            w.status(Status::failure(14))?;
            end.put(&mut w)?;
            self.state = wds::DISCONNECTED;
            return Ok(w.finish()?);
        }
        let handle = self.next;
        self.next = self.next.wrapping_add(1);
        self.handle = Some(handle);
        self.state = wds::CONNECTED;
        wds::Start.success(b, h, wds::Started { handle })
    }
    /// Deliver the pending start response. Returns false when no call is pending.
    pub fn complete(peer: &mut Peer<Self>) -> ServiceResult<bool> {
        let Some(h) = peer.service.pending.take() else {
            return Ok(false);
        };
        let mut b = vec![0; peer.mtu];
        let n = peer.service.dial(&mut b, h)?;
        b.truncate(n);
        peer.incoming.push_back(b);
        Ok(true)
    }
    /// Apply one call transition and deliver its service event.
    pub fn link(peer: &mut Peer<Self>, state: u8, reconfigure: bool) -> ServiceResult<()> {
        peer.service.state = state;
        if state == wds::DISCONNECTED {
            peer.service.handle = None;
        }
        peer.post(
            wds::StatusChanged,
            wds::LinkChange {
                change: wds::Change { state, reconfigure },
                reason: None,
                detail: None,
                family: peer.service.family,
                bearer: Some(1),
                xlat: Some(false),
                technology: None,
            },
        )
    }
    fn settings(&self) -> runtime::Settings<'_> {
        let mut s = runtime::Settings {
            family: self.family,
            apn: Some(&self.apn),
            mtu: self.mtu,
            ..Default::default()
        };
        if self.family == Some(wds::IPV6) {
            s.address6 = self.v6.address;
            s.gateway6 = self.v6.gateway;
            [s.dns6, s.dns6_alt] = self.v6.dns;
        } else {
            s.address = self.v4.address;
            s.gateway = self.v4.gateway;
            s.netmask = self
                .v4
                .prefix
                .map(|n| u32::MAX.checked_shl(32 - u32::from(n.min(32))).unwrap_or(0));
            [s.dns, s.dns_alt] = self.v4.dns;
        }
        s
    }
}
impl Service for Modem {
    fn respond(&mut self, m: Message<'_>, b: &mut [u8]) -> ServiceResult<usize> {
        let h = m.header;
        match h.id {
            wds::Reset::ID => {
                wds::Reset.request(m)?;
                self.binding = Binding::Implicit;
                self.subscription = None;
                self.family = None;
                self.events = wds::events::Selection::default();
                self.indications = wds::Indications::default();
            }
            wds::BindSubscription::ID => {
                self.subscription = Some(wds::BindSubscription.request(m)?.subscription);
            }
            wds::GetSubscription::ID => {
                wds::GetSubscription.request(m)?;
                return wds::GetSubscription.success(
                    b,
                    h,
                    Bound {
                        subscription: self.subscription,
                    },
                );
            }
            wds::BindPort::ID => self.binding = Binding::Port(wds::BindPort.request(m)?.port),
            wds::BindMux::ID => {
                let v = wds::BindMux.request(m)?;
                let (Some(endpoint), Some(mux)) = (v.endpoint, v.mux) else {
                    return reject(b, h, 48);
                };
                self.binding = Binding::Mux(Map { endpoint, mux }, v.client);
            }
            wds::SetFamily::ID => self.family = Some(wds::SetFamily.request(m)?.family),
            wds::Configure::ID => self.events = wds::Configure.request(m)?,
            wds::Register::ID => self.indications = wds::Register.request(m)?,
            wds::GetSupported::ID => {
                wds::GetSupported.request(m)?;
                let mut bits = [0; 23];
                for n in [
                    0, 1, 2, 3, 0x1e, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29,
                    0x2a, 0x2b, 0x2c, 0x2d, 0x30, 0x34, 0x37, 0x44, 0x49, 0x4a, 0x4d, 0x51, 0x6c,
                    0x85, 0x86, 0x89, 0x92, 0x93, 0x94, 0xa2, 0xa7, 0xaf, 0xb0,
                ] {
                    bits[n / 8] |= 1 << (n % 8);
                }
                return wds::GetSupported.success(
                    b,
                    h,
                    Supported {
                        bits: Some(Octets(&bits)),
                    },
                );
            }
            wds::Start::ID => {
                let v = wds::Start.request(m)?;
                if self.handle.is_some() || self.pending.is_some() {
                    return reject(b, h, 26);
                }
                if v.family != self.family && v.family.is_some() {
                    return reject(b, h, 48);
                }
                self.apn = v.apn.unwrap_or_default().to_vec();
                if self.defer {
                    self.pending = Some(h);
                    self.state = wds::AUTHENTICATING;
                    return Ok(0);
                }
                return self.dial(b, h);
            }
            wds::Abort::ID => {
                let tx = wds::Abort.request(m)?.id;
                if self.pending.is_none_or(|q| q.transaction != tx) {
                    return reject(b, h, 26);
                }
                self.aborted = true;
            }
            wds::Stop::ID => {
                let v = wds::Stop.request(m)?;
                if self.handle != Some(v.handle) {
                    return reject(b, h, 9);
                }
                if v.disable_autoconnect == Some(true) {
                    self.autoconnect.status = 0;
                }
                self.handle = None;
                self.state = wds::DISCONNECTED;
                self.apn.clear();
            }
            wds::GetStatus::ID => {
                wds::GetStatus.request(m)?;
                return wds::GetStatus.success(b, h, wds::LinkStatus { state: self.state });
            }
            wds::GetSettings::ID => {
                wds::GetSettings.request(m)?;
                if self.handle.is_none() {
                    return reject(b, h, 9);
                }
                return wds::GetSettings.success(b, h, self.settings());
            }
            wds::GetRates::ID => {
                wds::GetRates.request(m)?;
                return wds::GetRates.success(b, h, runtime::Rates { rates: self.rates });
            }
            wds::GetStatistics::ID => {
                wds::GetStatistics.request(m)?;
                return wds::GetStatistics.success(b, h, self.counters);
            }
            wds::ResetStatistics::ID => {
                wds::ResetStatistics.request(m)?;
                self.counters = runtime::Statistics::default();
            }
            wds::Dormant::ID => {
                wds::Dormant.request(m)?;
                self.dormancy = 1;
            }
            wds::Active::ID => {
                wds::Active.request(m)?;
                self.dormancy = 2;
            }
            wds::GetDormancy::ID => {
                wds::GetDormancy.request(m)?;
                return wds::GetDormancy.success(
                    b,
                    h,
                    runtime::Dormancy {
                        status: self.dormancy,
                    },
                );
            }
            wds::GetAutoconnect::ID => {
                wds::GetAutoconnect.request(m)?;
                return wds::GetAutoconnect.success(b, h, self.autoconnect);
            }
            wds::SetAutoconnect::ID => self.autoconnect = wds::SetAutoconnect.request(m)?,
            wds::GetBearer::ID => {
                wds::GetBearer.request(m)?;
                return wds::GetBearer.success(
                    b,
                    h,
                    runtime::Bearers {
                        current: self.bearer,
                        last: None,
                    },
                );
            }
            wds::GetTechnology::ID => {
                wds::GetTechnology.request(m)?;
                return wds::GetTechnology.success(
                    b,
                    h,
                    runtime::Technology {
                        current: 10,
                        last: None,
                    },
                );
            }
            wds::GetThrottle::ID => {
                wds::GetThrottle.request(m)?;
                return wds::GetThrottle.success(
                    b,
                    h,
                    runtime::Limits {
                        limits: Some(qmi::packed::Sequence::new(&[])),
                    },
                );
            }
            wds::GetAttach::ID => {
                wds::GetAttach.request(m)?;
                return wds::GetAttach.success(
                    b,
                    h,
                    runtime::Attach {
                        apn: Some(&self.apn),
                        family: self.family,
                        over_air: Some(true),
                    },
                );
            }
            _ => return self.profiles.respond(m, b),
        }
        qmi::respond(b, h, Status::OK)
    }
}
