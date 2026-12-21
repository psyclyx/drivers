//! Administrative and control channel responders.
use super::{Fault, Model, Service};
use hw::Kind;
use qmap::{
    Mode,
    control::{Command, Kind as Type},
    dfc::{Body, Packet},
};
use qmi::{Message, ServiceResult, Status, data::Endpoint, dfc, dpm, packed::Sequence, wda};
impl Model {
    pub(crate) fn control_packet(&mut self, b: &[u8]) -> Result<Vec<u8>, Kind> {
        let frame = Mode::Plain.parse(b).map_err(|_| Kind::Invalid)?;
        let cmd = Command::parse(frame).map_err(|_| Kind::Invalid)?;
        let p = Packet::parse(cmd).map_err(|_| Kind::Invalid)?;
        if p.kind != Type::Request {
            return Err(Kind::Invalid);
        }
        let body = match p.body {
            Body::Configure(c) => {
                self.bound = Some(Endpoint {
                    kind: c.endpoint,
                    interface: c.interface,
                });
                p.body
            }
            Body::Query(id) => {
                let g = self
                    .grants
                    .iter()
                    .find(|g| g.key.mux == p.mux && g.key.bearer == id);
                Body::Reply(id, g.map(|g| g.value))
            }
            _ => return Err(Kind::Unsupported),
        };
        let mut out = vec![0; qmap::dfc::MAX];
        let n = Packet {
            kind: Type::Ack,
            body,
            ..p
        }
        .write(&mut out)
        .map_err(|_| Kind::Invalid)?;
        out.truncate(n);
        Ok(out)
    }
    pub(crate) fn request(
        &mut self,
        svc: Service,
        b: &[u8],
        fault: Option<Fault>,
    ) -> Result<Vec<u8>, Kind> {
        let msg = Message::parse(b).map_err(|_| Kind::Invalid)?;
        let mut out = vec![0; 1024];
        let result = if let Some(Fault::Reject(code)) = fault {
            qmi::respond(&mut out, msg.header, Status::failure(code))
        } else {
            self.respond(svc, msg, &mut out)
        };
        out.truncate(result.map_err(|_| Kind::Invalid)?);
        Ok(out)
    }
    fn respond(&mut self, svc: Service, msg: Message<'_>, dst: &mut [u8]) -> ServiceResult<usize> {
        let req = msg.header;
        match svc {
            Service::Ports => {
                self.opened = matches!(dpm::Request::parse(msg)?, dpm::Request::Open(_));
            }
            Service::Admin => {
                let response = match wda::Request::parse(msg)? {
                    wda::Request::Set(format, ep) => {
                        self.bound = ep;
                        self.current.format = format;
                        wda::Reply::Format(self.current)
                    }
                    wda::Request::Get(_) => wda::Reply::Format(self.current),
                    wda::Request::Power(ep, value) => {
                        self.bound = Some(ep);
                        wda::Reply::Power(value.map(|v| v & (wda::FLOW | wda::MARKERS)))
                    }
                    wda::Request::Enable(on) => {
                        self.sleeping = on;
                        wda::Reply::Done
                    }
                    wda::Request::Loopback(v) => {
                        self.config.loopback = v.enabled;
                        wda::Reply::Done
                    }
                    wda::Request::Capability(ep, v) => {
                        self.bound = Some(ep);
                        wda::Reply::Capability(v)
                    }
                    wda::Request::Ethernet => wda::Reply::Ethernet(Some(1)),
                };
                return response.write(dst, req, Status::OK);
            }
            Service::Flow => match dfc::Request::parse(msg)? {
                dfc::Request::Bind(ep) => self.bound = ep,
                dfc::Request::Register(v) => self.registration = v,
                dfc::Request::Query(which) => {
                    let grants: Vec<_> = self
                        .grants
                        .iter()
                        .filter(|v| which.is_none_or(|ids| ids.contains(&v.key.bearer)))
                        .map(|g| dfc::Grant {
                            bearer: dfc::Bearer {
                                subscription: g.subscription,
                                mux: g.key.mux,
                                id: g.key.bearer,
                            },
                            bytes: g.value.bytes,
                            sequence: g.sequence,
                            qos: Sequence::new(&[]),
                        })
                        .collect();
                    return dfc::reply(dst, req, Status::OK, Some(Sequence::new(&grants)));
                }
            },
        }
        qmi::respond(dst, req, Status::OK)
    }
}
