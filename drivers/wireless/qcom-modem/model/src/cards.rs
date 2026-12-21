//! Synthetic application, storage and card transport. PIN commands take
//! a predetermined result independent of any supplied credential value.
use crate::{Engine, Events, refuse};
use qmi::{
    Builder, Message, ServiceError, ServiceResult, Status,
    packed::Sequence,
    radio::{Empty, Fields, Method, Notice, Octets},
    uim::{self, card, channel, extended as ext, file, pin},
};

const PIN: card::Pin = card::Pin {
    state: 2,
    attempts: 3,
    unblock: 7,
};
const APP: card::App<'static> = card::App {
    kind: 2,
    state: 7,
    personalization: 0,
    feature: 0,
    verify: 0,
    unblock: 0,
    aid: Octets(&[1, 2]),
    universal: true,
    pin1: PIN,
    pin2: PIN,
};
const PRESENT: card::Card<'static> = card::Card {
    state: card::PRESENT,
    pin: PIN,
    error: 0,
    apps: Sequence::new(&[APP]),
};
const ABSENT: card::Card<'static> = card::Card {
    state: card::ABSENT,
    pin: PIN,
    error: 0,
    apps: Sequence::new(&[]),
};
const SW: uim::Status = uim::Status { sw1: 0x90, sw2: 0 };

/// Single synthetic removable card with a mutable file and programmable APDU reply.
pub struct Cards {
    /// Current card presence.
    pub present: bool,
    /// Current power state.
    pub powered: bool,
    /// Event selection.
    pub mask: u32,
    /// Active application channel.
    pub channel: Option<u8>,
    /// Contents of a synthetic file.
    pub data: Vec<u8>,
    /// Synthetic response, including SW1 and SW2.
    pub response: Vec<u8>,
    /// Fragment size for a long response. Zero selects direct delivery.
    pub fragment: u16,
    /// Deliver fragments in reverse offset order.
    pub reverse: bool,
    /// Return the long-response descriptor with an insufficient-resources status.
    pub refused: bool,
    /// Current long APDU token.
    pub token: u32,
    /// Refuse the next PIN command with these retry counters.
    pub pin_error: Option<pin::Remaining>,
}
impl Default for Cards {
    fn default() -> Self {
        Self {
            present: true,
            powered: true,
            mask: 0,
            channel: None,
            data: vec![0; 64],
            response: vec![0x90, 0],
            fragment: 0,
            reverse: false,
            refused: false,
            token: 42,
            pin_error: None,
        }
    }
}
impl Cards {
    /// Logical card status without an equipment or subscriber identity.
    pub fn status(&self) -> card::Status<'static> {
        let ready = self.present && self.powered;
        card::Status {
            inventory: Some(card::Inventory {
                primary: if ready { 0 } else { card::INVALID },
                primary_1x: card::INVALID,
                secondary: card::INVALID,
                secondary_1x: card::INVALID,
                cards: Sequence::new(if ready { &[PRESENT] } else { &[ABSENT] }),
            }),
        }
    }
    /// Physical slot observation.
    pub fn slots(&self) -> card::Slots<'static> {
        const FULL: card::Physical<'static> = card::Physical {
            card: 2,
            state: 1,
            logical: 1,
            iccid: Octets(&[]),
        };
        const EMPTY: card::Physical<'static> = card::Physical { card: 1, ..FULL };
        card::Slots {
            slots: Some(Sequence::new(if self.present { &[FULL] } else { &[EMPTY] })),
            ..Default::default()
        }
    }
    fn open(&mut self) -> channel::Opened<'static> {
        self.channel = Some(3);
        channel::Opened {
            channel: self.channel,
            status: Some(SW),
            select: Some(Octets(b"sample")),
        }
    }
    fn result<N>(e: &mut Events, token: Option<u32>, event: N) -> ServiceResult<pin::Result>
    where
        for<'a> N: Notice<Data<'a> = ext::Pin>,
    {
        if let Some(token) = token {
            e.post(
                event,
                ext::Pin {
                    token,
                    status: Some(SW),
                    remaining: None,
                },
            )?;
        }
        Ok(pin::Result {
            token,
            status: token.is_none().then_some(SW),
            remaining: None,
        })
    }
    fn apdu(
        &mut self,
        request: Message<'_>,
        dst: &mut [u8],
        e: &mut Events,
    ) -> ServiceResult<usize> {
        let v = uim::SendApdu.request(request)?;
        if v.channel.is_some_and(|c| c != 0 && self.channel != Some(c)) {
            return refuse(dst, request.header, qmi::code::INVALID_ID);
        }
        if self.fragment == 0 {
            return uim::SendApdu.success(
                dst,
                request.header,
                channel::Response {
                    data: Some(Octets(&self.response)),
                    long: None,
                },
            );
        }
        self.token = self.token.wrapping_add(1);
        let size = u16::try_from(self.response.len()).map_err(|_| ServiceError::Value(1))?;
        let key = channel::Pending {
            size,
            token: self.token,
        };
        let response = channel::Response {
            data: None,
            long: Some(key),
        };
        let mut chunks = self.response.chunks(usize::from(self.fragment)).enumerate();
        while let Some((i, bytes)) = if self.reverse {
            chunks.next_back()
        } else {
            chunks.next()
        } {
            let part = ext::Part {
                token: key.token,
                size,
                offset: (i * usize::from(self.fragment)) as u16,
                data: Octets(bytes),
            };
            e.post(ext::ApduPart, ext::Chunk { part })?;
        }
        let mut w = Builder::new(dst, request.header.response())?;
        w.status(if self.refused {
            Status::failure(68)
        } else {
            Status::OK
        })?;
        response.put(&mut w)?;
        Ok(w.finish()?)
    }
}
impl Engine for Cards {
    type Client = qcom_modem::Cards<'static>;
    fn respond(
        &mut self,
        msg: Message<'_>,
        dst: &mut [u8],
        e: &mut Events,
    ) -> ServiceResult<usize> {
        if msg.header.id == uim::SendApdu::ID {
            return self.apdu(msg, dst, e);
        }
        if matches!(
            msg.header.id,
            uim::SetProtection::ID | uim::VerifyPin::ID | uim::UnblockPin::ID | uim::ChangePin::ID
        ) && let Some(remaining) = self.pin_error.take()
        {
            let mut w = Builder::new(dst, msg.header.response())?;
            w.status(Status::failure(12))?;
            pin::Result {
                remaining: Some(remaining),
                status: Some(uim::Status {
                    sw1: 0x63,
                    sw2: 0xc0 | remaining.verify,
                }),
                token: None,
            }
            .put(&mut w)?;
            return Ok(w.finish()?);
        }
        exchange!(msg, dst; supported uim::GetSupported;
            uim::Reset => |_| {
                self.mask = 0;
                Empty
            },
            uim::Register => |v| {
                self.mask = v.mask;
                uim::Registered {
                    mask: Some(self.mask),
                }
            },
            uim::GetCards => |_| self.status(),
            uim::GetSlots => |_| self.slots(),
            uim::PowerOff => |_| {
                self.powered = false;
                self.channel = None;
                if self.mask & 1 != 0 {
                    e.post(uim::CardChanged, self.status())?;
                }
                Empty
            },
            uim::PowerOn => |_| {
                self.powered = true;
                if self.mask & 1 != 0 {
                    e.post(uim::CardChanged, self.status())?;
                }
                Empty
            },
            uim::SwitchSlot => |_| {
                self.channel = None;
                Empty
            },
            uim::ProvisionSession => |_| Empty,
            uim::GetLabel => |_| uim::Label {
                name: Some(Octets(b"sample")),
            },
            uim::GetConfig => |_| card::Configuration::default(),
            uim::OpenChannel => |_| self.open(),
            uim::LogicalChannel => |v| {
                if let Some(id) = v.channel {
                    if self.channel != Some(id) {
                        return refuse(dst, msg.header, qmi::code::INVALID_ID);
                    }
                    self.channel = None;
                    channel::Opened {
                        status: Some(SW),
                        ..Default::default()
                    }
                } else {
                    self.open()
                }
            },
            uim::ReadFile => |v| {
                let start = usize::from(v.extent.offset);
                let end = if v.extent.length == 0 {
                    self.data.len()
                } else {
                    start + usize::from(v.extent.length)
                };
                let Some(bytes) = self.data.get(start..end) else {
                    return refuse(dst, msg.header, qmi::code::INVALID_ID);
                };
                if let Some(token) = v.token {
                    e.post(
                        ext::FileRead,
                        ext::Content {
                            token,
                            status: Some(SW),
                            bytes: Some(Octets(bytes)),
                            encrypted: Some(false),
                            length: None,
                        },
                    )?;
                    file::Content {
                        token: Some(token),
                        ..Default::default()
                    }
                } else {
                    file::Content {
                        status: Some(SW),
                        bytes: Some(Octets(bytes)),
                        ..Default::default()
                    }
                }
            },
            uim::WriteFile => |v| {
                let start = usize::from(v.data.offset);
                let Some(out) = self.data.get_mut(start..start + v.data.bytes.0.len()) else {
                    return refuse(dst, msg.header, qmi::code::INVALID_ID);
                };
                out.copy_from_slice(v.data.bytes.0);
                if let Some(token) = v.token {
                    e.post(
                        ext::FileWritten,
                        ext::Written {
                            token,
                            status: Some(SW),
                        },
                    )?;
                }
                file::Written {
                    token: v.token,
                    status: v.token.is_none().then_some(SW),
                }
            },
            uim::ReadRecord => |v| {
                if let Some(token) = v.token {
                    e.post(
                        ext::RecordRead,
                        ext::Read {
                            token,
                            status: Some(SW),
                            first: Some(Octets(&self.data)),
                            additional: None,
                        },
                    )?;
                    file::Records {
                        token: Some(token),
                        ..Default::default()
                    }
                } else {
                    file::Records {
                        status: Some(SW),
                        first: Some(Octets(&self.data)),
                        ..Default::default()
                    }
                }
            },
            uim::WriteRecord => |v| {
                v.data.bytes.0.clone_into(&mut self.data);
                if let Some(token) = v.token {
                    e.post(
                        ext::RecordWritten,
                        ext::Written {
                            token,
                            status: Some(SW),
                        },
                    )?;
                }
                file::Written {
                    token: v.token,
                    status: v.token.is_none().then_some(SW),
                }
            },
            uim::GetAttributes => |v| {
                let access = file::Access { logic: 0, mask: 0 };
                let attributes = file::Attributes {
                    size: self.data.len() as u16,
                    id: v.file.id,
                    kind: 0,
                    record_size: 0,
                    records: 0,
                    read: access,
                    write: access,
                    increase: access,
                    deactivate: access,
                    activate: access,
                    raw: Octets(&[]),
                };
                if let Some(token) = v.token {
                    e.post(
                        ext::FileAttributes,
                        ext::FileInfo {
                            token,
                            status: Some(SW),
                            attributes: Some(attributes),
                        },
                    )?;
                    file::Info {
                        token: Some(token),
                        ..Default::default()
                    }
                } else {
                    file::Info {
                        status: Some(SW),
                        token: None,
                        attributes: Some(attributes),
                    }
                }
            },
            uim::SetProtection => |v| Self::result(e, v.token, ext::ProtectionSet)?,
            uim::VerifyPin => |v| Self::result(e, v.token, ext::PinVerified)?,
            uim::UnblockPin => |v| Self::result(e, v.token, ext::PinUnblocked)?,
            uim::ChangePin => |v| Self::result(e, v.token, ext::PinChanged)?,
            uim::WatchRefresh => |_| Empty,
            uim::WatchAll => |_| Empty,
            uim::CompleteRefresh => |_| Empty,
            uim::Confirm => |_| Empty,
            ext::RefreshOk => |_| Empty,
            ext::GetLastRefresh => |_| file::Refresh::default(),
            ext::GetAtr => |_| ext::Atr {
                bytes: Some(Octets(&[0x3b, 0])),
            },
            ext::CloseSession => |_| Empty,
            ext::GetServiceStatus => |_| ext::Services {
                fdn: Some(0),
                ..Default::default()
            },
            ext::Authenticate => |v| {
                if let Some(token) = v.token {
                    e.post(
                        ext::AuthDone,
                        ext::Auth {
                            token,
                            status: Some(SW),
                            data: Some(Octets(b"sample")),
                        },
                    )?;
                }
                ext::Authenticated {
                    token: v.token,
                    status: v.token.is_none().then_some(SW),
                    data: v.token.is_none().then_some(Octets(b"sample")),
                }
            },
        )
    }
}
