//! Call state machine. No party addresses, dialed numbers or USSD text
//! are retained. The responder never accesses a network.
use crate::{Engine, Events, Model, refuse};
use qmi::{
    Message, ServiceResult,
    packed::Sequence,
    radio::{Empty, Octets},
    voice::{self, extended as ip, state},
};
/// Synthetic call state and network control inputs.
#[derive(Default)]
pub struct Calls {
    /// Current calls.
    pub calls: Vec<voice::Call>,
    /// Explicit call event subscription.
    pub reports: voice::Indications,
    /// Continuous tone owner.
    pub tone: Option<u8>,
    /// Produce a USSD prompt on the next request.
    pub prompt: bool,
    /// One asynchronous USSD session.
    pub session: bool,
    /// Force a terminal inventory update during dial.
    pub early_end: bool,
    /// Subscription binding.
    pub subscription: Option<u8>,
}
impl Calls {
    fn update(&self, e: &mut Events) -> ServiceResult<()> {
        if self.reports.calls == Some(true) {
            e.post(
                voice::CallsChanged,
                voice::Update::new(Sequence::new(&self.calls)),
            )?;
        }
        Ok(())
    }
    fn terminate(&mut self, e: &mut Events, index: usize) -> ServiceResult<()> {
        self.calls[index].state = state::ENDED;
        let id = self.calls[index].id;
        let cause = [ip::EndReason { id, cause: 25 }];
        if self.reports.calls == Some(true) {
            e.post(
                voice::CallsChanged,
                voice::Update {
                    reasons: Some(Sequence::new(&cause)),
                    ..voice::Update::new(Sequence::new(&self.calls))
                },
            )?;
        }
        if self.tone == Some(id) {
            self.tone = None;
        }
        self.calls.remove(index);
        Ok(())
    }
    fn allocate(&self) -> Option<u8> {
        (1..=u8::MAX).find(|id| !self.calls.iter().any(|call| call.id == *id))
    }
    fn known(&self, id: u8) -> Option<usize> {
        self.calls.iter().position(|c| c.id == id)
    }
    fn prompt(&mut self, e: &mut Events) -> ServiceResult<()> {
        self.session = core::mem::take(&mut self.prompt);
        if self.session {
            e.post(
                voice::Prompt,
                voice::UssdPrompt {
                    action: voice::ACTION_REQUIRED,
                    payload: Some(voice::Payload {
                        encoding: 1,
                        data: Octets(b"mock"),
                    }),
                    unicode: None,
                },
            )?;
        }
        Ok(())
    }
}
impl Model<Calls> {
    /// Report one new incoming call and return its assigned identifier.
    pub fn incoming(&mut self, kind: u8) -> ServiceResult<u8> {
        let id = self.state().allocate().ok_or(qmi::ServiceError::Value(1))?;
        self.state_mut().calls.push(voice::Call {
            id,
            state: state::INCOMING,
            kind,
            direction: 2,
            mode: 4,
            multipart: 0,
            line: 0,
        });
        self.inventory()?;
        Ok(id)
    }
    /// Publish current call state, including changes made directly through the model.
    pub fn inventory(&mut self) -> ServiceResult<()> {
        let calls = self.state().calls.clone();
        self.post(
            voice::CallsChanged,
            voice::Update::new(Sequence::new(&calls)),
        )
    }
}
impl Engine for Calls {
    type Client = qcom_modem::Calls;
    fn respond(
        &mut self,
        msg: Message<'_>,
        dst: &mut [u8],
        e: &mut Events,
    ) -> ServiceResult<usize> {
        exchange!(msg, dst; supported voice::GetSupported;
            voice::Register => |v| {
                self.reports = v;
                Empty
            },
            voice::Dial => |v| {
                let Some(id) = self.allocate() else {
                    return refuse(dst, msg.header, 68);
                };
                self.calls.push(voice::Call {
                    id,
                    state: state::ORIGINATING,
                    kind: v.kind.unwrap_or(0),
                    direction: 1,
                    mode: 4,
                    multipart: 0,
                    line: 0,
                });
                if core::mem::take(&mut self.early_end) {
                    self.terminate(e, self.calls.len() - 1)?;
                } else {
                    self.update(e)?;
                }
                voice::Selected { id: Some(id) }
            },
            ip::Accept => |v| {
                let Some(i) = self.known(v.id) else {
                    return refuse(dst, msg.header, 41);
                };
                if v.reject == Some(true) {
                    self.terminate(e, i)?;
                } else {
                    self.calls[i].state = state::ACTIVE;
                    if let Some(kind) = v.kind {
                        self.calls[i].kind = kind;
                    }
                    self.update(e)?;
                }
                voice::Selected { id: Some(v.id) }
            },
            voice::End => |v| {
                let Some(i) = self.known(v.id) else {
                    return refuse(dst, msg.header, 41);
                };
                self.terminate(e, i)?;
                voice::Selected { id: Some(v.id) }
            },
            voice::GetCalls => |_| voice::Calls {
                calls: Some(Sequence::new(&self.calls)),
                ..Default::default()
            },
            ip::GetCall => |v| {
                let Some(i) = self.known(v.id) else {
                    return refuse(dst, msg.header, 41);
                };
                let call = self.calls[i];
                ip::Info {
                    call: Some(ip::State {
                        id: call.id,
                        state: call.state,
                        kind: call.kind,
                        direction: call.direction,
                        mode: call.mode,
                    }),
                    ..Default::default()
                }
            },
            voice::SendBurst => |v| voice::Selected {
                id: Some(v.sequence.id),
            },
            voice::StartTone => |v| {
                self.tone = Some(v.tone.id);
                voice::Selected { id: self.tone }
            },
            voice::StopTone => |v| {
                self.tone = None;
                voice::Selected { id: Some(v.id) }
            },
            voice::Manage => |v| {
                for call in &mut self.calls {
                    match v.action {
                        3 => match call.state {
                            state::ACTIVE => call.state = state::HELD,
                            state::HELD | state::WAITING => call.state = state::ACTIVE,
                            _ => (),
                        },
                        4 => {
                            call.state = if Some(call.id) == v.id {
                                state::ACTIVE
                            } else {
                                state::HELD
                            }
                        }
                        5 => {
                            call.multipart = 1;
                            call.state = state::ACTIVE;
                        }
                        10 => call.state = state::HELD,
                        11 => call.state = state::ACTIVE,
                        _ => return refuse(dst, msg.header, qmi::code::NOT_SUPPORTED),
                    }
                }
                self.update(e)?;
                Empty
            },
            ip::ManageIp => |v| {
                if let Some(id) = v.id {
                    let Some(i) = self.known(id) else {
                        return refuse(dst, msg.header, 41);
                    };
                    if let Some(kind) = v.kind {
                        self.calls[i].kind = kind;
                    }
                    e.post(
                        ip::Modified,
                        ip::Modification {
                            id,
                            kind: v.kind,
                            audio: v.audio,
                            video: v.video,
                            failure: None,
                        },
                    )?;
                }
                ip::Managed {
                    id: v.id,
                    ..Default::default()
                }
            },
            voice::Originate => |_| {
                self.prompt(e)?;
                voice::UssdReply {
                    payload: Some(voice::Payload {
                        encoding: 1,
                        data: Octets(b"sample"),
                    }),
                    ..Default::default()
                }
            },
            voice::Submit => |_| {
                self.prompt(e)?;
                e.post(
                    voice::Completed,
                    voice::UssdResult {
                        error: Some(0),
                        ..Default::default()
                    },
                )?;
                Empty
            },
            voice::Respond => |_| {
                self.session = false;
                e.post(voice::Released, Empty)?;
                Empty
            },
            voice::Cancel => |_| {
                self.session = false;
                e.post(voice::Released, Empty)?;
                Empty
            },
            voice::SetService => |_| voice::ServiceStatus::default(),
            voice::GetWaiting => |_| voice::Waiting { classes: Some(1) },
            voice::GetConfig => |_| voice::Configuration::default(),
            ip::SetConfig => |_| ip::Failed::default(),
            ip::Bind => |v| {
                self.subscription = Some(v.subscription);
                Empty
            },
            ip::GetClip => |_| ip::Identity::default(),
            ip::GetClir => |_| ip::Identity::default(),
            ip::GetColp => |_| ip::Identity::default(),
            ip::GetColr => |_| ip::Identity::default(),
            ip::GetCnap => |_| ip::Identity::default(),
            ip::GetForwarding => |_| ip::Forwarding::default(),
        )
    }
}
