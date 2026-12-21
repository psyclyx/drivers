//! Stateful commands and the effects of positive or negative replies.
use crate::{
    Block, Completion, Controller, Error, Fault, Model, Module, Result, Role, Session, Stream,
    error::{BUSY, MODEL, SESSION, SPACE, STATE, VERSION, header, request},
};
use hw::{Barrier, DmaBuffer};
use q6::{
    Command as Wire, Id, Reply,
    lsm::{Action, Get, Open, Property, Record, Request, Value, id},
};
/// One serialized LSM control operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command<'a> {
    /// Map a window on the common port.
    Map(usize),
    /// Release a mapping.
    Unmap(usize),
    /// Submit a custom topology block.
    Topologies(Block),
    /// Open the transmit session.
    Open(Open<'a>),
    /// Close the transmit session.
    Close,
    /// Register the model previously staged in this mapped window.
    Register(usize),
    /// Deregister a model, retaining a mapping for explicit release.
    Deregister(usize),
    /// Set one module parameter.
    Set(Record<'a>),
    /// Send packed in-band parameters in the session layout.
    Packed(&'a [u8]),
    /// Send mapped parameters in the session layout.
    External(Block),
    /// Query a parameter with a maximum response size in bytes.
    Get(Id, u32),
    /// Enable or disable look-ahead buffering on one stage.
    Lab(u8, Module, bool),
    /// Start detection.
    Start,
    /// End buffering and retire any outstanding look-ahead reads.
    EndBuffer,
    /// Stop detection.
    Stop,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Effect {
    None,
    Map(usize),
    Unmap(usize),
    Open(u8, bool),
    Close,
    Register(usize),
    Deregister(usize),
    Lab(u8, Option<Module>),
    Get(Get),
    Start,
    End,
    Stop,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Pending {
    pub session: Session,
    pub header: apr::Header,
    pub reply: Reply,
    pub effect: Effect,
}
impl<D: DmaBuffer> Controller<'_, D> {
    fn plan<'r>(
        &self,
        s: Session,
        cmd: Command<'r>,
        word: &'r mut [u8; 4],
    ) -> Result<(Action<'r>, Effect)> {
        let stream = self.stream(s);
        let config = self.config;
        let layout = config.parameters(stream.legacy);
        let (action, effect) = match cmd {
            Command::Map(i) => (Action::Map(self.window(i)?.mapping(s)?), Effect::Map(i)),
            Command::Unmap(i) => {
                let w = self.window(i)?;
                let handle = w.checked(s)?;
                if w.registered || self.slots.iter().any(|r| r.window() == Some(i)) {
                    return Err(BUSY);
                }
                (Action::Unmap(handle), Effect::Unmap(i))
            }
            Command::Topologies(b) => (
                Action::Topologies(self.external(s, b, Role::Tables)?),
                Effect::None,
            ),
            Command::Open(open) => {
                if stream.open() {
                    return Err(BUSY);
                }
                if matches!(open, Open::Stages(_)) && config.api < 3 {
                    return Err(VERSION);
                }
                let n = u8::try_from(open.count()).map_err(|_| SESSION)?;
                (
                    Action::Open(open),
                    Effect::Open(n, matches!(open, Open::Wakeup)),
                )
            }
            _ if !stream.open() => return Err(STATE),
            Command::Close => {
                if stream.active
                    || stream.models != 0
                    || stream.lookahead()
                    || self.slots.iter().any(|r| r.session() == Some(s))
                {
                    return Err(BUSY);
                }
                (Action::Close, Effect::Close)
            }
            Command::Register(i) => {
                let w = self.window(i)?;
                let image = w.image(s)?;
                if w.registered || self.can_add(s, image.model)? != image.layout {
                    return Err(MODEL);
                }
                let ext = self.external(s, Block::prefix(i, image.bytes), Role::Sound)?;
                let a = match image.model {
                    Model::Wakeup => Action::Register(ext),
                    Model::Graph { .. } => Action::Set(layout, Value::External(ext)),
                };
                (a, Effect::Register(i))
            }
            Command::Deregister(i) => {
                let w = self.window(i)?;
                w.checked(s)?;
                let action = match w.registered().ok_or(MODEL)? {
                    Model::Wakeup => Action::Deregister,
                    Model::Graph { id, deregister, .. } => {
                        *word = id.to_le_bytes();
                        let data = if id == 0 { &[][..] } else { &word[..] };
                        Action::Set(
                            layout,
                            Value::One(Record {
                                id: deregister,
                                property: Property::Custom(data),
                            }),
                        )
                    }
                };
                (action, Effect::Deregister(i))
            }
            Command::Set(p) => {
                if matches!(p.property, Property::LabEnable(_)) || p.id.parameter == id::LAB_ENABLE
                {
                    return Err(STATE);
                }
                let wire = match p.property {
                    Property::LabConfig(_) => config.parameters(true),
                    Property::LabChannels(_) | Property::Timestamp(_) | Property::EventType(..) => {
                        config.parameters(false)
                    }
                    _ => layout,
                };
                (Action::Set(wire, Value::One(p)), Effect::None)
            }
            Command::Packed(bytes) => (Action::Set(layout, Value::Packed(bytes)), Effect::None),
            Command::External(b) => (
                Action::Set(layout, Value::External(self.external(s, b, Role::Tables)?)),
                Effect::None,
            ),
            Command::Get(id, max_bytes) => {
                let get = Get {
                    layout: config.parameters(false),
                    id,
                    max_bytes,
                };
                let overhead = apr::HEADER + 4 + get.layout.bytes();
                if (max_bytes as usize)
                    > self
                        .scratch
                        .len()
                        .min(usize::from(u16::MAX))
                        .saturating_sub(overhead)
                {
                    return Err(SPACE);
                }
                (Action::Get(get), Effect::Get(get))
            }
            Command::Lab(stage, module, enable) => {
                if stage >= stream.stages {
                    return Err(SESSION);
                }
                if stream.active {
                    return Err(BUSY);
                }
                if enable && stream.lab.contains(&Some(module)) {
                    return Err(BUSY);
                }
                let current = stream.lab[usize::from(stage)];
                if current != (!enable).then_some(module) {
                    return Err(STATE);
                }
                let record = module.record(id::LAB_ENABLE, Property::LabEnable(enable));
                (
                    Action::Set(config.parameters(true), Value::One(record)),
                    Effect::Lab(stage, enable.then_some(module)),
                )
            }
            Command::Start => {
                if stream.active {
                    return Err(BUSY);
                }
                (Action::Start, Effect::Start)
            }
            Command::EndBuffer => {
                if !stream.buffering {
                    return Err(STATE);
                }
                (Action::EndBuffer, Effect::End)
            }
            Command::Stop => {
                if !stream.active {
                    return Err(STATE);
                }
                if stream.buffering {
                    return Err(BUSY);
                }
                (Action::Stop, Effect::Stop)
            }
        };
        Ok((action, effect))
    }
    pub(crate) fn encode(
        &mut self,
        session: Session,
        command: Command<'_>,
    ) -> Result<(usize, u64, Pending)> {
        self.available()?;
        let mut word = [0; 4];
        let (action, effect) = self.plan(session, command, &mut word)?;
        let (seq, token) = self.token(session, action.memory())?;
        let c = Request { session, action }
            .encode(&mut self.scratch[apr::HEADER..])
            .map_err(request)?;
        let hdr = apr::Header::adsp(c.service as u8, c.source, c.destination, token, c.opcode);
        let n = hdr.write(self.scratch, c.len).map_err(header)?;
        Ok((
            n,
            seq,
            Pending {
                session,
                header: hdr,
                reply: c.reply,
                effect,
            },
        ))
    }
    pub(crate) fn reject<H: Barrier + ?Sized>(&mut self, h: &H, p: Pending) {
        match p.effect {
            Effect::Map(i) => self.windows[i].reclaim(h),
            Effect::Start => self.stream_mut(p.session).buffering = false,
            _ => {}
        }
        self.pending = None;
    }
    pub(crate) fn commit<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: Pending,
        result: Completion,
    ) -> Result<()> {
        let s = p.session;
        match p.effect {
            Effect::Map(i) => {
                let Completion::Mapped(handle) = result else {
                    return Err(Error::Device(Fault::Identity));
                };
                if self.windows.iter().any(|w| w.handle() == Some(handle)) {
                    return Err(Error::Device(Fault::Identity));
                }
                self.windows[i].mapped(s, handle);
            }
            Effect::Unmap(i) => self.windows[i].reclaim(h),
            Effect::Open(stages, legacy) => {
                *self.stream_mut(s) = Stream {
                    stages,
                    legacy,
                    ..Stream::CLOSED
                }
            }
            Effect::Close => *self.stream_mut(s) = Stream::CLOSED,
            Effect::Register(i) => {
                self.windows[i].registered = true;
                self.stream_mut(s).models += 1;
            }
            Effect::Deregister(i) => {
                self.windows[i].registered = false;
                self.stream_mut(s).models -= 1;
            }
            Effect::Lab(stage, module) => self.stream_mut(s).lab[usize::from(stage)] = module,
            Effect::Start => self.stream_mut(s).active = true,
            Effect::Stop => {
                self.stream_mut(s).active = false;
                self.stream_mut(s).buffering = false;
            }
            Effect::End => {
                self.stream_mut(s).buffering = false;
                self.retire(s);
            }
            Effect::Get(_) | Effect::None => {}
        }
        self.pending = None;
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(10)]
fn enabling_lookahead_is_stage_local() {
    let mut scratch = [0; 64];
    let mut c = Controller::control_only(crate::Config::LINUX, &mut scratch).unwrap();
    let s = Session::new(1).unwrap();
    let active: bool = kani::any();
    let stage: u8 = kani::any();
    let module = Module {
        instance: kani::any(),
        ..Module::LAB
    };
    *c.stream_mut(s) = Stream {
        stages: 2,
        lab: [Some(Module::LAB), None],
        active,
        ..Stream::CLOSED
    };
    let ok = c
        .plan(s, Command::Lab(stage, module, true), &mut [0; 4])
        .is_ok();
    assert_eq!(ok, !active && stage == 1 && module.instance != 0);
    let off = c
        .plan(s, Command::Lab(stage, module, false), &mut [0; 4])
        .is_ok();
    assert_eq!(off, !active && stage == 0 && module.instance == 0);
}
