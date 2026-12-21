//! OX command parser and independent session state.
use crate::{
    Check, Model,
    frame::{Destination, Source},
    r,
};
use qcom_vidc::Class;
use sim::Ctx;
use std::collections::{BTreeMap, VecDeque};
use vidc_hfi::{
    Buffer, Codec, Color, Domain, EventId, Flush, MessageId as Reply, Opcode as Op, property as p,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Open,
    Ready,
    Loaded,
    Running,
    Paused,
    Stopped,
    Released,
}

pub(super) struct Session {
    phase: State,
    secure: Option<bool>,
    pub(super) decoder: bool,
    pub(super) size: [u32; 2],
    pub(super) secondary: bool,
    pub(super) awaiting_continue: bool,
    pub(super) memory: BTreeMap<u32, (u32, u32)>,
    pub(super) sources: VecDeque<Source>,
    pub(super) outputs: VecDeque<Destination>,
    pub(super) refs: VecDeque<Destination>,
    pub(super) retire: usize,
    pub(super) deferred: VecDeque<Destination>,
    pub(super) held: VecDeque<Vec<u32>>,
}
impl Session {
    fn open(decoder: bool) -> Self {
        Self {
            phase: State::Open,
            secure: None,
            decoder,
            size: [0; 2],
            secondary: false,
            awaiting_continue: false,
            memory: BTreeMap::new(),
            sources: VecDeque::new(),
            outputs: VecDeque::new(),
            refs: VecDeque::new(),
            retire: 0,
            deferred: VecDeque::new(),
            held: VecDeque::new(),
        }
    }
    fn flush(&mut self, mode: Flush) {
        if mode != Flush::Output {
            self.sources.clear();
        }
        if mode != Flush::Input {
            self.outputs.clear();
            self.refs.clear();
            self.held.clear();
        }
    }
    // Decode roles independently from the driver's allocation plan.
    pub(super) fn class(&self, kind: Buffer) -> Check<Option<Class>> {
        if !self.secure.ok_or("missing secure mode")? {
            return Ok(None);
        }
        Ok(Some(match (kind, self.decoder) {
            (Buffer::Scratch | Buffer::Input | Buffer::Persist, true)
            | (Buffer::Scratch | Buffer::Output | Buffer::Output2, false) => Class::Bitstream,
            (Buffer::Input, false)
            | (Buffer::Output | Buffer::Output2, true)
            | (Buffer::Scratch2, _) => Class::Pixel,
            (Buffer::Persist, false) | (Buffer::Persist1 | Buffer::Scratch1, _) => Class::NonPixel,
            _ => return Err("unsupported CP buffer"),
        }))
    }
    fn property(&mut self, key: u32, fields: &[u32]) -> Check<()> {
        match (key, fields) {
            (p::PARAM_SECURE_SESSION, &[value @ 0..=1])
                if self.phase == State::Open && self.secure.is_none() =>
            {
                self.secure = Some(value == 1);
            }
            (p::PARAM_SECURE_SESSION, _) => return Err("invalid secure mode"),
            (p::PARAM_FRAME_SIZE, &[1..=3, w, h]) if w != 0 && h != 0 => self.size = [w, h],
            (p::PARAM_VDEC_MULTI_STREAM, &[stream @ 2..=3, enable @ 0..=1]) if self.decoder => {
                self.secondary = (stream == 3) == (enable == 1);
            }
            (p::PARAM_BUFFER_COUNT_ACTUAL, &[1..=3, actual, minimum])
                if actual >= minimum && minimum != 0 => {}
            (p::PARAM_UNCOMPRESSED_FORMAT_SELECT, &[1..=3, color])
                if Color::from_raw(color).is_some() => {}
            (
                p::PARAM_FRAME_SIZE
                | p::PARAM_VDEC_MULTI_STREAM
                | p::PARAM_BUFFER_COUNT_ACTUAL
                | p::PARAM_UNCOMPRESSED_FORMAT_SELECT,
                _,
            ) => return Err("invalid port property"),
            (p::CONFIG_VENC_REQUEST_SYNC_FRAME, []) if !self.decoder => {}
            (_, []) => return Err("empty property payload"),
            _ => {}
        }
        Ok(())
    }
}
impl Model {
    fn system(&mut self, op: Op, fields: &[u32]) -> Check<bool> {
        match (op, fields) {
            (Op::Init, [1]) if !self.initialized => {
                self.initialized = true;
                self.reply(Reply::Init, &[0, 0, 0]);
            }
            _ if !self.initialized => return Err("missing system initialization"),
            (
                Op::SystemSet,
                [1, p::SYS_CODEC_POWER_PLANE_CTRL, 1, 0]
                | [1, p::SYS_DEBUG_CONFIG, 0..=63, 1 | 3, 0]
                | [1, p::SYS_UBWC_CONFIG, 0, 0, _, _, _, _, _, _, 0, 0, 0],
            ) => {}
            (Op::SystemGet, [1, p::SYS_IMAGE_VERSION]) => {
                let mut fields = [0; 34];
                fields[..3].copy_from_slice(&[
                    1,
                    p::SYS_IMAGE_VERSION,
                    u32::from_le_bytes(*b"TEST"),
                ]);
                self.reply(Reply::SystemGet, &fields);
            }
            (Op::Collapse, []) => {
                if !self.faults.collapse {
                    self.set(r::CTRL_STATUS, self.reg(r::CTRL_STATUS) | (1 << 8));
                    self.reply(Reply::Collapse, &[0]);
                }
            }
            (Op::Ping, &[cookie]) => self.reply(Reply::Ping, &[cookie]),
            (Op::RegisterCache, &[handle, 2, n @ 1..=4, ref entries @ ..])
                if self.cache.is_none() && entries.len() == n as usize * 2 =>
            {
                if entries.as_chunks::<2>().0.iter().any(|e| e[1] == 0) {
                    return Err("zero cache size");
                }
                self.cache = Some(handle);
            }
            (Op::ReleaseCache, &[2, handle]) if self.cache == Some(handle) => {
                self.cache = None;
                self.reply(Reply::ReleaseCache, &[handle, 0]);
            }
            (Op::Open, &[id, domain, codec]) if id != 0 && !self.sessions.contains_key(&id) => {
                let decoder = match Domain::from_raw(domain) {
                    Some(Domain::Decoder) => true,
                    Some(Domain::Encoder) => false,
                    _ => return Err("bad session domain"),
                };
                match Codec::from_raw(codec) {
                    Some(Codec::H264 | Codec::Hevc) => {}
                    Some(Codec::Vp9) if decoder => {}
                    _ => return Err("unsupported session codec"),
                }
                self.sessions.insert(id, Session::open(decoder));
                self.reply(Reply::Open, &[id, 0, 0, 0]);
            }
            _ => return Ok(false),
        }
        Ok(true)
    }
    pub(super) fn execute(&mut self, cx: &mut Ctx, op: Op, fields: &[u32]) -> Check<()> {
        if let Some((cmd, status)) = self.faults.reject
            && cmd == op
        {
            self.faults.reject = None;
            let sid = fields.first().copied().unwrap_or_default();
            if op == Op::Init {
                self.reply(Reply::Init, &[status.0, 0, 0]);
            } else {
                self.reply(
                    Reply::Event,
                    &[sid, EventId::Session as u32, status.0, op as u32],
                );
            }
            return Ok(());
        }
        if self.system(op, fields)? {
            return Ok(());
        }
        let (&sid, args) = fields.split_first().ok_or("missing session")?;
        if op == Op::Abort && args.is_empty() {
            self.sessions.remove(&sid);
            self.reply(Reply::Abort, &[sid, 0]);
            return Ok(());
        }
        let mut session = self.sessions.remove(&sid).ok_or("unknown session")?;
        self.command(cx, sid, &mut session, op, args)?;
        if op != Op::End {
            self.sessions.insert(sid, session);
        }
        Ok(())
    }
    fn command(
        &mut self,
        cx: &mut Ctx,
        sid: u32,
        s: &mut Session,
        op: Op,
        args: &[u32],
    ) -> Check<()> {
        use State as P;
        let (next, id) = match (op, args) {
            (Op::Set, &[1, key, ref value @ ..]) => return s.property(key, value),
            (Op::Get, [1, p::CONFIG_BUFFER_REQUIREMENTS])
                if matches!(s.phase, P::Open | P::Running) && s.size[0] != 0 =>
            {
                if s.secure.ok_or("missing secure mode")? && !self.installed {
                    return Err("secure session without protection");
                }
                let mut fields = vec![sid, 1, p::CONFIG_BUFFER_REQUIREMENTS];
                for a in &self.requests {
                    fields.extend_from_slice(&[
                        a.kind as u32,
                        a.bytes,
                        a.region,
                        a.minimum,
                        a.host,
                        a.actual,
                        a.contiguous.into(),
                        a.alignment,
                    ]);
                }
                self.reply(Reply::Get, &fields);
                if s.phase == P::Open {
                    s.phase = P::Ready;
                }
                return Ok(());
            }
            (Op::Register, &[kind, n, 0, minimum, 1, addr]) if minimum == n => {
                let buffer = Buffer::from_raw(kind)
                    .filter(|v| v.internal())
                    .ok_or("unexpected buffer class")?;
                self.payload(addr, n, s.class(buffer)?)?;
                if s.memory.iter().any(|(&a, &(_, len))| {
                    u64::from(a) < u64::from(addr) + u64::from(n)
                        && u64::from(addr) < u64::from(a) + u64::from(len)
                }) {
                    return Err("overlapping internal buffers");
                }
                s.memory.insert(addr, (kind, n));
                return Ok(());
            }
            (Op::Unregister, &[kind, n, 0, 1, 1, addr]) => {
                if s.memory.remove(&addr) != Some((kind, n)) {
                    return Err("unregistered memory");
                }
                self.reply(Reply::Unregister, &[sid, 0, 1, addr]);
                return Ok(());
            }
            (Op::Load, []) if s.phase == P::Ready => (P::Loaded, Reply::Load),
            (Op::Start, []) if matches!(s.phase, P::Loaded | P::Stopped) => {
                (P::Running, Reply::Start)
            }
            (Op::Suspend, []) if s.phase == P::Running => (P::Paused, Reply::Suspend),
            (Op::Resume, []) if s.phase == P::Paused => (P::Running, Reply::Resume),
            (Op::Continue, []) if s.phase == P::Running && s.decoder && s.awaiting_continue => {
                s.awaiting_continue = false;
                return self.complete_frames(cx, sid, s);
            }
            (Op::Fill | Op::Empty, _) if s.phase == P::Running => {
                return self.frame(cx, sid, s, op, args);
            }
            (Op::Flush, &[port]) if s.phase == P::Running => {
                let queue = Flush::from_raw(port).ok_or("invalid flush")?;
                if queue != Flush::Input {
                    self.return_private(sid, s);
                }
                s.flush(queue);
                self.reply(Reply::Flush, &[sid, 0, port]);
                return Ok(());
            }
            (Op::Stop, []) if matches!(s.phase, P::Running | P::Paused) => {
                s.flush(Flush::All);
                s.awaiting_continue = false;
                s.deferred.clear();
                s.retire = 0;
                (P::Stopped, Reply::Stop)
            }
            (Op::Release, []) if matches!(s.phase, P::Stopped | P::Loaded) => {
                (P::Released, Reply::Release)
            }
            (Op::End, [])
                if matches!(s.phase, P::Open | P::Ready | P::Released) && s.memory.is_empty() =>
            {
                (s.phase, Reply::End)
            }
            _ => return Err("unexpected command or firmware state"),
        };
        s.phase = next;
        self.reply(id, &[sid, 0]);
        Ok(())
    }
}
