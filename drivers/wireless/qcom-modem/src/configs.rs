//! Persistent configuration service. Operations are serialized across the
//! direct response and the separately delivered token-bearing result.
//! Image ownership, selection, activation and recovery remain explicit.
use crate::{
    Controller, Endpoint, Key, Outcome, Result, Timeouts, accepted,
    controller::private::{Operation, Service},
    error::{CHANGED, CONFIG, MISMATCH, STATE},
    pending::Tracker,
};
use hw::{Bound, Diag, Sleep};
use ipc::Packet;
use qmi::{
    Header, Kind, Message, ServiceResult, pdc,
    radio::{Empty, Failure, Method, Notice, Octets},
};

/// Additional fields on a completion.
#[derive(Clone, Copy)]
pub enum Detail<'a> {
    /// No additional service data.
    None,
    /// Selected configuration identifiers.
    Selection(pdc::Selected<'a>),
    /// Configuration directory.
    Directory(pdc::List<'a>),
    /// Image transfer status.
    Progress(pdc::Progress),
    /// Configuration metadata.
    Metadata(pdc::Info<'a>),
    /// Store capacity.
    Capacity(pdc::Capacity),
    /// Default configuration metadata.
    Default(pdc::DefaultConfig<'a>),
}
/// Configuration notification.
#[derive(Clone, Copy)]
pub enum Event<'a> {
    /// Completion of the operation currently tracked by this controller.
    Done(Outcome, Detail<'a>),
    /// Late or unrelated completion.
    Stale(Outcome),
    /// Active configuration changed.
    Changed(pdc::Change<'a>),
    /// Subsystem refresh.
    Refresh(pdc::Refresh),
    /// Unrecognized packet.
    Other(Header),
}
/// Persistent device configuration (PDC) client.
#[derive(Default)]
pub struct Configs {
    generation: u64,
    tracker: Tracker,
    staged: Option<Key>,
    issued: Option<Header>,
    progress: Option<pdc::Progress>,
    subscribed: pdc::Indications,
    selected: pdc::Indications,
}
impl Configs {
    /// Current outstanding result key.
    pub const fn pending(&self) -> Option<Key> {
        self.tracker.pending
    }
    /// Most recently matched operation. Check the result before advancing.
    pub const fn outcome(&self) -> Option<Outcome> {
        self.tracker.outcome
    }
    /// Transfer indication associated with the current result.
    pub const fn progress(&self) -> Option<pdc::Progress> {
        self.progress
    }
    /// Acknowledged registration choices.
    pub const fn subscriptions(&self) -> pdc::Indications {
        self.subscribed
    }
    fn stage(&mut self, id: u16, token: Option<u32>) {
        self.staged = Some(Key::new(id, token));
    }
    fn ack(&mut self, token: Option<u32>, direct: bool) -> Result<()> {
        let key = self.staged.ok_or(STATE)?;
        if token.is_some() && token != key.token {
            return Err(MISMATCH);
        }
        self.tracker.checked(key)?;
        if direct {
            self.tracker.complete(key, 0);
        }
        Ok(())
    }
    fn finish(
        &mut self,
        id: u16,
        token: Option<u32>,
        result: u16,
        detail: Detail<'_>,
        notify: &mut impl FnMut(Event<'_>),
    ) {
        let key = Key::new(id, token);
        let outcome = Outcome { key, result };
        if self.tracker.complete(key, result) {
            if let Detail::Progress(value) = detail {
                self.progress = Some(value);
            }
            notify(Event::Done(outcome, detail));
        } else {
            notify(Event::Stale(outcome));
        }
    }
}
impl Endpoint for Configs {
    const SERVICE: u32 = pdc::SERVICE;
    type Event<'a> = Event<'a>;
}
impl Service for Configs {
    fn reset(&mut self) {
        *self = Self {
            generation: self.generation.wrapping_add(1),
            ..Self::default()
        };
    }
    fn draining(&self, t: Timeouts) -> Option<Bound> {
        self.pending().map(|_| t.control)
    }
    fn allows(&self, _id: u16) -> bool {
        self.pending().is_none()
    }
    fn cancelled(&mut self, _id: u16) {
        self.staged = None;
    }
    fn sent(&mut self, request: Header) {
        if let Some(key) = self.staged.filter(|k| k.id == request.id) {
            self.issued = Some(request);
            self.progress = None;
            self.tracker.start(key);
        }
    }
    fn rejected(&mut self, id: u16, _: Failure<'_>) -> Result<()> {
        if self.staged.is_some_and(|k| k.id == id) {
            self.tracker.reject()?;
        }
        Ok(())
    }
    fn observe(
        &mut self,
        msg: Message<'_>,
        _: Option<Header>,
        notify: &mut impl FnMut(Event<'_>),
    ) -> ServiceResult<()> {
        if msg.header.kind != Kind::Indication {
            notify(Event::Other(msg.header));
            return Ok(());
        }
        let id = msg.header.id;
        macro_rules! data {
            ($n:ident,$ty:ident) => {{
                let result = pdc::$n.read(msg)?;
                self.finish(id, result.token, result.result, Detail::$ty(result), notify);
            }};
        }
        match id {
            pdc::Changed::ID => notify(Event::Changed(pdc::Changed.read(msg)?)),
            pdc::Refreshed::ID => notify(Event::Refresh(pdc::Refreshed.read(msg)?)),
            pdc::Selection::ID => data!(Selection, Selection),
            pdc::Directory::ID => data!(Directory, Directory),
            pdc::Loaded::ID => data!(Loaded, Progress),
            pdc::Metadata::ID => data!(Metadata, Metadata),
            pdc::Storage::ID => data!(Storage, Capacity),
            pdc::DefaultInfo::ID => data!(DefaultInfo, Default),
            pdc::SelectionDone::ID
            | pdc::Deleted::ID
            | pdc::Activated::ID
            | pdc::Deactivated::ID => {
                let result = match id {
                    pdc::SelectionDone::ID => pdc::SelectionDone.read(msg)?,
                    pdc::Deleted::ID => pdc::Deleted.read(msg)?,
                    pdc::Activated::ID => pdc::Activated.read(msg)?,
                    _ => pdc::Deactivated.read(msg)?,
                };
                self.finish(id, result.token, result.result, Detail::None, notify);
            }
            _ => notify(Event::Other(msg.header)),
        }
        Ok(())
    }
}
impl Operation<Configs> for pdc::Reset {
    fn commit(d: &mut Configs, _: &Empty) -> Result<()> {
        d.reset();
        Ok(())
    }
}
impl Operation<Configs> for pdc::Register {
    fn prepare(d: &mut Configs, input: pdc::Indications) -> Result<()> {
        d.selected = input;
        Ok(())
    }
    fn commit(d: &mut Configs, _: &Empty) -> Result<()> {
        merge!(d.subscribed, d.selected; reports, refresh);
        Ok(())
    }
}
macro_rules! token {
    ($($cmd:ty),+ $(,)?) => {
        $(impl Operation<Configs> for $cmd {
            fn prepare(d: &mut Configs, input: Self::Input<'_>) -> Result<()> {
                d.stage(Self::ID, input.token);
                Ok(())
            }
            fn commit(d: &mut Configs, out: &pdc::Token) -> Result<()> {
                d.ack(out.token, false)
            }
        })+
    }
}
token!(
    pdc::GetSelected,
    pdc::SetSelected,
    pdc::Delete,
    pdc::Activate,
    pdc::Deactivate
);
impl Operation<Configs> for pdc::Load {
    fn prepare(d: &mut Configs, input: pdc::Upload<'_>) -> Result<()> {
        let frame = input.frame;
        if frame.data.0.is_empty()
            || frame.data.0.len() > frame.size as usize
            || frame.config.id.0.is_empty()
        {
            return Err(CONFIG);
        }
        d.stage(Self::ID, input.token);
        Ok(())
    }
    fn commit(d: &mut Configs, out: &pdc::Token) -> Result<()> {
        d.ack(out.token, false)
    }
}
impl Operation<Configs> for pdc::ListConfigs {
    fn prepare(d: &mut Configs, input: pdc::Filter) -> Result<()> {
        d.stage(Self::ID, input.token);
        Ok(())
    }
}
impl Operation<Configs> for pdc::GetInfo {
    fn prepare(d: &mut Configs, input: pdc::Select<'_>) -> Result<()> {
        d.stage(Self::ID, input.token);
        Ok(())
    }
}
impl Operation<Configs> for pdc::GetLimits {
    fn prepare(d: &mut Configs, input: pdc::Query) -> Result<()> {
        d.stage(Self::ID, input.token);
        Ok(())
    }
    fn commit(d: &mut Configs, out: &pdc::Limits) -> Result<()> {
        d.ack(out.token, out.current.is_some() || out.max.is_some())
    }
}
impl Operation<Configs> for pdc::GetDefaults {
    fn prepare(d: &mut Configs, input: pdc::Query) -> Result<()> {
        d.stage(Self::ID, input.token);
        Ok(())
    }
    fn commit(d: &mut Configs, out: &pdc::Defaults<'_>) -> Result<()> {
        d.ack(
            out.token,
            out.version.is_some() || out.size.is_some() || out.description.is_some(),
        )
    }
}

/// Cursor over one caller-supplied image. Keep this object when cancelling
/// an upload future. A cursor belongs to exactly one controller and port.
#[must_use]
pub struct Upload<'a> {
    generation: Option<u64>,
    config: pdc::Id<'a>,
    data: &'a [u8],
    chunk: u16,
    size: u32,
    offset: u32,
    token: u32,
    request: Option<Header>,
}
impl<'a> Upload<'a> {
    /// qmicli-pdc.c uses 1024 bytes per configuration segment.
    pub const LINUX: u16 = 1024;
    /// Select a nonempty image and a distinct starting token.
    pub fn new(config: pdc::Id<'a>, data: &'a [u8], chunk: u16, token: u32) -> Result<Self> {
        let size = u32::try_from(data.len()).map_err(|_| CONFIG)?;
        if size == 0 || config.id.0.is_empty() || config.id.0.len() > 255 || chunk == 0 {
            return Err(CONFIG);
        }
        Ok(Self {
            config,
            data,
            chunk,
            size,
            offset: 0,
            token,
            generation: None,
            request: None,
        })
    }
    /// Bytes confirmed by the modem.
    pub const fn received(&self) -> u32 {
        self.offset
    }
    /// All segments have received matching successful completion events.
    pub const fn complete(&self) -> bool {
        self.offset == self.size
    }
    fn end(&self) -> u32 {
        self.offset
            .saturating_add(u32::from(self.chunk))
            .min(self.size)
    }
    fn frame(&self) -> pdc::Upload<'a> {
        pdc::Upload {
            frame: pdc::Frame {
                config: self.config,
                size: self.size,
                data: Octets(&self.data[self.offset as usize..self.end() as usize]),
            },
            token: Some(self.token),
        }
    }
    fn advance(&mut self, d: &Configs) -> Result<()> {
        let outcome = d.outcome().ok_or(CHANGED)?;
        if outcome.key != Key::new(pdc::Load::ID, Some(self.token)) {
            return Err(CHANGED);
        }
        outcome.check()?;
        let progress = d.progress().ok_or(MISMATCH)?;
        let end = self.end();
        if progress.reset.unwrap_or(0) != 0
            || progress.remaining != Some(self.size - end)
            || progress.received.is_some_and(|v| v != end)
        {
            return Err(MISMATCH);
        }
        self.request = None;
        self.offset = end;
        self.token = self.token.wrapping_add(1);
        Ok(())
    }
}
impl<T: AsMut<[u8]>, R: AsMut<[u8]>> Controller<Configs, T, R> {
    /// Upload or resume. Both the direct response and a matching progress
    /// indication must arrive before the next segment is sent. No implicit
    /// selection, activation, deletion or restart occurs. A cursor used
    /// before service loss or reset cannot be resumed on the new peer.
    pub async fn upload<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        cursor: &mut Upload<'_>,
        notify: &mut impl FnMut(Event<'_>),
    ) -> Result<()> {
        self.checked(p, h)?;
        if cursor
            .generation
            .is_some_and(|g| g != self.device.generation)
        {
            return Err(CHANGED);
        }
        while !cursor.complete() {
            let expected = if let Some(key) = cursor.request {
                key
            } else {
                let key = self.begin(h, pdc::Load, cursor.frame())?;
                cursor.generation = Some(self.device.generation);
                cursor.request = Some(key);
                key
            };
            if let Some(key) = self.pending() {
                if key != expected {
                    return Err(STATE);
                }
                accepted(self.finish(p, h, pdc::Load, notify).await?)?;
            }
            if self.device.issued != Some(expected) {
                return Err(CHANGED);
            }
            self.drain(p, h, notify).await?;
            cursor.advance(self.device())?;
        }
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn confirmed_upload_progress() {
    let bytes = [0; 16];
    let id = pdc::Id {
        kind: pdc::SOFTWARE,
        id: Octets(&[1]),
    };
    let chunk = kani::any::<u16>();
    kani::assume(chunk > 0);
    let mut cursor = Upload::new(id, &bytes, chunk, kani::any()).unwrap();
    cursor.offset = kani::any();
    kani::assume(cursor.offset < cursor.size);
    let end = cursor.end();
    assert!(end > cursor.offset && end <= cursor.size);
    assert_eq!(
        cursor.frame().frame.data.0.len(),
        (end - cursor.offset) as usize
    );
    assert!(end - cursor.offset <= u32::from(chunk));
}
