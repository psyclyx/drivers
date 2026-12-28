//! Authentication and lifecycle.
//!
//! linux: sde_hdcp_2x.c, dp_hdcp2p2.c, hdcp_smcinvoke.c.
use crate::{
    Application, Error, Fault, Invalid, Message, Method, Result, Unsupported, Wait, app, sink,
    wire::{REQUEST, RESPONSE, streams},
};
use core::time::Duration;
use dp::hdcp::{Topology, Version};
use dp_aux::Aux;
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms, wait};

// linux: hdcp_main.h HDCP_CLIENT_MAKE_VERSION(2, 1, 0).
const CLIENT: u32 = 0x02_01_00;
// linux: hdcp_main.h HDCP_TXMTR_SUBSTATE_WAITING_FOR_RECIEVERID_LIST.
const REPEATER: u32 = 1;
const fn minor(version: u32) -> u32 {
    version >> 8 & 0xff
}

/// Lifecycle state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Nothing sent to the application.
    New,
    /// Opening the application.
    Starting,
    /// A transmitter exists.
    Ready,
    /// Exchange in progress.
    Authenticating,
    /// The cipher is on for an authenticated sink.
    Protected,
    /// Looking at a request of the sink.
    Checking,
    /// Closing the application.
    Stopping,
    /// The application is closed.
    Stopped,
    /// The application did not close. Call [`Controller::stop`] again.
    Failed,
}
hw::staged! { State {
    New => Attached, Starting => Handoff, Ready => Configured,
    Authenticating => Configured, Protected => Running, Checking => Configured,
    Stopping => Configured, Stopped => Stopped, Failed => Failed,
} }

/// DisplayPort output as the application numbers it.
/// linux: sde_hdcp_2x.h sde_hdcp_2x_device_type, dp_hdcp2p2_register.
/// HDMI and multi-stream types are left out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Output {
    /// First controller. The only one on SM8850 phones.
    Dp = 0x8002,
    /// Fourth controller of the first display subsystem.
    Dp3 = 0x8008,
    /// Fourth controller of the second display subsystem.
    Dp7 = 0x1_8008,
}
/// Content type sent to a sink that is no repeater. For a repeater the
/// application chooses.
/// linux: sde_hdcp_2x.c sde_hdcp_2x_stream_type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Content {
    /// May pass to devices with older protection.
    Type0 = 0,
    /// Only for HDCP 2.2 devices.
    Type1 = 1,
}
/// Deadlines and delays.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// From the first message to the certificate.
    pub certificate: Duration,
    /// H prime after a new master key.
    pub fresh: Bound,
    /// H prime after a stored master key.
    pub stored: Bound,
    /// Pairing information.
    pub pairing: Bound,
    /// From the locality nonce to its answer.
    pub locality: Duration,
    /// Receiver list of a repeater.
    pub receivers: Bound,
    /// Longest delay the application can ask for ahead of the answer to
    /// the stream list.
    pub streams: Duration,
    /// From the session key to the cipher.
    pub encryption: Duration,
    /// Rest for the sink after an AUX failure.
    pub backoff: Duration,
}
impl Timeouts {
    /// linux: AKE_SEND_CERT_MSG_DELAY, sde_hdcp_2x_wait_for_response,
    /// sde_hdcp_2x_adjust_transaction_params, SLEEP_SET_HW_KEY_MS, msleep in
    /// dp_hdcp2p2_send_msg. Linux has no poll interval and no limit for
    /// `streams`. Those are choices of this driver.
    pub const LINUX: Self = Self {
        certificate: ms(50),
        fresh: Bound::new(ms(1000), ms(10)),
        stored: Bound::new(ms(250), ms(10)),
        pairing: Bound::new(ms(250), ms(10)),
        locality: Duration::ZERO,
        receivers: Bound::new(ms(3000), ms(10)),
        streams: ms(1000),
        encryption: ms(300),
        backoff: ms(1000),
    };
}
/// Settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Output to protect.
    pub output: Output,
    /// Content type for a plain sink.
    pub content: Content,
    /// Limit for each step the application repeats, the locality check and
    /// the stream list. Linux leaves the limit to the application.
    pub rounds: u16,
    /// Delays.
    pub timeouts: Timeouts,
}
impl Config {
    /// First output with Linux timing.
    pub const LINUX: Self = Self {
        output: Output::Dp,
        content: Content::Type0,
        rounds: 1024,
        timeouts: Timeouts::LINUX,
    };
    fn validate(self) -> Result<()> {
        let t = self.timeouts;
        let paced = [t.fresh, t.stored, t.pairing, t.receivers]
            .iter()
            .all(|b| b.is_paced());
        if paced && self.rounds != 0 {
            Ok(())
        } else {
            Err(Invalid::Timing.into())
        }
    }
}
/// Message buffers. They hold only what crosses the AUX channel.
#[derive(Debug)]
pub struct Scratch {
    request: [u8; REQUEST],
    response: [u8; RESPONSE],
}
impl Scratch {
    /// Empty buffers.
    pub const EMPTY: Self = Self {
        request: [0; REQUEST],
        response: [0; RESPONSE],
    };
}
/// An authenticated sink.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Session {
    /// Devices behind a repeater.
    pub topology: Option<Topology>,
}
/// Result of [`Controller::check`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// The session continues.
    Unchanged,
    /// The session continues with another receiver list.
    Topology,
    /// The sink ended the session with this status. The application is
    /// closed. Start and authenticate again.
    Revoked(u8),
}
/// HDCP on one DisplayPort output.
#[must_use]
pub struct Controller<'a, A> {
    app: A,
    buffer: &'a mut Scratch,
    cfg: Config,
    state: State,
    opened: bool,
    /// Release whose effect is unknown, because its call or the one it
    /// undoes had no reply.
    doubt: Option<Method>,
    session: Option<u32>,
    context: Option<u32>,
    version: u32,
    length: usize,
    delay: Duration,
    repeater: bool,
    authenticated: Session,
}
impl<'a, A: Application> Controller<'a, A> {
    /// Attach to a loaded application. Nothing is sent.
    pub fn new(app: A, buffer: &'a mut Scratch, cfg: Config) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            app,
            buffer,
            cfg,
            state: State::New,
            opened: false,
            doubt: None,
            session: None,
            context: None,
            version: 0,
            length: 0,
            delay: Duration::ZERO,
            repeater: false,
            authenticated: Session { topology: None },
        })
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// The current session. Show protected content only with one.
    pub fn session(&self) -> Option<Session> {
        (self.state == State::Protected).then_some(self.authenticated)
    }
    /// Version of the application, major, minor and patch in one byte each.
    pub const fn version(&self) -> u32 {
        self.version
    }
    /// Whether the application holds nothing for this controller.
    pub const fn released(&self) -> bool {
        !self.opened && self.session.is_none() && self.context.is_none()
    }
    /// Give the application back. Stop first, or unload it afterwards.
    pub fn into_application(self) -> A {
        self.app
    }

    // linux: hdcp_get_version, hdcp2_app_init.
    async fn open(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        app::number(&mut self.app, h, Method::Version, None).await?;
        // A call without a reply may have opened it.
        self.opened = true;
        self.doubt = Some(Method::Deinit);
        let r = app::number(&mut self.app, h, Method::Init, Some(CLIENT)).await;
        let refused = matches!(r, Err(Error::Device(Fault::Status { .. })));
        if refused || r.is_ok() {
            self.opened = !refused;
            self.doubt = None;
        }
        self.version = r?;
        if minor(self.version) != minor(CLIENT) {
            return Err(Unsupported::Version(self.version).into());
        }
        Ok(())
    }
    /// Release something. A refusal after an attempt without a reply means
    /// that it is already gone.
    async fn release(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        method: Method,
        id: Option<u32>,
    ) -> Result<()> {
        let doubt = self.doubt.replace(method) == Some(method);
        let r = app::order(&mut self.app, h, method, id).await;
        let refused = matches!(r, Err(Error::Device(Fault::Status { .. })));
        if refused || r.is_ok() {
            self.doubt = None;
        }
        if refused && doubt { Ok(()) } else { r }
    }
    async fn close(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if let Some(c) = self.context {
            self.release(h, Method::TransmitterDeinit, Some(c)).await?;
            self.context = None;
        }
        if let Some(s) = self.session {
            self.release(h, Method::SessionDeinit, Some(s)).await?;
            self.session = None;
        }
        if self.opened {
            self.release(h, Method::Deinit, None).await?;
            self.opened = false;
        }
        Ok(())
    }
    async fn finish(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        let r = self.close(h).await;
        *self.buffer = Scratch::EMPTY;
        let state = if r.is_ok() {
            State::Stopped
        } else {
            State::Failed
        };
        enter(h, &mut self.state, state);
        r
    }
    // linux: sde_hdcp_2x_clean after any failure.
    async fn fail(&mut self, h: &(impl Sleep + Diag + ?Sized), e: Error) -> Error {
        if matches!(
            e,
            Error::Device(Fault::Aux { .. })
                | Error::Timeout {
                    waiting_for: Wait::Transfer,
                    ..
                }
        ) {
            // linux: "TZ starts hdcp re-authentication right after previous
            // failures and some dongles doesn't like it."
            wait::delay(h, self.cfg.timeouts.backoff).await;
        }
        hw::ignore(h, Wait::Release, self.finish(h).await);
        e
    }
    fn idle(&self) -> Result<()> {
        if matches!(self.state, State::New | State::Stopped) {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    /// Whether this device has valid keys. Opens and closes the
    /// application. linux: hdcp2_feature_supported_smcinvoke.
    pub async fn provisioned(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<bool> {
        self.idle()?;
        enter(h, &mut self.state, State::Starting);
        let r = match self.open(h).await {
            Ok(()) => app::order(&mut self.app, h, Method::VerifyKey, None).await,
            Err(e) => Err(e),
        };
        let valid = match r {
            Ok(()) => true,
            Err(Error::Device(Fault::Status {
                method: Method::VerifyKey,
                ..
            })) => false,
            Err(e) => return Err(self.fail(h, e).await),
        };
        self.finish(h).await?;
        Ok(valid)
    }
    /// Open the application and create a transmitter. A failure closes it.
    /// linux: hdcp2_app_start_smcinvoke.
    pub async fn start(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.idle()?;
        enter(h, &mut self.state, State::Starting);
        if let Err(e) = self.create(h).await {
            return Err(self.fail(h, e).await);
        }
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    async fn create(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.open(h).await?;
        let output = self.cfg.output as u32;
        let session = app::number(&mut self.app, h, Method::SessionInit, Some(output)).await?;
        self.session = Some(session);
        let context = app::number(&mut self.app, h, Method::TransmitterInit, Some(session)).await?;
        self.context = Some(context);
        Ok(())
    }
    /// Close the application, which ends encryption. Blank protected content
    /// first. After an error the call can be repeated.
    /// linux: hdcp2_app_stop_smcinvoke.
    pub async fn stop(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.state == State::New {
            return Ok(());
        }
        self.finish(h).await
    }
    /// Authenticate the sink and turn the cipher on. Video must be running.
    /// A failure closes the application.
    pub async fn authenticate(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<Session> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Authenticating);
        match self.exchange(h, a).await {
            Ok(s) => {
                self.authenticated = s;
                enter(h, &mut self.state, State::Protected);
                Ok(s)
            }
            Err(e) => Err(self.fail(h, e).await),
        }
    }
    // linux: sde_hdcp_2x_get_next_message gives the order.
    async fn exchange(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<Session> {
        let t = self.cfg.timeouts;
        self.begin(h).await?;
        self.send(h, a, Message::Init).await?;
        wait::delay(h, t.certificate).await;
        self.receive(h, a, Message::Certificate).await?;
        let key = self.next(
            Message::Certificate,
            &[Message::FreshKey, Message::StoredKey],
        )?;
        self.send(h, a, key).await?;
        let fresh = key == Message::FreshKey;
        let bound = if fresh { t.fresh } else { t.stored };
        sink::ready(a, h, Wait::Hash, bound).await?;
        self.receive(h, a, Message::Hash).await?;
        let mut last = Message::Hash;
        if fresh {
            sink::ready(a, h, Wait::Pairing, t.pairing).await?;
            last = Message::Pairing;
            self.receive(h, a, last).await?;
        }
        self.next(last, &[Message::Locality])?;
        self.locality(h, a).await?;
        self.send(h, a, Message::SessionKey).await?;
        let topology = if self.repeater {
            let topology = self.receivers(h, a).await?;
            self.streams(h, a).await?;
            Some(topology)
        } else {
            let (address, _) = Message::Type.window();
            sink::write(a, h, address, &[self.cfg.content as u8]).await?;
            None
        };
        wait::delay(h, t.encryption).await;
        app::order(&mut self.app, h, Method::SetHardwareKey, self.context).await?;
        Ok(Session { topology })
    }
    async fn locality(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<()> {
        for _ in 0..self.cfg.rounds {
            self.send(h, a, Message::Locality).await?;
            wait::delay(h, self.cfg.timeouts.locality).await;
            self.receive(h, a, Message::LocalityHash).await?;
            let next = self.next(
                Message::LocalityHash,
                &[Message::Locality, Message::SessionKey],
            )?;
            if next == Message::SessionKey {
                return Ok(());
            }
        }
        Err(Fault::Rounds.into())
    }
    async fn receivers(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<Topology> {
        sink::ready(a, h, Wait::Receivers, self.cfg.timeouts.receivers).await?;
        self.receive(h, a, Message::Receivers).await?;
        let info = [self.buffer.request[1], self.buffer.request[2]];
        self.next(Message::Receivers, &[Message::Acknowledge])?;
        self.send(h, a, Message::Acknowledge).await?;
        Ok(Topology::parse(Version::V22, info))
    }
    // linux: sde_hdcp_2x_query_stream, sde_hdcp_2x_msg_recvd.
    async fn streams(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<()> {
        self.query(h).await?;
        self.next(Message::Acknowledge, &[Message::Streams])?;
        for _ in 0..self.cfg.rounds {
            self.send(h, a, Message::Streams).await?;
            wait::delay(h, self.delay.min(self.cfg.timeouts.streams)).await;
            self.receive(h, a, Message::StreamsReady).await?;
            if self.message() != Some(Message::Streams) {
                return Ok(());
            }
        }
        Err(Fault::Rounds.into())
    }
    /// The application's message, if it is known.
    fn message(&self) -> Option<Message> {
        self.body().and_then(|(id, _)| Message::parse(id))
    }
    fn body(&self) -> Option<(u8, &[u8])> {
        let (id, body) = self.buffer.response[..self.length].split_first()?;
        Some((*id, body))
    }
    /// Require one of these messages. Linux takes the address from its own
    /// order and does not compare. A message at the address of another one
    /// cannot succeed.
    fn next(&self, after: Message, allowed: &[Message]) -> Result<Message> {
        match self.message() {
            Some(m) if allowed.contains(&m) => Ok(m),
            _ => {
                let id = self.body().map_or(0, |b| b.0);
                Err(Fault::Reply { after, id }.into())
            }
        }
    }
    async fn send(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
        m: Message,
    ) -> Result<()> {
        let body = self.body().map_or(&[][..], |b| b.1);
        let Some(len) = m.length(body) else {
            return Err(if m == Message::Streams {
                Fault::Streams(streams(body).unwrap_or(0))
            } else {
                Fault::Short {
                    message: m,
                    len: body.len(),
                }
            }
            .into());
        };
        sink::write(a, h, m.window().0, &body[..len]).await
    }
    /// Read a message and give it to the application.
    async fn receive(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
        m: Message,
    ) -> Result<()> {
        let (address, len) = m.window();
        let request = &mut self.buffer.request[..=len];
        request[0] = m as u8;
        let begin = h.now();
        sink::read(a, h, address, &mut request[1..]).await?;
        // linux: transaction_timeout in hdcp_msg_lookup.
        let limit = match m {
            Message::Certificate => ms(110),
            Message::Hash | Message::StreamsReady => ms(7),
            Message::Pairing => ms(5),
            _ => Duration::MAX,
        };
        if h.now().since(begin) > limit {
            return Err(Error::Timeout {
                waiting_for: Wait::Transfer,
                timeout: hw::error::Timeout::new(limit),
            });
        }
        let context = self.context.unwrap_or(0).to_le_bytes();
        let mut numbers = [0; 12];
        self.length = 0;
        let written = app::call(
            &mut self.app,
            h,
            Method::Received,
            &[request, &context],
            &mut [&mut numbers, &mut self.buffer.response],
        )
        .await?;
        let [timeout, flag, _] = numbers3(Method::Received, written[0], numbers)?;
        self.length = written[1];
        self.delay = ms(timeout.into());
        // linux: hdcp2_app_process_msg_smcinvoke. The flag is taken over
        // with the session key.
        self.repeater |= flag == REPEATER;
        Ok(())
    }
    // linux: hdcp2_app_start_auth_smcinvoke.
    async fn begin(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let context = self.context.unwrap_or(0).to_le_bytes();
        let mut numbers = [0; 12];
        self.length = 0;
        self.repeater = false;
        let written = app::call(
            &mut self.app,
            h,
            Method::StartAuth,
            &[&context],
            &mut [&mut numbers, &mut self.buffer.response],
        )
        .await?;
        let [_, _, context] = numbers3(Method::StartAuth, written[0], numbers)?;
        self.context = Some(context);
        self.length = written[1];
        match self.message() {
            Some(Message::Init) => Ok(()),
            _ => Err(Fault::Reply {
                after: Message::Init,
                id: self.body().map_or(0, |b| b.0),
            }
            .into()),
        }
    }
    async fn query(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let context = self.context.unwrap_or(0).to_le_bytes();
        let mut timeout = [0; 4];
        self.length = 0;
        let method = Method::QueryStreamType;
        let [len, size] = app::call(
            &mut self.app,
            h,
            method,
            &[&context],
            &mut [&mut self.buffer.response, &mut timeout],
        )
        .await?;
        if size != timeout.len() {
            return Err(Fault::Size { method, len: size }.into());
        }
        self.length = len;
        self.delay = ms(u32::from_le_bytes(timeout).into());
        Ok(())
    }
    /// Look at the receiver status after CP_IRQ. Blank protected content
    /// before the call and show it again only if a session remains.
    /// linux: dp_hdcp2p2_cp_irq, dp_hdcp2p2_link_check.
    pub async fn check(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<Action> {
        if self.state != State::Protected {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Checking);
        match self.inspect(h, a).await {
            Ok(Action::Revoked(status)) => {
                self.finish(h).await?;
                Ok(Action::Revoked(status))
            }
            Ok(action) => {
                enter(h, &mut self.state, State::Protected);
                Ok(action)
            }
            Err(e) => Err(self.fail(h, e).await),
        }
    }
    async fn inspect(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<Action> {
        let s = sink::status(a, h).await?;
        if sink::aborted(s) {
            return Ok(Action::Revoked(s.raw));
        }
        if self.repeater && s.ready() {
            let topology = self.receivers(h, a).await?;
            self.authenticated.topology = Some(topology);
            return Ok(Action::Topology);
        }
        Ok(Action::Unchanged)
    }
}
fn numbers3(method: Method, len: usize, b: [u8; 12]) -> Result<[u32; 3]> {
    if len != b.len() {
        return Err(Fault::Size { method, len }.into());
    }
    let [a0, a1, a2, a3, b0, b1, b2, b3, c0, c1, c2, c3] = b;
    Ok([[a0, a1, a2, a3], [b0, b1, b2, b3], [c0, c1, c2, c3]].map(u32::from_le_bytes))
}
