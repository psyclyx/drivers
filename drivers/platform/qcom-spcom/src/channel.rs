//! One channel to an application of the processor.
//! linux: spcom_send_message, spcom_rx, spcom_signal_rx_done.
use crate::{
    Buffer, Fault, Invalid, Result, Wait,
    error::transport,
    wire::{self, FIRST, HEADER, RX, TX},
};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::Paced,
};
use ipc::{Binding, Packet};
/// Bounded waits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Room on the link. The processor may not have queued a receive
    /// buffer yet.
    pub send: Bound,
    /// Time between two looks for a response.
    pub poll: Duration,
}
impl Timeouts {
    /// Linux retries every 100 ms for as long as the user says.
    pub const LINUX: Self = Self {
        send: Bound::new(ms(5000), ms(100)),
        poll: us(100),
    };
}
/// Who sends the requests. The first message on a channel decides.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// This side.
    Client,
    /// The application.
    Server,
}
/// Channel lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Not bound to a link.
    Closed,
    /// Messages can be exchanged.
    Open,
    /// The link failed. Close the channel.
    Failed,
}
hw::staged! {
    State {
        Closed => Stopped,
        Open => Running,
        Failed => Failed,
    }
}
/// One SPCOM channel.
#[must_use]
pub struct Channel {
    timeouts: Timeouts,
    state: State,
    boot: Binding,
    role: Option<Role>,
    number: u32,
    /// The application waits for a response.
    owed: bool,
    late: u32,
}
impl Channel {
    /// A closed channel.
    pub const fn new(timeouts: Timeouts) -> Self {
        Self {
            timeouts,
            state: State::Closed,
            boot: Binding::new(),
            role: None,
            number: FIRST,
            owed: false,
            late: 0,
        }
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Role on this link, None before the first message.
    pub const fn role(&self) -> Option<Role> {
        self.role
    }
    /// The application waits for [`Self::respond`].
    pub const fn owed(&self) -> bool {
        self.owed
    }
    /// Responses to requests that were given up.
    pub const fn late(&self) -> u32 {
        self.late
    }
    /// The application opened its end of the channel. The role is open
    /// again. linux: spcom_rpdev_probe.
    pub fn open(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Closed {
            return Err(Invalid::State.into());
        }
        self.role = None;
        self.number = FIRST;
        self.owed = false;
        enter(h, &mut self.state, State::Open);
        Ok(())
    }
    /// The link is gone, or no longer needed.
    /// linux: spcom_rpdev_remove.
    pub fn close(&mut self, h: &(impl Diag + ?Sized)) {
        if self.state != State::Closed {
            self.boot.reset();
            self.owed = false;
            enter(h, &mut self.state, State::Closed);
        }
    }
    fn check(&mut self, p: &(impl Packet + ?Sized), h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Open {
            return Err(Invalid::State.into());
        }
        if !self.boot.bind(p.generation()) {
            enter(h, &mut self.state, State::Failed);
            return Err(crate::Error::Gone);
        }
        Ok(())
    }
    fn failed<T>(&mut self, h: &(impl Diag + ?Sized), r: Result<T>) -> Result<T> {
        if r.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        r
    }
    fn become_(&mut self, role: Role) -> Result<()> {
        if self.role.is_some_and(|r| r != role) {
            return Err(Invalid::Role.into());
        }
        self.role = Some(role);
        Ok(())
    }
    async fn send(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        frame: &[u8],
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Send, self.timeouts.send);
        loop {
            let sent = p.try_send(frame).map_err(transport);
            if self.failed(h, sent)? {
                wait.ready(());
                return Ok(());
            }
            wait.not_yet_unread().await?;
            self.check(p, h)?;
        }
    }
    /// Take the next frame off the link into `reply`.
    fn take(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
        reply: &mut [u8],
    ) -> Result<Option<usize>> {
        let mut frame = [0; RX];
        let r = p.try_recv(&mut frame).map_err(transport);
        let Some(n) = self.failed(h, r)? else {
            return Ok(None);
        };
        let r = self.accept(frame.get(..n).unwrap_or(&[]), reply);
        frame.fill(0);
        r
    }
    fn accept(&mut self, frame: &[u8], reply: &mut [u8]) -> Result<Option<usize>> {
        let (number, body) = wire::parse(frame).ok_or(Fault::Wire)?;
        if self.role == Some(Role::Client) {
            if number != self.number {
                self.late = self.late.wrapping_add(1);
                return Ok(None);
            }
        } else {
            self.role = Some(Role::Server);
            self.number = number;
            self.owed = true;
        }
        reply
            .get_mut(..body.len())
            .ok_or(Invalid::Space)?
            .copy_from_slice(body);
        Ok(Some(body.len()))
    }
    /// Send a request with the addresses of `buffers` in it, and wait for
    /// the response. `answer` depends on the request. Returns the length of
    /// the response in `reply`. After a timeout, or if cancelled, the
    /// application may still be working on the request.
    pub async fn request(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        body: &[u8],
        buffers: &[Buffer],
        reply: &mut [u8],
        answer: Duration,
    ) -> Result<usize> {
        self.check(p, h)?;
        let mut frame = [0; TX];
        let n = wire::frame(&mut frame, self.number.wrapping_add(1), body, buffers)?;
        self.become_(Role::Client)?;
        self.number = self.number.wrapping_add(1);
        let r = self.send(p, h, &frame[..n]).await;
        frame.fill(0);
        r?;
        let mut wait = Paced::start(h, Wait::Response, Bound::new(answer, self.timeouts.poll));
        loop {
            self.check(p, h)?;
            if let Some(n) = self.take(p, h, reply)? {
                wait.ready(());
                return Ok(n);
            }
            if let Err(e) = wait.not_yet_unread().await {
                // Nothing may answer this request any more.
                self.number = self.number.wrapping_add(1);
                return Err(e.into());
            }
        }
    }
    /// Take the next request of the application, if there is one. Every
    /// request needs a response before the next.
    pub fn next(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
        request: &mut [u8],
    ) -> Result<Option<usize>> {
        self.check(p, h)?;
        if self.role == Some(Role::Client) {
            return Err(Invalid::Role.into());
        }
        if self.owed {
            return Err(Invalid::State.into());
        }
        self.take(p, h, request)
    }
    /// Answer the last request.
    pub async fn respond(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        body: &[u8],
        buffers: &[Buffer],
    ) -> Result<()> {
        self.check(p, h)?;
        if !self.owed {
            return Err(Invalid::Role.into());
        }
        let mut frame = [0; TX];
        let n = wire::frame(&mut frame, self.number, body, buffers)?;
        let r = self.send(p, h, &frame[..n]).await;
        frame.fill(0);
        r?;
        self.owed = false;
        Ok(())
    }
}
const _: () = assert!(HEADER < RX && TX <= RX);
