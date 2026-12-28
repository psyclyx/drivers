//! A trusted application and a sink that check each other.
//!
//! There is no cryptography. Every message has a fixed synthetic pattern,
//! [`pattern`], that depends on its identifier and the byte position. Both
//! sides reject anything else, and the application enforces its call order.
#![forbid(unsafe_code)]
mod sink;
use core::time::Duration;
use dp::hdcp::modern;
use hw::{Diag, Kind, Sleep};
use qcom_hdcp::{Application, Message, Method, Output, Reply};
pub use sink::Sink;

/// Body of a message, without its identifier.
#[must_use]
pub fn pattern(m: Message, len: usize) -> Vec<u8> {
    (0..len).map(|i| (m as u8) << 4 ^ i as u8 ^ 0x5a).collect()
}
/// Version the application reports.
pub const VERSION: u32 = 0x02_01_03;

/// Injected behavior of the application.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Refuse this method once with this status.
    Refuse(Method, i32),
    /// Answer this message with these bytes, identifier included.
    Answer(Message, &'static [u8]),
    /// The transport fails from this call on.
    Broken(usize, Kind),
    /// Report another number of bytes for the numbers of this method.
    Short(Method),
}
/// The application `hdcp2p2`.
pub struct Trusted {
    /// Loaded keys are valid.
    pub keys: bool,
    /// Reported version.
    pub version: u32,
    /// The sink was paired before.
    pub paired: bool,
    /// Locality checks to fail.
    pub locality: u16,
    /// Stream lists to send again.
    pub streams: u16,
    /// Number of streams in a list.
    pub count: u16,
    /// The sink is a repeater.
    pub repeater: bool,
    /// Time each call takes.
    pub latency: Duration,
    /// Time from the effect of a call to its reply.
    pub lag: Duration,
    /// Faults.
    pub faults: Vec<Fault>,
    /// Methods in order.
    pub calls: Vec<Method>,
    /// Messages of the sink in order.
    pub messages: Vec<Message>,
    /// Arguments and results of completed calls.
    pub trace: Vec<Call>,
    /// The cipher is on.
    pub encrypting: bool,
    /// The application is open.
    pub open: bool,
    /// Rule violations.
    pub errors: Vec<&'static str>,
    /// Open session.
    pub session: Option<u32>,
    /// Live transmitter.
    pub context: Option<u32>,
    /// Message that has to come next.
    pub expected: Option<Message>,
    /// The sink is authenticated.
    pub done: bool,
}
/// One completed call.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Call {
    /// Method number.
    pub method: u32,
    /// Input buffers.
    pub input: Vec<Vec<u8>>,
    /// Status.
    pub status: i32,
    /// Output buffers as written.
    pub output: Vec<Vec<u8>>,
}
impl Default for Trusted {
    fn default() -> Self {
        Self {
            keys: true,
            version: VERSION,
            paired: false,
            locality: 0,
            streams: 0,
            count: 1,
            repeater: false,
            latency: Duration::ZERO,
            lag: Duration::ZERO,
            faults: vec![],
            calls: vec![],
            messages: vec![],
            trace: vec![],
            encrypting: false,
            open: false,
            errors: vec![],
            session: None,
            context: None,
            expected: None,
            done: false,
        }
    }
}
impl Trusted {
    /// Whether everything was closed again.
    #[must_use]
    pub fn released(&self) -> bool {
        !self.open && self.session.is_none() && self.context.is_none() && !self.encrypting
    }
    fn wrong(&mut self, bad: bool, what: &'static str) -> i32 {
        if bad {
            self.errors.push(what);
            return -1;
        }
        0
    }
    fn message(&self, m: Message) -> Vec<u8> {
        let mut out = vec![m as u8];
        if m == Message::Streams {
            out.extend([0, 0, 1]);
            out.extend(self.count.to_be_bytes());
            out.extend((0..self.count).flat_map(|i| [i as u8, 0]));
        } else {
            out.extend(pattern(m, m.window().1));
        }
        out
    }
    /// Process a message of the sink. Returns the answer and the flag.
    fn received(&mut self, data: &[u8]) -> Option<(Vec<u8>, u32)> {
        let m = Message::parse(*data.first()?)?;
        if self.expected != Some(m) && m != Message::Receivers {
            self.errors.push("message out of order");
            return None;
        }
        if data[1..] != Sink::body(m, self.repeater)[..] {
            self.errors.push("message damaged");
            return None;
        }
        self.messages.push(m);
        let again = |n: &mut u16| {
            let left = *n;
            *n = left.saturating_sub(1);
            left != 0
        };
        let mut flag = 0;
        let (answer, expected) = match m {
            Message::Certificate if self.paired => (Some(Message::StoredKey), Message::Hash),
            Message::Certificate => (Some(Message::FreshKey), Message::Hash),
            Message::Hash if self.paired => (Some(Message::Locality), Message::LocalityHash),
            Message::Hash => (None, Message::Pairing),
            Message::Pairing => (Some(Message::Locality), Message::LocalityHash),
            Message::LocalityHash if again(&mut self.locality) => {
                (Some(Message::Locality), Message::LocalityHash)
            }
            Message::LocalityHash => {
                flag = u32::from(self.repeater);
                self.done = !self.repeater;
                (Some(Message::SessionKey), Message::Receivers)
            }
            Message::Receivers => (Some(Message::Acknowledge), Message::StreamsReady),
            Message::StreamsReady if again(&mut self.streams) => {
                (Some(Message::Streams), Message::StreamsReady)
            }
            Message::StreamsReady => {
                self.done = true;
                (None, Message::Receivers)
            }
            _ => return None,
        };
        self.expected = Some(expected);
        let answer = answer.map_or(vec![], |a| self.message(a));
        Some((answer, flag))
    }
    /// Serve one call. Returns the status and the outputs.
    fn serve(&mut self, method: Method, input: &[&[u8]]) -> (i32, Vec<Vec<u8>>) {
        let number = |i: usize| {
            let b = input.get(i).copied().unwrap_or(&[]);
            b.try_into().map(u32::from_le_bytes).ok()
        };
        let word = |v: u32| v.to_le_bytes().to_vec();
        let words = |v: [u32; 3]| v.map(u32::to_le_bytes).concat();
        let session = self.session.is_some() && number(0) == self.session;
        let context = self.context.is_some() && number(0) == self.context;
        // Nothing to release is no violation, just a refusal.
        let gone = match method {
            Method::Deinit => !self.open,
            Method::SessionDeinit => self.session.is_none(),
            Method::TransmitterDeinit => self.context.is_none(),
            _ => false,
        };
        if gone {
            return (-2, vec![]);
        }
        let bad = match method {
            Method::Version => false,
            Method::Init => self.open || number(0) != Some(0x02_01_00),
            Method::VerifyKey => !self.open,
            Method::Deinit => self.session.is_some(),
            Method::SessionInit => {
                !self.open || self.session.is_some() || number(0) != Some(Output::Dp as u32)
            }
            Method::SessionDeinit | Method::TransmitterInit => !session || self.context.is_some(),
            Method::Received => self.context.is_none() || number(1) != self.context,
            _ => !context,
        };
        let status = self.wrong(bad, "call out of order");
        if status != 0 {
            return (status, vec![]);
        }
        let mut out = vec![];
        match method {
            Method::Version => out.push(word(self.version)),
            Method::Init => {
                self.open = true;
                out.push(word(self.version));
            }
            Method::VerifyKey if !self.keys => return (7, out),
            Method::VerifyKey => {}
            Method::Deinit => self.open = false,
            Method::SessionInit => {
                self.session = Some(0x51);
                out.push(word(0x51));
            }
            Method::SessionDeinit => self.session = None,
            Method::TransmitterInit => {
                self.context = Some(0xc0);
                out.push(word(0xc0));
            }
            Method::TransmitterDeinit => {
                self.context = None;
                self.encrypting = false;
            }
            Method::StartAuth => {
                // The context changes here.
                self.context = Some(0xc1);
                self.expected = Some(Message::Certificate);
                self.done = false;
                out = vec![words([100, 0, 0xc1]), self.message(Message::Init)];
            }
            Method::Received => {
                let Some((answer, flag)) = self.received(input[0]) else {
                    return (9, out);
                };
                let answer = self
                    .faults
                    .iter()
                    .find_map(|f| match f {
                        Fault::Answer(m, b) if Some(*m) == Message::parse(input[0][0]) => {
                            Some(b.to_vec())
                        }
                        _ => None,
                    })
                    .unwrap_or(answer);
                out = vec![words([20, flag, 0]), answer];
            }
            Method::QueryStreamType => out = vec![self.message(Message::Streams), word(20)],
            Method::SetHardwareKey => {
                let status = self.wrong(!self.done, "cipher before authentication");
                self.encrypting = status == 0;
                return (status, out);
            }
        }
        (0, out)
    }
}
impl Application for Trusted {
    type Error = Kind;
    async fn invoke<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        method: Method,
        input: &[&[u8]],
        output: &mut [&mut [u8]],
    ) -> Result<Reply, Kind> {
        let index = self.calls.len();
        self.calls.push(method);
        hw::wait::delay(h, self.latency).await;
        for f in &self.faults {
            if let Fault::Broken(n, kind) = f
                && *n <= index
            {
                return Err(*kind);
            }
        }
        let refused = |f: &Fault| matches!(f, Fault::Refuse(m, _) if *m == method);
        let (status, mut values) = match self.faults.iter().position(refused) {
            Some(i) => {
                let Fault::Refuse(_, status) = self.faults.remove(i) else {
                    unreachable!()
                };
                (status, vec![])
            }
            None => self.serve(method, input),
        };
        if self.faults.contains(&Fault::Short(method)) {
            for v in &mut values {
                v.pop();
            }
        }
        let mut reply = Reply {
            status,
            written: [0; 2],
        };
        for ((room, value), n) in output.iter_mut().zip(&values).zip(&mut reply.written) {
            room[..value.len()].copy_from_slice(value);
            *n = value.len();
        }
        self.trace.push(Call {
            method: method as u32,
            input: input.iter().map(|b| b.to_vec()).collect(),
            status,
            output: values,
        });
        hw::wait::delay(h, self.lag).await;
        Ok(reply)
    }
}
/// Receiver capabilities of an HDCP 2.2 sink.
#[must_use]
pub const fn capabilities(repeater: bool) -> [u8; 3] {
    [2, 0, if repeater { 3 } else { 2 }]
}
/// Address of the receiver capabilities.
pub const RX_CAPS: u32 = modern::RX_CAPS;
