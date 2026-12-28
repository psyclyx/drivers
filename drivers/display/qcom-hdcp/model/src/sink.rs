//! The receiver behind the AUX channel.
use crate::{capabilities, pattern};
use dp::hdcp::modern as d;
use dp_aux::Data;
use dp_aux_model::{Memory, Receiver};
use hw::{Instant, Kind};
use qcom_hdcp::Message;

const READY: u8 = 1;
const HASH: u8 = 2;
const PAIRING: u8 = 4;

/// A sink or repeater with HDCP 2.2.
pub struct Sink {
    /// DPCD image.
    pub bytes: Memory,
    /// Status reads without the expected bit.
    pub delay: usize,
    /// Status bits to add, for requests of the sink.
    pub extra: u8,
    /// Complete messages of the source.
    pub messages: Vec<Message>,
    /// Damaged or misplaced writes.
    pub errors: Vec<u32>,
    /// Streams announced last.
    pub streams: Vec<u8>,
    repeater: bool,
    left: usize,
    pending: Vec<u8>,
}
impl Sink {
    /// A capable sink.
    #[must_use]
    pub fn new(repeater: bool) -> Self {
        let mut s = Self {
            bytes: Memory::default(),
            delay: 0,
            extra: 0,
            messages: vec![],
            errors: vec![],
            streams: vec![],
            repeater,
            left: 0,
            pending: vec![],
        };
        Self::seed(repeater, |a, b| s.store(a, b));
        s
    }
    /// Body of a message of the sink.
    #[must_use]
    pub fn body(m: Message, repeater: bool) -> Vec<u8> {
        let len = m.window().1;
        let mut b = pattern(m, len);
        match m {
            Message::Certificate => b[len - 3..].copy_from_slice(&capabilities(repeater)),
            // One level with two devices.
            Message::Receivers => b[..2].copy_from_slice(&[2, 0x20]),
            _ => {}
        }
        b
    }
    /// Publish every message of the sink.
    pub fn seed(repeater: bool, mut write: impl FnMut(u32, &[u8])) {
        for m in [
            Message::Certificate,
            Message::Hash,
            Message::Pairing,
            Message::LocalityHash,
            Message::Receivers,
            Message::StreamsReady,
        ] {
            write(m.window().0, &Self::body(m, repeater));
        }
    }
    fn store(&mut self, address: u32, data: &[u8]) {
        for (a, b) in (address..).zip(data) {
            self.bytes.set(a, *b);
        }
    }
    fn status(&mut self, bits: u8) {
        self.bytes.set(d::RX_STATUS, bits);
        self.left = self.delay;
    }
    fn receive(&mut self, address: u32, data: &[u8]) {
        if address == d::STREAM_TYPE {
            self.streams = data.to_vec();
            self.messages.push(Message::Type);
            return;
        }
        let sent = [
            Message::Init,
            Message::FreshKey,
            Message::StoredKey,
            Message::Locality,
            Message::SessionKey,
            Message::Acknowledge,
            Message::Streams,
        ];
        // A new message drops an unfinished one.
        if sent.iter().any(|m| m.window().0 == address) {
            self.pending.clear();
        }
        // The window this write belongs to.
        let start = address - self.pending.len() as u32;
        let Some(m) = sent.into_iter().find(|m| m.window().0 == start) else {
            self.errors.push(address);
            return;
        };
        self.pending.extend(data);
        let len = if m == Message::Streams {
            match self.pending[..] {
                [_, _, _, _, k, ..] => 5 + usize::from(k) * 2,
                _ => usize::MAX,
            }
        } else {
            m.window().1
        };
        if self.pending.len() < len {
            return;
        }
        let body = core::mem::take(&mut self.pending);
        if m == Message::Streams {
            self.streams = body[5..].to_vec();
        } else if body != pattern(m, len) {
            self.errors.push(address);
            return;
        }
        self.messages.push(m);
        match m {
            Message::Init => {
                self.extra = 0;
                self.status(0);
            }
            Message::FreshKey | Message::StoredKey => self.status(HASH),
            Message::SessionKey if self.repeater => self.status(READY),
            _ => {}
        }
    }
    /// Publish a changed receiver list.
    pub fn change(&mut self) {
        self.status(READY);
    }
}
impl Receiver for Sink {
    fn command(&mut self, now: Instant, address: u32, data: Data<'_>) -> Result<(), Kind> {
        match data {
            Data::Write(b) => {
                self.receive(address, b);
                Ok(())
            }
            Data::Read(b) if address == d::RX_STATUS => {
                b[0] = self.extra;
                if self.left == 0 {
                    b[0] |= self.bytes.get(address);
                } else {
                    self.left -= 1;
                }
                Ok(())
            }
            Data::Read(b) => {
                // Reading a message clears its bit.
                if address == d::H_PRIME {
                    let key = [Message::FreshKey, Message::StoredKey];
                    let last = self.messages.iter().rfind(|m| key.contains(m));
                    let fresh = last == Some(&Message::FreshKey);
                    self.status(if fresh { PAIRING } else { 0 });
                } else if matches!(address, d::EKH_KM_RD | d::RX_INFO) {
                    self.status(0);
                }
                self.bytes.command(now, address, Data::Read(b))
            }
        }
    }
}
