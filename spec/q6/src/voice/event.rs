//! CVD uplink, downlink and status notifications.
use super::{Buffers, Frame, Notification, Service, id, opcode as op};
use crate::Tone;
use crate::{
    Error, Result,
    wire::{Writer, get16, get32},
};
/// Asynchronous service event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event<'a> {
    /// Vocoder readiness changed.
    Ready(bool),
    /// True if a microphone break was reported.
    Microphone(bool),
    /// Received DTMF tone.
    Tone(Tone),
    /// In-band encoder frame.
    Encoded(Frame<'a>),
    /// In-band decoder request.
    Request,
    /// Read a shared encoder packet.
    SharedEncoded,
    /// Fill the shared decoder page.
    SharedRequest,
    /// PCM time tick or buffer return.
    Pcm(Notification),
}

impl<'a> Event<'a> {
    /// Unknown service events are ignored. Recognized events require the exact shape.
    pub fn parse(service: Service, opcode: u32, payload: &'a [u8]) -> Result<Option<Self>> {
        let item = match (service, opcode) {
            (Service::Manager, op::ACTIVITY) => {
                if payload.len() != 4 {
                    return Err(Error::Length);
                }
                return Ok(match get32(payload, 0)? {
                    id::MIC_BREAK => Some(Self::Microphone(true)),
                    id::MIC_RESTORED => Some(Self::Microphone(false)),
                    _ => None,
                });
            }
            (Service::Stream, op::TONE) => {
                if payload.len() != 4 {
                    return Err(Error::Length);
                }
                return Ok(Some(Self::Tone(Tone {
                    low: get16(payload, 0)?,
                    high: get16(payload, 2)?,
                })));
            }
            (Service::Stream, op::ENCODER) => {
                return Ok(Some(Self::Encoded(Frame::parse(payload)?)));
            }
            (Service::Processor, op::NOTIFY) => {
                return Ok(Some(Self::Pcm(Notification::parse(payload)?)));
            }
            (Service::Stream, op::READY | op::NOT_READY) => Self::Ready(opcode == op::READY),
            (Service::Stream, op::OOB_ENCODER) => Self::SharedEncoded,
            (Service::Stream, op::OOB_REQUEST) => Self::SharedRequest,
            (Service::Stream, op::REQUEST) => Self::Request,
            _ => return Ok(None),
        };
        if !payload.is_empty() {
            return Err(Error::Length);
        }
        Ok(Some(item))
    }
}
/// One-way CVD packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Signal<'a> {
    /// Send one in-band decoder frame.
    Decode(Frame<'a>),
    /// Release the shared encoder page.
    Consumed,
    /// Publish the shared decoder page.
    Ready,
    /// Provide host PCM buffers.
    Push(Buffers),
}

impl Signal<'_> {
    /// Session destination and event opcode. The Linux APR driver
    /// publishes these notifications as sequential messages with token zero.
    pub const fn route(self) -> (Service, u32) {
        match self {
            Self::Decode(_) => (Service::Stream, op::DECODER),
            Self::Consumed => (Service::Stream, op::OOB_CONSUMED),
            Self::Ready => (Service::Stream, op::OOB_DECODER),
            Self::Push(_) => (Service::Processor, op::PUSH),
        }
    }
    /// Encode the event payload.
    pub fn write(self, dst: &mut [u8]) -> Result<usize> {
        let mut w = Writer::new(dst);
        match self {
            Self::Decode(f) => f.write(&mut w)?,
            Self::Push(b) => b.write(&mut w)?,
            Self::Consumed | Self::Ready => {}
        }
        Ok(w.len())
    }
}
