//! ISO 7816 command framing on the UIM channel service.
//! A QMI response describes delivery and may carry a second, independent
//! card status. Keep the two decisions separate. In particular SW1 61
//! and 6C leave any follow-up command to the card owner.

use super::{Cards, Event};
use crate::{
    Controller, Error, Invalid, Result,
    error::{CONFIG, MISMATCH, frame},
};
use hw::{Diag, Sleep};
use ipc::Packet;
use iso7816::{Command, Response};
use qmi::{
    Header, Status,
    radio::{Octets, Reply},
    uim::{self, channel},
};

/// Logical destination and optional UIM procedure-byte setting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Apdu {
    /// One-based logical slot.
    pub slot: u8,
    /// UIM logical channel. Zero denotes the basic channel.
    pub channel: Option<u8>,
    /// Optional firmware policy, zero or one.
    pub procedure: Option<u8>,
}

impl Apdu {
    /// Largest encoded command that fits the lengths of UIM's Send APDU
    /// TLVs, excluding any tighter card, modem, router or packet buffer limit.
    pub const fn capacity(self) -> usize {
        const REQUIRED: usize = qmi::TLV_HEADER + 1 + qmi::TLV_HEADER + 2;
        const OPTIONAL: usize = qmi::TLV_HEADER + 1;
        qmi::MAX_PAYLOAD
            - REQUIRED
            - OPTIONAL * (self.channel.is_some() as usize + self.procedure.is_some() as usize)
    }
}

/// UIM command disposition. `status` always refers to the QMI transaction.
/// The independent ISO status word is available on complete card responses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Delivery<'a> {
    /// One packet holds the complete card response.
    Direct {
        /// Modem status.
        status: Status,
        /// Borrowed response APDU.
        response: Response<'a>,
    },
    /// The modem chose long-response delivery, sometimes reported with
    /// QMI's insufficient-resources status. Fragments may have arrived
    /// before the descriptor. Use [`Controller::drain`] and
    /// [`Controller::long_apdu`] when storage was supplied.
    Long {
        /// Modem status.
        status: Status,
        /// Reassembly token and byte count, including SW1 and SW2.
        pending: channel::Pending,
    },
    /// The modem refused the request without returning card data.
    Rejected(Status),
}

impl<'a> Delivery<'a> {
    /// Interpret a direct reply, including a negative acknowledgement
    /// containing a long-response descriptor.
    pub fn parse(reply: Reply<'a, channel::Response<'a>>) -> Result<Self> {
        let (status, fields) = match reply {
            Reply::Success(fields) => (Status::OK, fields),
            Reply::Rejected(f) => (f.status, f.detail().map_err(frame)?),
        };
        match (fields.data, fields.long) {
            (Some(v), None) => Ok(Self::Direct {
                status,
                response: Response::parse(v.0).map_err(|_| MISMATCH)?,
            }),
            (None, Some(pending)) if pending.size >= 2 => Ok(Self::Long { status, pending }),
            (None, None) if !status.is_ok() => Ok(Self::Rejected(status)),
            _ => Err(MISMATCH),
        }
    }
}

impl<T: AsMut<[u8]>, R: AsMut<[u8]>> Controller<Cards<'_>, T, R> {
    /// Validate and queue one short or extended APDU on a caller-selected
    /// channel. The caller controls CLA and any command chaining. The used
    /// prefix of `scratch` is cleared after copying into the transport.
    /// Clear packet storage separately via [`Self::clear`] after completion.
    pub fn begin_apdu<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        link: Apdu,
        command: Command<'_>,
        scratch: &mut [u8],
    ) -> Result<Header> {
        let n = command.size().map_err(|_| CONFIG)?;
        if n > link.capacity() || link.procedure.is_some_and(|p| p > 1) {
            return Err(CONFIG);
        }
        let bytes = scratch
            .get_mut(..n)
            .ok_or(Error::Invalid(Invalid::Storage))?;
        command.encode(bytes).map_err(|_| CONFIG)?;
        let result = self.begin(
            h,
            uim::SendApdu,
            channel::Transfer {
                slot: link.slot,
                channel: link.channel,
                procedure: link.procedure,
                command: Octets(bytes),
            },
        );
        bytes.fill(0);
        result
    }

    /// Wait for the immediate UIM reply. A timeout leaves the operation
    /// pending. Resume this method with the same controller and transport.
    pub async fn finish_apdu<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notify: &mut impl FnMut(Event<'_>),
    ) -> Result<Delivery<'_>> {
        Delivery::parse(self.finish(p, h, uim::SendApdu, notify).await?)
    }

    /// Borrow a fully covered, descriptor-confirmed long response.
    pub fn long_apdu(&self) -> Result<Response<'_>> {
        let bytes = self.long_response()?.data.ok_or(MISMATCH)?;
        Response::parse(bytes.0).map_err(|_| MISMATCH)
    }
}

#[cfg(kani)]
mod proofs {
    #[kani::proof]
    fn apdu_capacity() {
        let address = super::Apdu {
            slot: 1,
            channel: kani::any(),
            procedure: kani::any(),
        };
        let n = address.capacity();
        let mut envelope = 4 + 5;
        if address.channel.is_some() {
            envelope += 4;
        }
        if address.procedure.is_some() {
            envelope += 4;
        }
        assert!(n <= usize::from(u16::MAX));
        assert_eq!(n + envelope, usize::from(u16::MAX));
    }
}
