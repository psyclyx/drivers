//! Validate request shape and order protocol steps without allocating.
use crate::{Error, Frame, Mac, Message, Nonce};

/// Device protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Medium {
    /// JEDEC eMMC partition 3.
    Emmc,
    /// JEDEC UFS RPMB well-known LU. Region ID occupies CDB byte two.
    Ufs(u8),
}
impl Medium {
    pub(crate) const fn read_count(self, frames: u16) -> u16 {
        match self {
            Self::Emmc => 0,
            Self::Ufs(_) => frames,
        }
    }
}

/// Limits discovered from EXT_CSD or UFS descriptors. Lower the frame
/// limits as needed for a particular transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// Device protocol and UFS region.
    pub medium: Medium,
    /// Number of addressable 256-byte blocks.
    pub capacity: u32,
    /// Largest read in frames.
    pub read: u16,
    /// Largest reliable write in frames.
    pub write: u16,
}

impl Geometry {
    /// Linux `mmc_blk_rpmb_add`. RPMB_SIZE_MULT counts 128 KiB units.
    #[must_use]
    pub const fn emmc(mult: u8, enhanced: bool) -> Self {
        Self {
            medium: Medium::Emmc,
            capacity: (mult as u32) * 512,
            read: u16::MAX,
            write: if enhanced { 2 } else { 32 },
        }
    }
    /// Legacy UFS region with the geometry descriptor's maximum read/write size.
    #[must_use]
    pub const fn ufs(region: u8, capacity: u32, frames: u8) -> Self {
        Self {
            medium: Medium::Ufs(region),
            capacity,
            read: frames as u16,
            write: frames as u16,
        }
    }
    pub(crate) fn check(self, start: u16, count: u16, write: bool) -> Result<(), Error> {
        if matches!(self.medium, Medium::Ufs(4..)) || self.capacity == 0 {
            return Err(Error::Unsupported);
        }
        let limit = if write { self.write } else { self.read };
        if count == 0 || count > limit {
            return Err(Error::Length);
        }
        let end = u32::from(start) + u32::from(count);
        if end > self.capacity || end > (1 << 16) {
            return Err(Error::Address);
        }
        Ok(())
    }
}

/// One stage in a serialized exchange.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Send the caller's request frames.
    Request,
    /// Send one [`Frame::RESULT`] following an authenticated write.
    Result,
    /// Receive response frames.
    Response,
}

/// One transfer within the exchange.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Step {
    /// Determines direction and frame source.
    pub phase: Phase,
    /// Wire frame count.
    pub count: u16,
    /// eMMC CMD23 reliable-write bit.
    pub reliable: bool,
}

/// Decoded successful authenticated response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Receipt {
    /// Current write counter on counter replies and write acknowledgements.
    pub counter: Option<u32>,
    /// The device reports that the write counter has expired.
    pub expired: bool,
}

/// A checked request. Serialise its phases without interleaving another
/// request. A failed write may have reached the device. Never replay it
/// before establishing the device state with a fresh authenticated query.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    medium: Medium,
    response: Message,
    address: u16,
    nonce: Nonce,
    counter: u32,
    request_count: u16,
    response_count: u16,
}

impl Plan {
    /// Validate the full request and the caller's exact response length
    /// in frames. A write must be signed by the caller before submission.
    pub fn new(geometry: Geometry, request: &[Frame], responses: usize) -> Result<Self, Error> {
        let first = request.first().ok_or(Error::Length)?;
        let outgoing = u16::try_from(request.len()).map_err(|_| Error::Length)?;
        let incoming = u16::try_from(responses).map_err(|_| Error::Length)?;
        let message = first.message().ok_or(Error::Unsupported)?;
        let address = first.address();
        let counter = first.counter();
        let nonce = first.nonce();
        if first.result() != 0 {
            return Err(Error::Header);
        }
        let response = match message {
            Message::Counter => {
                if outgoing != 1 || incoming != 1 {
                    return Err(Error::Length);
                }
                if address != 0 || first.count() != 0 || counter != 0 {
                    return Err(Error::Header);
                }
                geometry.check(0, 1, false)?;
                Message::CounterReply
            }
            Message::Read => {
                if outgoing != 1 {
                    return Err(Error::Length);
                }
                geometry.check(address, incoming, false)?;
                if first.count() != geometry.medium.read_count(incoming) || counter != 0 {
                    return Err(Error::Header);
                }
                Message::ReadReply
            }
            Message::Write => {
                if incoming != 1 {
                    return Err(Error::Length);
                }
                geometry.check(address, outgoing, true)?;
                if counter == u32::MAX {
                    return Err(Error::Exhausted);
                }
                for frame in request {
                    if frame.message() != Some(Message::Write)
                        || frame.count() != outgoing
                        || frame.address() != address
                        || frame.counter() != counter
                        || frame.result() != 0
                    {
                        return Err(Error::Header);
                    }
                }
                Message::WriteReply
            }
            _ => return Err(Error::Unsupported),
        };
        Ok(Self {
            medium: geometry.medium,
            response,
            address,
            nonce,
            counter,
            request_count: outgoing,
            response_count: incoming,
        })
    }

    /// Maximum DMA staging length in bytes when reusing one buffer.
    #[must_use]
    pub fn scratch(self) -> usize {
        usize::from(self.request_count.max(self.response_count)) * crate::SIZE
    }

    /// Required transport order. Reads take two phases and writes take three.
    pub fn steps(self) -> impl Iterator<Item = Step> {
        let write = self.response == Message::WriteReply;
        let request = Step {
            phase: Phase::Request,
            count: self.request_count,
            reliable: write && self.medium == Medium::Emmc,
        };
        let result = Step {
            phase: Phase::Result,
            count: 1,
            reliable: false,
        };
        let response = Step {
            phase: Phase::Response,
            count: self.response_count,
            reliable: false,
        };
        [Some(request), write.then_some(result), Some(response)]
            .into_iter()
            .flatten()
    }

    /// Check the reply using a caller-supplied authentication provider.
    /// It must verify HMAC-SHA256 over every [`Frame::authenticated`]
    /// suffix in order and compare the supplied tag in constant time.
    /// The same response storage must remain immutable throughout.
    /// Error statuses may be unauthenticated and cannot prove device state.
    pub fn verify(
        self,
        frames: &[Frame],
        authenticate: impl FnOnce(&[Frame], &Mac) -> bool,
    ) -> Result<Receipt, Error> {
        if frames.len() != usize::from(self.response_count) {
            return Err(Error::Length);
        }
        let last = frames.last().ok_or(Error::Length)?;
        let status = last.result();
        if status & !0x80 != 0 {
            return Err(Error::Device(status));
        }
        if !authenticate(frames, &last.mac()) {
            return Err(Error::Authentication);
        }
        if last.message() != Some(self.response) || last.address() != self.address {
            return Err(Error::Header);
        }
        let counter = if self.response == Message::WriteReply {
            if self.counter.checked_add(1) != Some(last.counter()) {
                return Err(Error::Counter);
            }
            Some(last.counter())
        } else {
            if last.nonce() != self.nonce {
                return Err(Error::Nonce);
            }
            (self.response == Message::CounterReply).then(|| last.counter())
        };
        Ok(Receipt {
            counter,
            expired: status & 0x80 != 0,
        })
    }
}
