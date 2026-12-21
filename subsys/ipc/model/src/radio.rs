//! A typed QMI service behind finite packets. Only request headers
//! are recorded. The service decides what state to retain from a command.
use hw::Kind;
use ipc::Packet;
use qmi::{Header, Message, ServiceResult, Status, Transactions, radio::Notice};
use std::collections::VecDeque;

/// Supply one service. Return zero for a deferred response.
pub trait Service {
    /// Decode the command, update state and write the matching reply.
    fn respond(&mut self, request: Message<'_>, dst: &mut [u8]) -> ServiceResult<usize>;
}
/// One-shot override of the next accepted primary or side request.
#[derive(Clone, Copy, Debug, Default)]
pub enum Mode {
    /// Deliver the service response.
    #[default]
    Normal,
    /// Return an error without invoking the service.
    Reject(u16),
    /// Execute the operation and lose its response.
    Drop,
    /// Return a short datagram after execution.
    Truncate,
    /// Change the response transaction.
    Stale,
    /// Deliver the same reply twice.
    Duplicate,
}
/// A QMI endpoint. Unsolicited packets may be injected at any time.
pub struct Peer<S> {
    /// Service-specific state.
    pub service: S,
    /// Maximum response or indication length.
    pub mtu: usize,
    /// Request headers, in delivery order.
    pub history: Vec<Header>,
    /// Messages pending delivery.
    pub incoming: VecDeque<Vec<u8>>,
    /// Set the behavior of one request.
    pub next: Mode,
    /// Number of blocked sends before progress.
    pub busy: usize,
    /// Packet endpoint access count.
    pub accesses: u64,
    /// First failing access, one based.
    pub vanish_at: Option<u64>,
    /// Fail the next access.
    pub fault: Option<Kind>,
    tx: Transactions,
}
impl<S: Service> Peer<S> {
    /// Connect a service.
    pub fn new(service: S, mtu: usize) -> Self {
        Self {
            service,
            mtu,
            history: Vec::new(),
            incoming: VecDeque::new(),
            next: Mode::Normal,
            busy: 0,
            accesses: 0,
            vanish_at: None,
            fault: None,
            tx: Transactions::new(),
        }
    }
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.vanish_at.is_some_and(|n| self.accesses >= n) {
            return Err(Kind::Gone);
        }
        self.fault.take().map_or(Ok(()), Err)
    }
    /// Enqueue a typed indication with a fresh indication number.
    pub fn post<N: Notice>(&mut self, n: N, fields: N::Data<'_>) -> ServiceResult<()> {
        let tx = self.tx.indication(N::ID);
        let mut b = vec![0; self.mtu];
        let len = n.write(&mut b, tx.transaction, fields)?;
        b.truncate(len);
        self.incoming.push_back(b);
        Ok(())
    }
    /// Process a datagram delivered by a simulated lower transport.
    pub fn process(&mut self, bytes: &[u8]) -> ServiceResult<()> {
        let message = Message::parse(bytes)?;
        let mut b = vec![0; self.mtu];
        self.history.push(message.header);
        let mode = core::mem::take(&mut self.next);
        let len = if let Mode::Reject(code) = mode {
            qmi::respond(&mut b, message.header, Status::failure(code))?
        } else {
            self.service.respond(message, &mut b)?
        };
        if matches!(mode, Mode::Drop) || len == 0 {
            return Ok(());
        }
        b.truncate(len);
        match mode {
            Mode::Truncate => {
                b.pop();
            }
            Mode::Stale => {
                if let Some(byte) = b.get_mut(1) {
                    *byte ^= 0x80;
                }
            }
            Mode::Duplicate => self.incoming.push_back(b.clone()),
            _ => (),
        }
        self.incoming.push_back(b);
        Ok(())
    }
}
impl<S: Service> Packet for Peer<S> {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.access()?;
        if self.busy > 0 {
            self.busy -= 1;
            return Ok(false);
        }
        self.process(bytes).map_err(|_| Kind::Device)?;
        Ok(true)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.access()?;
        let Some(bytes) = self.incoming.front() else {
            return Ok(None);
        };
        let n = bytes.len();
        dst.get_mut(..n)
            .ok_or(Kind::Invalid)?
            .copy_from_slice(bytes);
        self.incoming.pop_front();
        Ok(Some(n))
    }
}
