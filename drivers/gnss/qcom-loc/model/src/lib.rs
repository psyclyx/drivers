//! Synthetic QMI LOC v2 firmware with independently scheduled replies.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod engine;
pub use engine::Engine;
use hw::Kind;
use ipc::Packet;
pub use ipc_model::radio::Mode;
use ipc_model::radio::Peer;
use qmi::loc::{self, fix};
use qmi::{ServiceResult, radio::Notice};
/// Scheduling of one deferred completion.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Order {
    /// Deliver the acknowledgement first.
    #[default]
    Normal,
    /// Deliver the event first.
    Early,
    /// Hold the event for [`Model::release`].
    Hold,
    /// Drop the final service indication.
    Drop,
}
/// Simulated LOC endpoint with independently injectable indications.
pub struct Model {
    /// Packet queue and service state.
    pub peer: Peer<Engine>,
    /// One-shot completion scheduling.
    pub order: Order,
    held: Option<Vec<u8>>,
}
impl Default for Model {
    fn default() -> Self {
        Self {
            peer: Peer::new(Engine::default(), 4096),
            order: Order::Normal,
            held: None,
        }
    }
}
impl Model {
    /// Deliver one stored completion.
    pub fn release(&mut self) {
        self.peer
            .incoming
            .push_back(self.held.take().expect("no held completion"));
    }
    fn stage(&mut self) {
        if let Some(done) = self.peer.service.done.take() {
            match core::mem::take(&mut self.order) {
                Order::Normal => self.peer.incoming.push_back(done),
                Order::Early => self.peer.incoming.push_front(done),
                Order::Hold => self.held = Some(done),
                Order::Drop => (),
            }
        }
    }
    /// Process a packet from a simulated lower transport.
    pub fn process(&mut self, bytes: &[u8]) -> ServiceResult<()> {
        self.peer.process(bytes)?;
        self.stage();
        Ok(())
    }
    /// Inject an indication, including unexpected or late packets.
    pub fn post<N: Notice>(&mut self, n: N, fields: N::Data<'_>) -> ServiceResult<()> {
        self.peer.post(n, fields)
    }
    /// Inject a position for the active session. Single-fix requests
    /// terminate on their first non-intermediate report.
    pub fn position(&mut self, mut fix: fix::Report<'_>) -> ServiceResult<()> {
        let (id, periodic) = self
            .peer
            .service
            .session
            .ok_or(qmi::ServiceError::Value(2))?;
        if self.peer.service.subscribed & loc::event::POSITION == 0 {
            return Err(qmi::ServiceError::Value(1));
        }
        fix.session = id;
        self.post(loc::Position, fix)?;
        if !periodic && fix.status != loc::IN_PROGRESS {
            self.peer.service.session = None;
        }
        Ok(())
    }
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        let sent = self.peer.try_send(bytes)?;
        if sent {
            self.stage();
        }
        Ok(sent)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.peer.try_recv(dst)
    }
}
