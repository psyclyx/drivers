//! Queues of short messages from one machine to another. linux: gh_msgq.c.
use crate::{Code, Error, Fault, Hypervisor, Invalid, Result, hyp};
use gunyah_rm::rpc::MESSAGE;

// `None` leaves a limit off.
fn limits(threshold: Option<u32>, delay: Option<u32>) -> (u64, u64) {
    let v = |v: Option<u32>| v.map_or(u64::MAX, u64::from);
    (v(threshold), v(delay))
}
/// The sending side.
#[derive(Debug)]
pub struct Sender<H> {
    hyp: H,
    capability: u64,
}
impl<H: Hypervisor> Sender<H> {
    /// A queue with the number from the resource manager or device tree.
    pub const fn new(hyp: H, capability: u64) -> Self {
        Self { hyp, capability }
    }
    /// Queue a message. `push` interrupts the receiver without a delay.
    /// Returns false when the queue is full. An interrupt then tells that
    /// there is room again.
    pub fn send(&self, message: &[u8], push: bool) -> Result<bool> {
        if message.is_empty() || message.len() > MESSAGE {
            return Err(Invalid::Message(message.len()).into());
        }
        let flags = u64::from(push);
        let [x0, _] = self
            .hyp
            .send(hyp::QUEUE_SEND, self.capability, message, flags);
        match hyp::check(x0) {
            Err(Error::Device(Fault::Hypervisor(Code::Full))) => Ok(false),
            r => r.map(|()| true),
        }
    }
    /// Drop all messages.
    pub fn flush(&self) -> Result<()> {
        let args = [self.capability, 0, 0, 0];
        hyp::check(self.hyp.call(hyp::QUEUE_FLUSH, args)[0])
    }
    /// Interrupt when `threshold` messages or fewer are left, or after
    /// `delay` as the hypervisor counts it.
    pub fn configure(&self, threshold: Option<u32>, delay: Option<u32>) -> Result<()> {
        let (t, d) = limits(threshold, delay);
        let args = [self.capability, t, d, u64::MAX];
        hyp::check(self.hyp.call(hyp::QUEUE_CONFIGURE_SEND, args)[0])
    }
}
/// The receiving side.
#[derive(Debug)]
pub struct Receiver<H> {
    hyp: H,
    capability: u64,
}
impl<H: Hypervisor> Receiver<H> {
    /// A queue with the number from the resource manager or device tree.
    pub const fn new(hyp: H, capability: u64) -> Self {
        Self { hyp, capability }
    }
    /// Take a message. Returns its length, or `None` when there is none.
    pub fn receive(&self, message: &mut [u8; MESSAGE]) -> Result<Option<usize>> {
        let [x0, x1, _] = self
            .hyp
            .receive(hyp::QUEUE_RECEIVE, self.capability, message);
        match hyp::check(x0) {
            Err(Error::Device(Fault::Hypervisor(Code::Empty))) => Ok(None),
            Err(e) => Err(e),
            Ok(()) => match usize::try_from(x1) {
                Ok(n) if n <= MESSAGE => Ok(Some(n)),
                _ => Err(Fault::Hypervisor(Code::Size).into()),
            },
        }
    }
    /// Interrupt when `threshold` messages are there, or after `delay` as
    /// the hypervisor counts it.
    pub fn configure(&self, threshold: Option<u32>, delay: Option<u32>) -> Result<()> {
        let (t, d) = limits(threshold, delay);
        let args = [self.capability, t, d, u64::MAX];
        hyp::check(self.hyp.call(hyp::QUEUE_CONFIGURE_RECEIVE, args)[0])
    }
}
