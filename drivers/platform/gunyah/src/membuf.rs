//! Give memory to machines that ask for it. linux:
//! drivers/soc/qcom/mem_buf/mem-buf-msgq.c and mem-buf-dev-gh.c.
//!
//! For each [`Request::Allocate`] the caller finds memory, gives it away
//! with [`crate::Rm::give`] and answers with the handle. After
//! [`Request::Relinquish`] it takes the memory back with
//! [`crate::Rm::reclaim`].
use crate::{Fault, Hypervisor, Invalid, Receiver, Result, Sender, Wait};
use gunyah_rm::{
    Writer,
    membuf::{self, Request},
    rpc::MESSAGE,
};
use hw::{Bound, Diag, Sleep, wait};

/// The supplier's end of the queues to one machine.
#[derive(Debug)]
pub struct Membuf<H> {
    tx: Sender<H>,
    rx: Receiver<H>,
    room: Bound,
    message: [u8; MESSAGE],
}
impl<H: Hypervisor> Membuf<H> {
    /// `room` limits how long an answer waits for the other machine to
    /// empty its queue. Linux waits without a limit.
    pub fn new(tx: Sender<H>, rx: Receiver<H>, room: Bound) -> Result<Self> {
        if !room.is_paced() {
            return Err(Invalid::Timing.into());
        }
        Ok(Self {
            tx,
            rx,
            room,
            message: [0; MESSAGE],
        })
    }
    /// Take the next request. Call it after the receive interrupt until it
    /// returns `None`. After [`Fault::Request`] the next one can follow.
    pub fn receive(&mut self) -> Result<Option<Request<'_>>> {
        let Some(n) = self.rx.receive(&mut self.message)? else {
            return Ok(None);
        };
        match Request::parse(&self.message[..n]) {
            Some(r) => Ok(Some(r)),
            None => Err(Fault::Request.into()),
        }
    }
    /// Answer an allocation with the handle of the memory and a number for
    /// the object, or with a negative Linux error number.
    pub async fn allocated<S: Sleep + Diag>(
        &self,
        hal: &S,
        transaction: u32,
        result: core::result::Result<(u32, u32), i32>,
    ) -> Result<()> {
        let mut b = [0; 24];
        let mut w = Writer::new(&mut b);
        membuf::allocated(&mut w, transaction, result);
        self.answer(hal, &b).await
    }
    /// Confirm that memory came back.
    pub async fn relinquished<S: Sleep + Diag>(&self, hal: &S, transaction: u32) -> Result<()> {
        let mut b = [0; 20];
        membuf::relinquished(&mut Writer::new(&mut b), transaction);
        self.answer(hal, &b).await
    }
    async fn answer<S: Sleep + Diag>(&self, hal: &S, b: &[u8]) -> Result<()> {
        let look = || {
            self.tx
                .send(b, true)
                .map(|sent| sent.then_some(()))
                .transpose()
        };
        wait::until(hal, Wait::Room, self.room, look).await?
    }
}
