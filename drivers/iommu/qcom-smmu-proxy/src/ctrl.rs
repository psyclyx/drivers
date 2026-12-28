//! One request at a time. linux: smmu_proxy_send_msg.
use crate::{
    Access, Bank, Direction, Error, Fault, Mapping, Request, Result, Wait,
    error::transport,
    wire::{ERROR, MESSAGE, REQUEST, Response},
};
use hw::{
    Bound, Diag, Sleep,
    time::{ms, us},
    wait::Paced,
};
use ipc::Packet;
/// Bounded waits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Room in the queue.
    pub send: Bound,
    /// The answer. The other machine zeroes the memory before it answers
    /// an unmap request.
    pub response: Bound,
}
impl Timeouts {
    /// Linux waits for the first answer without a bound.
    pub const LINUX: Self = Self {
        send: Bound::new(ms(300), ms(1)),
        response: Bound::new(ms(5000), us(100)),
    };
}
/// This machine's end of the queue.
#[must_use]
pub struct Proxy {
    timeouts: Timeouts,
    /// Type of the response that is still to come.
    owed: Option<u32>,
}
impl Proxy {
    /// Bind the timeouts.
    pub const fn new(timeouts: Timeouts) -> Self {
        Self {
            timeouts,
            owed: None,
        }
    }
    /// A response to an earlier request is still to come. After a map
    /// request the memory may be in use.
    pub const fn owed(&self) -> bool {
        self.owed.is_some()
    }
    /// Take messages until the owed response is there, or none is left.
    fn drain(&mut self, p: &mut (impl Packet + ?Sized)) -> Result<Option<Response>> {
        let mut raw = [0; MESSAGE];
        while let Some(n) = p.try_recv(&mut raw).map_err(transport)? {
            let r = Response::parse(raw.get(..n).unwrap_or(&[]));
            match r {
                Ok(r) if self.owed == Some(r.id) || r.id == ERROR => {
                    self.owed = None;
                    return Ok(Some(r));
                }
                // An answer to nobody. Linux skips it as well.
                Ok(_) => {}
                Err(e) => {
                    self.owed = None;
                    return Err(e);
                }
            }
        }
        Ok(None)
    }
    /// Wait for the response of a request that was cancelled or timed out.
    /// Returns the mapping if it was a map request that worked. The caller
    /// has to unmap that memory. Nothing owed gives None at once.
    pub async fn settle(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Option<Mapping>> {
        if self.owed.is_none() {
            return Ok(None);
        }
        let mut wait = Paced::start(h, Wait::Response, self.timeouts.response);
        loop {
            if let Some(r) = self.drain(p)? {
                wait.ready(());
                return if r.status != 0 || r.id == ERROR {
                    Err(Fault::Refused(r.status).into())
                } else {
                    Ok(r.mapping)
                };
            }
            wait.not_yet_unread().await?;
        }
    }
    async fn exchange(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        request: Request<'_>,
    ) -> Result<Option<Mapping>> {
        let mut raw = [0; REQUEST];
        let n = request.write(&mut raw)?;
        if self.owed.is_some() {
            // Its outcome is for `settle`, not for this request.
            return Err(Error::Invalid(crate::Invalid::Owed));
        }
        let mut wait = Paced::start(h, Wait::Send, self.timeouts.send);
        while !p.try_send(&raw[..n]).map_err(transport)? {
            wait.not_yet_unread().await?;
        }
        wait.ready(());
        self.owed = Some(request.response());
        self.settle(p, h).await
    }
    /// Map a lent parcel for the devices behind `bank`.
    pub async fn map(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        handle: u32,
        bank: Bank,
        access: &[Access],
    ) -> Result<Mapping> {
        let r = Request::Map {
            handle,
            bank,
            access,
        };
        self.exchange(p, h, r).await?.ok_or(Fault::Wire.into())
    }
    /// Remove a parcel from every context bank. The other machine zeroes
    /// and releases it, and the caller can then reclaim it.
    pub async fn unmap(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        handle: u32,
    ) -> Result<()> {
        self.exchange(p, h, Request::Unmap { handle }).await?;
        Ok(())
    }
    /// Move the stream IDs of a context bank to the trusted machine or
    /// back. Repeating it changes nothing.
    pub async fn switch(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        bank: Bank,
        direction: Direction,
    ) -> Result<()> {
        self.exchange(p, h, Request::Switch { bank, direction })
            .await?;
        Ok(())
    }
}
