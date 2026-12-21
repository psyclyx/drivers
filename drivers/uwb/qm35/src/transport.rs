//! Serialized HSSPI exchanges.
//!
//! linux: hsspi.c hsspi_wait_ss_ready, spi_xfer, hsspi_pre_read,
//! hsspi_tx, hsspi_rx and hsspi_thread_fn.
use crate::{
    Controller, Error, Fault, Invalid, Layer, Link, Offer, Result, State, Wait, gpio_error,
    spi_error,
    wire::{Header, Host},
};
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    wait::{self, Paced},
};
use spi::Transfer;

/// Received upper-layer block.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Block<'a> {
    /// Layer identifier.
    pub id: u8,
    /// Data without the STC.
    pub bytes: &'a [u8],
}
impl core::fmt::Debug for Block<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Block")
            .field("id", &self.id)
            .field("len", &self.bytes.len())
            .finish_non_exhaustive()
    }
}
impl Block<'_> {
    /// Identify a known layer.
    pub const fn layer(self) -> Option<Layer> {
        Layer::from_id(self.id)
    }
}

enum Body<'a> {
    None,
    Send(&'a [u8]),
    Receive(&'a mut [u8]),
}
impl Body<'_> {
    async fn transfer<L: Link + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        client: spi::Client,
        request: Header,
    ) -> Result<Header> {
        let out = request.bytes();
        let mut input = [0; 4];
        let status = Transfer::Duplex(&out, &mut input);
        let result = match self {
            Self::None => l.transfer(h, client, &mut [status]).await,
            Self::Send(bytes) => {
                l.transfer(h, client, &mut [status, Transfer::Write(bytes)])
                    .await
            }
            Self::Receive(bytes) => {
                l.transfer(h, client, &mut [status, Transfer::Read(bytes, 0)])
                    .await
            }
        };
        result.map_err(spi_error)?;
        Ok(Header::parse(input))
    }
}
impl<P: Copy> Controller<P> {
    // C0 can briefly raise SS_READY in ROM while leaving deep sleep.
    // Verify both the edge generation and the current pin level. The
    // fallback mode relies on the host's minimum CS inactive delay.
    pub(crate) async fn wait_ready<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        l: &mut L,
        h: &H,
        what: Wait,
        bound: Bound,
        force: bool,
    ) -> Result<()> {
        let t = self.config.timeouts;
        if self.busy && self.epoch.is_none() {
            wait::delay(h, t.guard).await;
        }
        let pins = self.config.pins;
        let mut waking = false;
        let mut pace = Paced::start(h, what, bound);
        let result = async {
            loop {
                let ready = pins.ready.read(l).map_err(gpio_error)?;
                let awake = match pins.exton {
                    Some(p) if what == Wait::Ready => p.read(l).map_err(gpio_error)?,
                    _ => true,
                };
                if what == Wait::Ready
                    && !waking
                    && (force || !awake || (!ready && pins.exton.is_none()))
                {
                    pins.wake(l, true)?;
                    waking = true;
                }
                let fresh = self
                    .epoch
                    .is_none_or(|epoch| l.ready_epoch().is_some_and(|next| next != epoch));
                if awake && ready && fresh {
                    wait::delay(h, t.stable).await;
                    if pins.ready.read(l).map_err(gpio_error)? {
                        return pace.ready(Ok(()));
                    }
                }
                pace.not_yet(u8::from(ready) | (u8::from(awake) << 1) | (u8::from(fresh) << 2))
                    .await?;
            }
        }
        .await;
        if waking {
            pins.wake(l, false)?;
        }
        result
    }
    pub(crate) fn mark_busy(&mut self, l: &(impl Link<Pin = P> + ?Sized)) {
        self.epoch = l.ready_epoch();
        self.busy = true;
    }
    async fn transfer<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        request: Header,
        mut body: Body<'_>,
    ) -> Result<Header> {
        let mut retries = self.config.retries.ready;
        let mut wake = false;
        loop {
            let r = self
                .wait_ready(l, h, Wait::Ready, self.config.timeouts.ready, wake)
                .await;
            if matches!(r, Err(Error::Timeout { .. })) && retries != 0 {
                retries -= 1;
                continue;
            }
            r?;
            self.mark_busy(l);
            let status = body.transfer(l, h, self.config.spi, request).await?;
            if status.bytes() == [0; 4] && retries != 0 {
                // Firmware asleep. No accepted transaction. Never
                // replay a write after an ambiguous SPI failure.
                retries -= 1;
                wake = true;
                continue;
            }
            return Ok(status);
        }
    }
    async fn exchange<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        request: Header,
        body: Body<'_>,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Busy);
        let result = async {
            let status = self.transfer(l, h, request, body).await?;
            self.offer = status.check(request)?;
            self.output = status.waiting();
            Ok(())
        }
        .await;
        let next = match result {
            Ok(()) => {
                // An announcement is only the first half of a read.
                // Preserve the error budget until the block is consumed.
                if request != Header::PREPARE || self.offer.is_none() {
                    self.failures = 0;
                    self.resets = 0;
                }
                State::Running
            }
            Err(Error::Timeout { .. } | Error::Device(Fault::Header(_)))
                if self.failures < self.config.retries.errors =>
            {
                self.failures += 1;
                // A read with an invalid response may have consumed
                // its block. Probe for the next offer before reuse.
                if Host(request.flags).contains(Host::READ)
                    && matches!(result, Err(Error::Device(_)))
                {
                    self.offer = None;
                }
                State::Running
            }
            Err(_) => State::Failed,
        };
        enter(h, &mut self.state, next);
        result
    }
    /// Check SS_IRQ and the latched ODW state without sending an STC.
    pub fn available<L: Link<Pin = P> + ?Sized>(&self, l: &L) -> Result<bool> {
        self.running()?;
        if self.draining() {
            return Ok(true);
        }
        self.config.pins.output.read(l).map_err(gpio_error)
    }
    /// Write one block. If SS_IRQ was asserted a pre-read is combined
    /// with the write. Consume the resulting offer before sending again.
    pub async fn send<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        layer: Layer,
        bytes: &[u8],
    ) -> Result<()> {
        self.write(l, h, layer, bytes, true).await
    }
    pub(crate) async fn write<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        layer: Layer,
        bytes: &[u8],
        prepare: bool,
    ) -> Result<()> {
        self.running()?;
        if self.offer.is_some() {
            return Err(Invalid::Pending.into());
        }
        let request = Header::write(layer, bytes.len(), false)?;
        let request = if prepare && self.available(l)? {
            Header {
                flags: request.flags | Host::PREPARE.0,
                ..request
            }
        } else {
            request
        };
        self.exchange(l, h, request, Body::Send(bytes)).await
    }
    /// Pre-read an announcement if output is pending. A previous
    /// unconsumed announcement is returned unchanged.
    pub async fn prepare<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
    ) -> Result<Option<Offer>> {
        self.running()?;
        if self.offer.is_none() && self.available(l)? {
            self.exchange(l, h, Header::PREPARE, Body::None).await?;
        }
        Ok(self.offer)
    }
    /// Consume the announced block. A short destination retains the offer.
    pub async fn read<'a, L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        dst: &'a mut [u8],
    ) -> Result<Block<'a>> {
        self.running()?;
        let offer = self.offer.ok_or(Invalid::State)?;
        let bytes = dst
            .get_mut(..usize::from(offer.len))
            .ok_or(Invalid::Buffer)?;
        self.exchange(l, h, offer.read(), Body::Receive(bytes))
            .await?;
        Ok(Block {
            id: offer.id,
            bytes,
        })
    }
    /// Drop an announcement with a header-only RD transfer. This is
    /// the Linux no-buffer path for a missing upper-layer consumer.
    pub async fn discard<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
    ) -> Result<Offer> {
        self.running()?;
        let offer = self.offer.ok_or(Invalid::State)?;
        self.exchange(l, h, offer.read(), Body::None).await?;
        Ok(offer)
    }
    /// Poll at most one complete application block.
    pub async fn poll<'a, L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        dst: &'a mut [u8],
    ) -> Result<Option<Block<'a>>> {
        match self.prepare(l, h).await? {
            None => Ok(None),
            Some(_) => self.read(l, h, dst).await.map(Some),
        }
    }
}
