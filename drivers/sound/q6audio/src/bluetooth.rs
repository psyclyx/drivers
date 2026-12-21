//! DSP offload of compressed audio over SlimBus.
//!
//! linux: q6afe.c __afe_port_start, q6afe_load_avcs_modules,
//! q6afe_send_enc_config, q6afe_send_dec_config and afe_close.
//!
//! The caller establishes the physical channels on the same slots used by
//! [Program], and owns the negotiated codec settings. Keep the channel,
//! port and feedback key exclusive until [Bluetooth::close] succeeds or
//! the ADSP has been reset.
use crate::{
    Client, Controller, DeviceState, FrontEnd, Result,
    error::{BUSY, PEER, STATE, request},
};
use hw::{Diag, Sleep};
use ipc::Packet;
use q6::{
    afe::offload::Program,
    avcs::modules::{self, Loaded},
};

/// One compressed playback, capture or feedback endpoint. An acknowledged
/// transport pins the controller across partial setups. A running endpoint
/// also holds its own [FrontEnd] lease.
#[must_use]
pub struct Bluetooth<'a> {
    program: &'a Program<'a>,
    endpoint: FrontEnd,
    generation: u64,
    modules: Option<Loaded>,
    next: usize,
    closing: bool,
}
impl<'a> Bluetooth<'a> {
    /// Bind the validated bus timing and negotiated codec parameters.
    pub const fn new(program: &'a Program<'a>) -> Self {
        Self {
            program,
            endpoint: FrontEnd::new(program.transport().port),
            generation: 0,
            modules: None,
            next: 0,
            closing: false,
        }
    }
    /// Physical AFE endpoint. Remains configured until start or close.
    pub const fn endpoint(&self) -> &FrontEnd {
        &self.endpoint
    }
    /// Number of accepted codec parameters.
    pub const fn progress(&self) -> usize {
        self.next
    }
    /// Pending module handles in the order of the AVCS request.
    /// Empty for a legacy DSP with preloaded modules.
    pub fn handles(&self) -> &[u64] {
        self.modules.as_ref().map_or(&[], Loaded::handles)
    }
    /// A close sequence has started. Retry close before attempting a new start.
    pub const fn closing(&self) -> bool {
        self.closing
    }

    /// Validate each parameter before publishing the interface timing.
    /// For core API v5 or newer, wait for dynamic module readiness, then
    /// acquire handles for the requested set. Resume a rejected step by
    /// calling this again. After a published command loses its reply,
    /// follow [Controller::after_reset] with [Self::after_reset].
    pub async fn start<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        c.checked(h)?;
        if self.generation != 0 {
            c.belongs(self.generation)?;
        }
        if self.closing || self.endpoint.state() == DeviceState::Running {
            return Err(BUSY);
        }
        let dynamic = c.channel().firmware().core >= modules::API;
        let load = self.program.load();
        if self.generation == 0 {
            c.available()?;
            if dynamic {
                c.validate(&load)?;
            }
            for control in self.program.controls() {
                c.validate(&control)?;
            }
            self.endpoint
                .configure(h, c, self.program.transport())
                .await?;
            self.generation = c.claim();
        }
        if dynamic && self.modules.is_none() {
            c.await_state(h, Some(modules::READY)).await?;
            let accepted = load.response(c.command(h, &load).await?);
            self.modules = Some(c.resource(h, accepted)?);
        }
        for control in self.program.controls().skip(self.next) {
            c.command(h, &control).await?;
            self.next += 1;
        }
        self.endpoint.start(h, c).await
    }
    /// Apply a live mono or stereo mode on a supporting encoder.
    pub async fn channel_mode<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        mode: u32,
    ) -> Result<()> {
        c.checked(h)?;
        if self.closing || self.endpoint.state() != DeviceState::Running {
            return Err(STATE);
        }
        c.belongs(self.generation)?;
        let control = self.program.channel_mode(mode).map_err(request)?;
        c.command(h, &control).await?;
        Ok(())
    }
    /// Stop the AFE before unloading modules. Also releases partial
    /// setups. Retry rejected steps with handles and ownership intact.
    pub async fn close<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        c.checked(h)?;
        if self.generation == 0 {
            return Err(STATE);
        }
        c.belongs(self.generation)?;
        self.closing = true;
        if self.endpoint.state() == DeviceState::Running {
            self.endpoint.stop(h, c).await?;
        }
        if let Some(loaded) = &self.modules {
            c.command(h, &loaded.unload()).await?;
        }
        c.release()?;
        self.discard(h);
        Ok(())
    }
    fn discard<H: Diag + ?Sized>(&mut self, h: &H) {
        self.endpoint.discard(h);
        *self = Self::new(self.program);
    }
    /// Invalidate stale handles only after a confirmed subsystem reset.
    pub fn after_reset<H: Diag + ?Sized>(&mut self, h: &H, c: &Controller<'_>) -> Result<()> {
        if self.generation == c.generation() {
            return Err(PEER);
        }
        self.discard(h);
        Ok(())
    }
}
