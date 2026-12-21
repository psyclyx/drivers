//! Serialized GSA mailbox transactions, wake references and bounce DMA.
mod kdn;
use crate::{
    Error, Fault, Image, Invalid, Result,
    error::mailbox,
    wire::{self, ACQUIRE, DATAGRAM, GSC_RESET, HEADER, MAX_DATA, NOS, RELEASE},
};
use gs_mailbox::{Config as Geometry, Mailbox};
use hw::{
    Bound, Diag, DmaBuffer, Fence, Hal, Mmio,
    lifecycle::enter,
    time::{ms, us},
};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Mapped and inspected.
    Attached,
    /// Ready for an independent command.
    Ready,
    /// A posted command owns the buffer.
    Pending,
    /// Interrupts masked and no wake reference.
    Stopped,
    /// Invalid completion, reset before reuse.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Ready => Running,
        Pending => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Response timeout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Response arrival including firmware authentication.
    pub reply: Bound,
}

impl Config {
    /// Linux command timeout with a bounded polling interval.
    pub const LINUX: Self = Self {
        reply: Bound::new(ms(2000), us(100)),
    };
}
/// NOS application response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reply {
    /// Application return code.
    pub status: u32,
    /// Returned bytes.
    pub length: usize,
}

/// Direction and caller-owned TPM datagram.
pub enum Datagram<'a> {
    /// Read a response from the controller.
    Read(&'a mut [u8]),
    /// Send bytes to the controller.
    Write(&'a [u8]),
}
/// One nonsecure command mailbox.
pub struct Controller<M, B> {
    port: Mailbox<M>,
    cfg: Config,
    buffer: B,
    held: bool,
    state: State,
    cmd: u32,
    sensitive: usize,
}
impl<M: Mmio, B: DmaBuffer> Controller<M, B> {
    /// Attach to a GSA mailbox and a dedicated DMA mapping. Image loads
    /// require at least 4096 bytes and a page-aligned start.
    pub fn new(m: M, buffer: B, cfg: Config) -> Result<Self> {
        if buffer.is_empty()
            || buffer.len() > u32::MAX as usize
            || buffer
                .bus_addr()
                .0
                .checked_add(buffer.len() as u64)
                .is_none()
            || cfg.reply.poll.is_zero()
        {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        let port = Mailbox::new(m, Geometry::GSA).map_err(mailbox)?;
        Ok(Self {
            port,
            cfg,
            buffer,
            state: State::Attached,
            held: false,
            cmd: 0,
            sensitive: 0,
        })
    }
    /// Last observed state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Wake reference owned by this instance.
    pub const fn acquired(&self) -> bool {
        self.held
    }
    /// Mask completion delivery for polling. Never steal an outstanding command.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        if self.port.outgoing().map_err(mailbox)? != 0
            || self.port.pending().map_err(mailbox)? & 1 != 0
        {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let mask = self.port.enabled().map_err(mailbox)?;
        self.port.enable(mask & !1).map_err(mailbox)?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Require a known hardware reset before forgetting outstanding commands
    /// or a wake reference. The platform also reestablishes its DMA domain.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.held = false;
        self.wipe_kdn();
        self.cmd = 0;
        enter(h, &mut self.state, State::Attached);
    }
    fn ready(&self, require_wake: bool) -> Result<()> {
        if self.state != State::Ready || require_wake && !self.held {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }
    fn issue(&mut self, h: &(impl Hal + ?Sized), cmd: u32, args: &[u32]) -> Result<()> {
        let msg = wire::request(cmd, args)?;
        if self.port.pending().map_err(mailbox)? & 1 != 0
            || !self.port.post(h, 1, &msg).map_err(mailbox)?
        {
            return Err(Error::Invalid(Invalid::Busy));
        }
        self.cmd = cmd;
        enter(h, &mut self.state, State::Pending);
        Ok(())
    }
    async fn complete(&mut self, h: &(impl Hal + ?Sized)) -> Result<[u32; 3]> {
        let event = self
            .port
            .receive(h, 1, self.cfg.reply)
            .await
            .map_err(mailbox)?;
        let data = match wire::reply(self.cmd, event.data()) {
            Ok(data) if wire::shape(self.cmd, data) => data,
            Err(e @ Error::Device(Fault::Remote(_))) => {
                enter(h, &mut self.state, State::Ready);
                return Err(e);
            }
            _ => {
                enter(h, &mut self.state, State::Failed);
                return Err(Error::Device(Fault::Reply));
            }
        };
        let mut response = [0; 3];
        response[..data.len()].copy_from_slice(data);
        if self.cmd == ACQUIRE {
            self.held = true;
        }
        if self.cmd == RELEASE {
            self.held = false;
        }
        enter(h, &mut self.state, State::Ready);
        Ok(response)
    }
    /// Consume a late reply. A timed-out wake command also updates the
    /// reference state on successful recovery.
    pub async fn recover(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.state != State::Pending {
            return Err(Error::Invalid(Invalid::State));
        }
        let reply = self.complete(h).await;
        if self.state == State::Ready {
            self.wipe_kdn();
        }
        reply.map(|_| ())
    }
    /// Hold GSA awake. Enable the platform S2MPU runtime domain next.
    pub async fn acquire(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.ready(false)?;
        if self.held {
            return Err(Error::Invalid(Invalid::State));
        }
        self.issue(h, ACQUIRE, &[])?;
        self.complete(h).await?;
        Ok(())
    }
    /// Drop the GSA wake reference after quiescing DMA.
    pub async fn release(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.ready(true)?;
        self.issue(h, RELEASE, &[])?;
        self.complete(h).await?;
        Ok(())
    }
    /// Read GSA's debug status. This register-only command needs no DMA
    /// wake lease. A cancelled exchange must be drained with [Self::recover].
    pub async fn sjtag_status(&mut self, h: &(impl Hal + ?Sized)) -> Result<gsa::sjtag::Report> {
        self.ready(false)?;
        self.issue(h, wire::SJTAG_STATUS, &[])?;
        let words = self.complete(h).await?;
        gsa::sjtag::Report::from_gsa(words).map_err(|raw| Error::Device(Fault::Sjtag(raw)))
    }
    fn stage(&mut self, input: &[u8], capacity: usize) -> Result<()> {
        let n = capacity.max(input.len());
        if n > self.buffer.len() {
            return Err(Error::Invalid(Invalid::Length));
        }
        self.buffer.write_bytes(0, input);
        if n > input.len() {
            self.buffer.zero(input.len(), n - input.len());
        }
        self.buffer.sync_for_device(0, n);
        Ok(())
    }
    fn read(&self, h: &(impl Hal + ?Sized), data: &mut [u8]) {
        h.fence(Fence::DmaRead);
        self.buffer.sync_for_cpu(0, data.len());
        self.buffer.read_bytes(0, data);
    }
    /// Submit signed metadata to GSA. The caller stages and synchronizes
    /// the matching body at its physical address before calling. Keep it
    /// mapped through completion or recovery.
    pub async fn load(
        &mut self,
        h: &(impl Hal + ?Sized),
        image: Image,
        header: &[u8; HEADER],
        body_phys: u64,
    ) -> Result<()> {
        self.ready(true)?;
        let addr = self.buffer.bus_addr();
        if !addr.is_aligned(HEADER as u64) {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        self.stage(header, 0)?;
        self.issue(h, image as u32, &wire::image(addr.0, body_phys))?;
        self.complete(h).await?;
        Ok(())
    }
    /// Reset the security chip. The board controls its external interrupt line.
    pub async fn reset_gsc(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.ready(false)?;
        self.issue(h, GSC_RESET, &[])?;
        self.complete(h).await?;
        Ok(())
    }
    /// Transfer one TPM datagram. Command bit 31 selects a read.
    pub async fn datagram(
        &mut self,
        h: &(impl Hal + ?Sized),
        command: u32,
        data: Datagram<'_>,
    ) -> Result<()> {
        self.ready(true)?;
        let read = command >> 31 != 0;
        let (input, n) = match &data {
            Datagram::Read(out) if read => (&[][..], out.len()),
            Datagram::Write(bytes) if !read => (*bytes, bytes.len()),
            _ => return Err(Error::Invalid(Invalid::Direction)),
        };
        if n > MAX_DATA {
            return Err(Error::Invalid(Invalid::Length));
        }
        self.stage(input, n)?;
        let [lo, hi] = wire::address(self.buffer.bus_addr().0);
        self.issue(h, DATAGRAM, &[command, n as u32, lo, hi])?;
        self.complete(h).await?;
        if let Datagram::Read(out) = data {
            self.read(h, out);
        }
        Ok(())
    }
    /// Make one NOS call with a shared in/out DMA page. Check the returned
    /// count before exposing any data to the caller.
    pub async fn call(
        &mut self,
        h: &(impl Hal + ?Sized),
        app: u32,
        params: u32,
        input: &[u8],
        out: &mut [u8],
    ) -> Result<Reply> {
        self.ready(true)?;
        self.stage(input, out.len())?;
        let [lo, hi] = wire::address(self.buffer.bus_addr().0);
        self.issue(
            h,
            NOS,
            &[
                app,
                params,
                lo,
                hi,
                input.len() as u32,
                lo,
                hi,
                out.len() as u32,
            ],
        )?;
        let [status, n, _] = self.complete(h).await?;
        let length = n as usize;
        if length > out.len() {
            enter(h, &mut self.state, State::Failed);
            return Err(Error::Device(Fault::Reply));
        }
        self.read(h, &mut out[..length]);
        Ok(Reply { status, length })
    }
    /// Ensure no transfer is outstanding and the wake reference is clear.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.ready(false)?;
        if self.held {
            return Err(Error::Invalid(Invalid::State));
        }
        if self.port.outgoing().map_err(mailbox)? != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}

impl<M: Mmio, B: DmaBuffer> gsa::Loader for Controller<M, B> {
    type Error = Error;
    async fn load<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        image: Image,
        header: &[u8; HEADER],
        body: u64,
    ) -> Result<()> {
        self.load(h, image, header, body).await
    }
    #[inline]
    fn loading(&self, image: Image) -> bool {
        self.state == State::Pending && self.cmd == image as u32
    }
    async fn finish_load<H: Hal + ?Sized>(&mut self, h: &H, image: Image) -> Result<()> {
        if !self.loading(image) {
            return Err(Invalid::State.into());
        }
        self.recover(h).await
    }
}
