//! QM357xx B0, C0 and C2 boot ROM.
//!
//! linux: qmrom_spi.c, libqmrom/src/qmrom_common.c,
//! libqmrom/src/qm357xx_rom_{b0,c0}.c. Only signed firmware loading and
//! identification commands are available. The host owns authentication
//! of the chosen update artifact, the power budget and rollback policy.
use crate::{
    Controller, Error, Fault, Invalid, Link, Result, State, Unsupported, Wait, gpio_error,
    image::Image,
    spi_error, updater,
    wire::{Header, Target},
};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::{self, Paced},
};
use spi::{Client, Select, Transfer};

/// Boot protocol to probe.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protocol {
    /// Try the C-series handshake first. B0 may lack SS_READY.
    Auto,
    /// One-byte commands.
    B0,
    /// Four-byte commands with a READY edge before each transfer.
    C,
}
/// Supported ROM revision.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Revision {
    /// B0.
    B0 = 0xb0,
    /// C0.
    C0 = 0xc0,
    /// C2.
    C2 = 0xc2,
}
/// Read-only ROM identity. Keep identifiers private to the host.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Identity {
    /// Chip revision.
    pub revision: Revision,
    /// Device version.
    pub device: u16,
    /// SoC ID in host display order.
    pub soc: [u8; 32],
    /// ROM lifecycle state.
    pub lifecycle: u32,
    /// Unique identifier in host display order.
    pub uuid: [u8; 16],
}
impl Identity {
    fn parse(b0: bool, version: &[u8], info: &[u8]) -> Result<Self> {
        let width = if b0 { 1 } else { 4 };
        let v = version
            .get(width..width + 4)
            .ok_or(Fault::Rom(version.len() as u32))?;
        let revision = match (b0, v[0]) {
            (true, 0xb0) => Revision::B0,
            (false, 0xc0) => Revision::C0,
            (false, 0xc2) => Revision::C2,
            _ => return Err(Unsupported::Revision(v[0]).into()),
        };
        let device = u16::from_be_bytes([v[2], v[3]]);
        let data = info
            .get(width..width + 48 + width)
            .ok_or(Fault::Rom(info.len() as u32))?;
        let mut soc = [0; 32];
        soc.copy_from_slice(&data[..32]);
        soc.reverse();
        let lifecycle = if b0 {
            u32::from(data[32])
        } else {
            u32::from_le_bytes([data[32], data[33], data[34], data[35]])
        };
        let mut uuid = [0; 16];
        uuid.copy_from_slice(&data[32 + width..]);
        uuid.reverse();
        Ok(Self {
            revision,
            device,
            soc,
            lifecycle,
            uuid,
        })
    }
    fn load(self, image: Image<'_>) -> Result<u8> {
        // The lifecycle chooses the ROM's signed image loader. Reject
        // incompatible certificate metadata before the first write.
        let oem = match self.lifecycle {
            0 | 1 => false,
            5 => true,
            7 if self.revision != Revision::B0 => true,
            other => return Err(Unsupported::Lifecycle(other).into()),
        };
        match image.hbk() {
            0 if self.lifecycle == 0 => Ok(0),
            1 if oem => Ok(1),
            2 => Ok(u8::from(oem)),
            _ => Err(Invalid::Image.into()),
        }
    }
}

/// ROM and signed updater timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Reset assertion and CS strap intervals.
    pub strap: Duration,
    /// B0 status polling delay.
    pub b0: Duration,
    /// C-series SS_READY.
    pub ready: Bound,
    /// Command status polling.
    pub command: Bound,
    /// Delay after a rejected C-series chunk.
    pub retry: Duration,
    /// C-series confirmation interval after an image component.
    pub settle: Duration,
    /// Application boot indication.
    pub output: Bound,
    /// Updater chunk READY.
    pub chunk: Bound,
    /// Updater status READY.
    pub status: Bound,
    /// Reset-to-application delay for a completed update.
    pub reboot: Duration,
}
impl Timeouts {
    /// libqmrom and libfwupdater waits. The command limit additionally
    /// bounds the sequence of individual hardware polls.
    pub const LINUX: Self = Self {
        strap: ms(20),
        b0: ms(50),
        ready: Bound::new(ms(200), us(25)),
        command: Bound::new(ms(2200), us(100)),
        retry: ms(65),
        settle: ms(200),
        output: Bound::new(ms(450), us(100)),
        chunk: Bound::new(ms(100), us(25)),
        status: Bound::new(ms(10), us(25)),
        reboot: ms(250),
    };
}
/// Explicit negative acknowledgements are retryable. Ambiguous writes,
/// rejected certificates and entire firmware loads are never replayed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Extra status probes.
    pub polls: u8,
    /// Per ROM chunk.
    pub rom: u8,
    /// Across a ROM image.
    pub rom_total: u8,
    /// Per updater chunk.
    pub updater: u8,
    /// Across an updater package.
    pub updater_total: u8,
    /// Extra final status attempts.
    pub status: u8,
}
impl Retries {
    /// qm35s/Kbuild, qm35-spi.c and libfwupdater.
    pub const LINUX: Self = Self {
        polls: 10,
        rom: 10,
        rom_total: 50,
        updater: 3,
        updater_total: 60,
        status: 2,
    };
}
/// Update rates and protocol selection. All rates are ceilings and
/// additionally clamped by the caller's SPI client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Options {
    /// ROM protocol.
    pub protocol: Protocol,
    /// Boot clock. Auto uses the lower B0 ceiling on first contact.
    pub rom_hz: u32,
    /// Maximum updater clock.
    pub updater_hz: u32,
    /// Fallback for updater status recovery.
    pub recovery_hz: u32,
    /// Time bounds.
    pub timeouts: Timeouts,
    /// Retry budgets.
    pub retries: Retries,
}
impl Options {
    /// Use the vendor's boot loader and updater rate limits.
    pub const LINUX: Self = Self {
        protocol: Protocol::Auto,
        rom_hz: 5_000_000,
        updater_hz: 20_000_000,
        recovery_hz: 1_000_000,
        timeouts: Timeouts::LINUX,
        retries: Retries::LINUX,
    };
    fn validate(&self) -> Result<()> {
        let t = self.timeouts;
        if self.rom_hz == 0
            || self.updater_hz == 0
            || self.recovery_hz == 0
            || [t.ready, t.command, t.output, t.chunk, t.status]
                .iter()
                .any(|b| b.poll.is_zero())
        {
            return Err(Invalid::Timing.into());
        }
        Ok(())
    }
}
/// Successfully read ROM identity and optional second-stage result.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Report {
    /// Device selected by ROM probe.
    pub identity: Identity,
    /// Firmware package result for two-stage updates.
    pub updater: Option<updater::Status>,
}

struct Reply {
    data: [u8; 64],
    len: usize,
}
impl Reply {
    fn bytes(&self) -> &[u8] {
        &self.data[..self.len]
    }
    fn expect(&self, want: u8) -> Result<()> {
        if self.data[0] == want {
            Ok(())
        } else {
            Err(Fault::Rejected(self.data[0]).into())
        }
    }
}
enum Request<'a> {
    Poll,
    Prepare,
    Read(&'a mut [u8]),
    Write(u8, &'a [u8]),
}
impl Request<'_> {
    fn header(&self, width: usize) -> Header {
        match self {
            Self::Poll => Header {
                flags: 0,
                id: 0,
                len: 0,
            },
            Self::Prepare => Header {
                flags: 64,
                id: 1,
                len: 0,
            },
            Self::Read(dst) => Header {
                flags: 32,
                id: 1,
                len: dst.len() as u16,
            },
            Self::Write(_, data) => Header {
                flags: 128,
                id: 1,
                len: (data.len() + width) as u16,
            },
        }
    }
}
pub(crate) fn rate(client: Client, max: u32) -> Client {
    Client {
        max_hz: client.max_hz.min(max),
        ..client
    }
}
pub(crate) fn decode(raw: [u8; 4]) -> Result<Header> {
    if raw == [255; 4] {
        Err(Error::Gone)
    } else {
        Ok(Header::parse(raw))
    }
}
fn invalid(stc: Header) -> Error {
    Fault::Rom(u32::from_le_bytes(stc.bytes())).into()
}

struct Loader<'a, P> {
    c: &'a mut Controller<P>,
    options: &'a Options,
    b0: bool,
    left: u8,
}
impl<P: Copy> Loader<'_, P> {
    fn client(&self) -> Client {
        let n = if self.b0 || self.options.protocol == Protocol::Auto {
            3_000_000
        } else {
            5_000_000
        };
        rate(self.c.config.spi, self.options.rom_hz.min(n))
    }
    async fn strap<L: Link<Pin = P> + Select + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
    ) -> Result<()> {
        let client = self.client();
        let pins = self.c.config.pins;
        let interval = self.options.timeouts.strap;
        pins.wake(l, false)?;
        self.c.selected = true;
        l.set_cs(h, client, true).map_err(spi_error)?;
        let result: Result<()> = async {
            wait::delay(h, interval).await;
            pins.reset(l, true)?;
            wait::delay(h, interval).await;
            pins.reset(l, false)?;
            wait::delay(h, interval).await;
            Ok(())
        }
        .await;
        l.set_cs(h, client, false).map_err(spi_error)?;
        self.c.selected = false;
        result?;
        self.c.clear();
        wait::delay(h, interval).await;
        Ok(())
    }
    async fn transfer<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        op: Request<'_>,
    ) -> Result<Header> {
        if !self.b0 {
            self.c
                .wait_ready(l, h, Wait::Rom, self.options.timeouts.ready, false)
                .await?;
        } else if matches!(op, Request::Poll) {
            wait::delay(h, self.options.timeouts.b0).await;
        }
        let width = if self.b0 { 1 } else { 4 };
        let header = op.header(width).bytes();
        let mut raw = [0; 4];
        let io = Transfer::Duplex(&header, &mut raw);
        self.c.mark_busy(l);
        let client = self.client();
        let r = match op {
            Request::Poll | Request::Prepare => l.transfer(h, client, &mut [io]).await,
            Request::Read(dst) => {
                l.transfer(h, client, &mut [io, Transfer::Read(dst, 0)])
                    .await
            }
            Request::Write(cmd, bytes) => {
                let command = u32::from(cmd).to_le_bytes();
                l.transfer(
                    h,
                    client,
                    &mut [
                        io,
                        Transfer::Write(&command[..width]),
                        Transfer::Write(bytes),
                    ],
                )
                .await
            }
        };
        r.map_err(spi_error)?;
        decode(raw)
    }
    async fn fetch<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
    ) -> Result<Reply> {
        let status = self.transfer(l, h, Request::Prepare).await?;
        let n = usize::from(status.len);
        let mut reply = Reply {
            data: [0; 64],
            len: n,
        };
        if Target(status.flags).contains(Target::ERROR)
            || !status.waiting()
            || status.id > 1
            || n == 0
            || n > reply.data.len()
        {
            return Err(invalid(status));
        }
        let echo = self
            .transfer(l, h, Request::Read(&mut reply.data[..n]))
            .await?;
        if Target(echo.flags).contains(Target::ERROR)
            || !Target(echo.flags).contains(Target::ACTIVE)
            || echo.len != status.len
            || echo.id > 1
        {
            return Err(invalid(echo));
        }
        Ok(reply)
    }
    async fn poll<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        output: bool,
    ) -> Result<Header> {
        let mut pace = Paced::start(h, Wait::Rom, self.options.timeouts.command);
        let mut left = self.options.retries.polls;
        loop {
            let status = self.transfer(l, h, Request::Poll).await?;
            if Target(status.flags).contains(Target::ERROR)
                || if output {
                    status.waiting()
                } else {
                    matches!(status.flags, 0x20 | 0x22)
                }
            {
                return pace.ready(Ok(status));
            }
            if !output && status.waiting() {
                self.fetch(l, h).await?.expect(0)?;
            }
            if left == 0 {
                return Err(invalid(status));
            }
            left -= 1;
            pace.not_yet(status.flags).await?;
        }
    }
    async fn idle<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
    ) -> Result<()> {
        let status = self.poll(l, h, false).await?;
        if status.flags == if self.b0 { 0x20 } else { 0x22 } {
            Ok(())
        } else {
            Err(invalid(status))
        }
    }
    async fn command<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        cmd: u8,
    ) -> Result<Reply> {
        let sent = self.transfer(l, h, Request::Write(cmd, &[])).await?;
        if Target(sent.flags).contains(Target::ERROR) {
            return Err(invalid(sent));
        }
        let status = self.poll(l, h, true).await?;
        if !status.waiting() {
            return Err(invalid(status));
        }
        self.fetch(l, h).await
    }
    async fn probe<L: Link<Pin = P> + Select + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
    ) -> Result<Identity> {
        self.strap(l, h).await?;
        let initial = self.poll(l, h, false).await;
        if self.options.protocol == Protocol::Auto
            && matches!(
                initial,
                Ok(Header { flags: 0x20, .. })
                    | Err(Error::Timeout {
                        waiting_for: Wait::Rom,
                        ..
                    })
            )
        {
            self.b0 = true;
            self.strap(l, h).await?;
            self.idle(l, h).await?;
        } else {
            let status = initial?;
            if status.flags != if self.b0 { 0x20 } else { 0x22 } {
                return Err(invalid(status));
            }
        }
        let version = self.command(l, h, 2).await?;
        self.idle(l, h).await?;
        let info = self.command(l, h, 3).await?;
        Identity::parse(self.b0, version.bytes(), info.bytes())
    }
    async fn chunk<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        cmd: u8,
        data: &[u8],
        expect: Option<u8>,
    ) -> Result<()> {
        let mut retries = self.options.retries.rom;
        loop {
            let sent = self.transfer(l, h, Request::Write(cmd, data)).await?;
            if Target(sent.flags).contains(Target::ERROR) {
                return Err(invalid(sent));
            }
            let Some(want) = expect else { return Ok(()) };
            let status = self.poll(l, h, true).await?;
            if !Target(status.flags).contains(Target::ERROR) {
                return self.fetch(l, h).await?.expect(want);
            }
            if self.b0 || retries == 0 || self.left == 0 {
                return Err(invalid(status));
            }
            retries -= 1;
            self.left -= 1;
            wait::delay(h, self.options.timeouts.retry).await;
            self.idle(l, h).await?;
        }
    }
    async fn program<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        identity: Identity,
        image: Image<'_>,
    ) -> Result<()> {
        let start = identity.load(image)?;
        self.idle(l, h).await?;
        if identity.revision == Revision::C0 {
            // Select the ROM's indirect RRAM writer on C0 only.
            self.command(l, h, 6).await?.expect(0)?;
            self.idle(l, h).await?;
        }
        self.command(l, h, start).await?.expect(0x11)?;
        let (width, cert, fw) = if self.b0 {
            (1008, 0x10, 0x0f)
        } else {
            (2040, 0x13, 0x12)
        };
        let phases = [0x11, 0x12, 0x13, 6];
        for (i, part) in image.parts().into_iter().enumerate() {
            let cmd = if i == 3 { fw } else { cert };
            let mut chunks = part.chunks(width).peekable();
            while let Some(data) = chunks.next() {
                let expect = if chunks.peek().is_none() {
                    phases.get(i + 1).copied()
                } else {
                    Some(phases[i])
                };
                self.chunk(l, h, cmd, data, expect).await?;
            }
            if !self.b0 {
                wait::delay(h, self.options.timeouts.settle).await;
            }
        }
        if self.b0 {
            wait::delay(h, self.options.timeouts.b0).await;
        }
        Ok(())
    }
}
impl<P: Copy> Loader<'_, P> {
    // linux: qmrom_spi.c qmrom_check_fw_boot_state. ROM mirrors the
    // upper flag nibble. Application firmware clears the lower nibble.
    async fn application<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
    ) -> Result<()> {
        let line = self.c.config.pins.output;
        wait::until(
            h,
            Wait::Output,
            self.options.timeouts.output,
            || match line.read(l) {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(gpio_error(e))),
            },
        )
        .await??;
        let mut status = [0; 4];
        self.c.mark_busy(l);
        l.transfer(
            h,
            self.client(),
            &mut [Transfer::Duplex(&[0; 4], &mut status)],
        )
        .await
        .map_err(spi_error)?;
        let s = decode(status)?;
        if s.flags & 15 != 0 || !Target(s.flags).contains(Target::READY) || !s.waiting() {
            if s.waiting() && s.id <= 1 {
                let failure = self.fetch(l, h).await?;
                return Err(Fault::Rejected(failure.data[0]).into());
            }
            return Err(invalid(s));
        }
        Ok(())
    }
    async fn execute<L: Link<Pin = P> + Select + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        update: Option<(Image<'_>, Option<&Identity>)>,
    ) -> Result<Report> {
        let identity = self.probe(l, h).await?;
        let mut updater = None;
        if let Some((image, expected)) = update {
            if expected.is_some_and(|target| *target != identity) {
                return Err(Invalid::Target.into());
            }
            self.program(l, h, identity, image).await?;
            if image.updater_len().is_some() {
                updater = Some(updater::run(self.c, l, h, self.options, image).await?);
                self.c.config.pins.reset(l, true)?;
                wait::delay(h, self.options.timeouts.strap).await;
                self.c.config.pins.reset(l, false)?;
                self.c.clear();
                wait::delay(h, self.options.timeouts.reboot).await;
            } else if !self.b0 {
                wait::delay(h, self.options.timeouts.settle).await;
            }
            self.application(l, h).await?;
        }
        self.c.boot(l, h).await?;
        Ok(Report { identity, updater })
    }
}
impl<P: Copy> Controller<P> {
    async fn rom<L: Link<Pin = P> + Select + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        options: &Options,
        update: Option<(Image<'_>, Option<&Identity>)>,
    ) -> Result<Report> {
        self.running()?;
        options.validate()?;
        if self.config.pins.reset.is_none() {
            return Err(Invalid::Wiring.into());
        }
        if self.offer.is_some() {
            return Err(Invalid::Pending.into());
        }
        enter(h, &mut self.state, State::Updating);
        let mut loader = Loader {
            c: self,
            options,
            b0: options.protocol == Protocol::B0,
            left: options.retries.rom_total,
        };
        let r = loader.execute(l, h, update).await;
        self.finish(h, State::Running, r)
    }
    /// Reboot through ROM for identification only, then boot the
    /// installed application. All existing UCI sessions expire.
    pub async fn identify<L: Link<Pin = P> + Select + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        options: &Options,
    ) -> Result<Identity> {
        self.rom(l, h, options, None).await.map(|r| r.identity)
    }
    /// Program persistent firmware. Only invoke for an explicitly
    /// authorized update with a trusted, signed image. Keep power and
    /// the entire SPI bus reserved through completion. A failed or
    /// interrupted update may leave the radio without working firmware.
    pub async fn program<L: Link<Pin = P> + Select + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        options: &Options,
        image: Image<'_>,
    ) -> Result<Report> {
        self.rom(l, h, options, Some((image, None))).await
    }
    /// Program the authenticated image only if the new ROM probe
    /// matches the identity which the host authorized. A mismatch
    /// stops before preparation or any image transfer. Recover via
    /// [`Self::abort_rom`] and [`Self::reset`] on error. All power,
    /// authentication and bus requirements of [`Self::program`] apply.
    pub async fn program_for<L: Link<Pin = P> + Select + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        options: &Options,
        image: Image<'_>,
        target: &Identity,
    ) -> Result<Report> {
        self.rom(l, h, options, Some((image, Some(target)))).await
    }
    /// Release a possible boot strap after cancellation or failure.
    /// Recover the SPI adapter first. The device remains failed until
    /// the host performs a reset or power cycle.
    pub fn abort_rom<L: Link<Pin = P> + Select + ?Sized>(
        &mut self,
        l: &mut L,
        h: &(impl Diag + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::Updating | State::Failed) {
            return Err(Invalid::State.into());
        }
        if self.selected {
            l.set_cs(h, self.config.spi, false).map_err(spi_error)?;
            self.selected = false;
        }
        self.clear();
        enter(h, &mut self.state, State::Failed);
        Ok(())
    }
}
