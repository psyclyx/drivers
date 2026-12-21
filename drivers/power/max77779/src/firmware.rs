//! MAX77779 RISC-V update protocol over PMIC, gauge, charger and VIMON.
//!
//! linux: max77779_fwupdate.c. Use an authenticated vendor image for
//! this part. The caller holds external power, excludes all competing
//! users (including IRQ workers), records persistent update state and
//! prevents suspend. No automatic retries or downgrades.
//!
//! Recover after a dropped future before reusing any target. Reload
//! battery calibration after reboot. The monitor remains stopped and
//! charging must be explicitly reconfigured after the operation.
use crate::{
    Charger, Controller, Error, Fault, Gauge, Input, Invalid, Result, State, Unsupported, Wait,
    charger::{BUCK, ChargeState, MODE},
    error::bus,
    gauge::{ALL, INT_STS, POR},
    vimon::{Monitor, PAGE},
    wire,
};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::ms,
    wait::{Paced, delay},
};
use i2c::{Addr, ErrorKind, I2c};
const FW_REV: u8 = 0x62;
const AP_DATAOUT_OPCODE: u8 = 0x89;
const AP_DATAIN0: u8 = 0xb1;
const AP_DATAIN2: u8 = 0xb3;
const COMMAND_HW: u8 = 0xbf;
const AVG_VCELL: u8 = 0x19;
const TIMER: u8 = 0x3f;
const BOOT: u8 = 0x40;
const SECUPDATE: u8 = 0x6f;
const COMMAND_FW: u8 = 0xe9;
const REBOOT_RISCV: u16 = 0x080f;
const BOOST: u8 = 9;
const HEADER: usize = 8;
/// Size of one update packet.
pub const PACKET: usize = 42;
/// Maximum transfer before a firmware acknowledgement.
pub const FRAME: usize = 20 * PACKET;
const EXTRA: usize = HEADER + 3 * PACKET;

/// Number of payload bytes in a well-framed image. Three extra packets
/// start the session, validate the image and end the session.
pub const fn data_len(size: usize) -> Option<usize> {
    if size <= EXTRA || !(size - EXTRA).is_multiple_of(PACKET) {
        return None;
    }
    Some(size - EXTRA)
}
/// Structural validation only. Authentication and vendor selection
/// belong to the loader supplying the bytes.
#[derive(Clone, Copy, Debug)]
pub struct Image<'a> {
    data: &'a [u8],
    len: usize,
}
impl<'a> Image<'a> {
    /// Validate the header and packet boundaries before any bus access.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let len = data_len(bytes.len()).ok_or(Error::Invalid(Invalid::Image))?;
        if matches!(bytes[7], 0 | 255) || bytes[6] == 255 {
            return Err(Error::Invalid(Invalid::Image));
        }
        Ok(Self { data: bytes, len })
    }
    /// Firmware major and minor from the eight-byte image header.
    pub const fn version(self) -> (u8, u8) {
        (self.data[7], self.data[6])
    }
    /// Number of frame-transfer commands.
    pub const fn frames(self) -> usize {
        self.len.div_ceil(FRAME)
    }
    /// Frame payload without the session and validation packets.
    pub fn payload(self) -> &'a [u8] {
        &self.data[HEADER + PACKET..HEADER + PACKET + self.len]
    }
    /// Require a matching firmware family and a strictly newer minor.
    pub const fn compatible(self, current: (u8, u8)) -> bool {
        self.version().0 == current.0 && self.version().1 > current.1
    }
}
/// Separate deadlines for the service protocol.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// Gauge POR after reboot.
    pub reboot: Bound,
    /// CPU reset and gauge boot check.
    pub startup: Bound,
    /// Individual loader response.
    pub response: Bound,
    /// VIMON settling before each payload command.
    pub transfer: Duration,
    /// Interval between gauge timer samples.
    pub timer: Duration,
}
impl Timeouts {
    /// linux: FW_UPDATE_RETRY_*, FW_UPDATE_WAIT_*.
    pub const LINUX: Self = Self {
        reboot: Bound::new(ms(1000), ms(50)),
        startup: Bound::new(ms(5000), ms(50)),
        response: Bound::new(ms(50_000), ms(50)),
        transfer: ms(50),
        timer: ms(1000),
    };
}
/// Platform update conditions. The selected input must be enabled,
/// negotiated and available for the entire operation.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// External supply.
    pub input: Input,
    /// Minimum average voltage in µV.
    pub minimum_uv: u32,
    /// Per-command waits.
    pub timeouts: Timeouts,
}
impl Config {
    /// linux: MAX77779_FW_UPDATE_MIN_VOLTAGE.
    pub const fn linux(input: Input) -> Self {
        Self {
            input,
            minimum_uv: 4_000_000,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Post-boot results for the platform's persistent success record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Installed {
    /// Verified revision.
    pub version: (u8, u8),
    /// Nonzero device CRC returned by APP_VALID.
    pub crc: u16,
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Reset {
    Idle,
    Required,
    Pending,
}
#[derive(Clone, Copy)]
pub(crate) struct Recovery {
    peers: [Addr; 3],
    mode: u8,
    reset: Reset,
    lock: bool,
}
/// Exclusive service view. The recovery record lives in the PMIC
/// controller even if a temporary view is dropped during an update.
pub struct Updater<'a> {
    main: &'a mut Controller,
    fg: &'a mut Gauge,
    chg: &'a mut Charger,
    vi: &'a mut Monitor,
    cfg: Config,
}
impl<'a> Updater<'a> {
    /// Bind four independently addressed targets on the same adapter.
    pub fn new(
        main: &'a mut Controller,
        fg: &'a mut Gauge,
        chg: &'a mut Charger,
        vi: &'a mut Monitor,
        cfg: Config,
    ) -> Result<Self> {
        let t = cfg.timeouts;
        let peers = [fg.c.addr, chg.c.addr, vi.c.addr];
        if peers
            .iter()
            .enumerate()
            .any(|(i, &a)| a == main.c.addr || peers[..i].contains(&a))
            || main.alarm() != crate::ctrl::alarm::Alarm::Ready
            || main.service.is_some_and(|s| s.peers != peers)
            || cfg.minimum_uv == 0
            || [t.reboot, t.startup, t.response]
                .iter()
                .any(|b| b.poll.is_zero() || b.limit.is_zero())
            || t.timer.is_zero()
        {
            return Err(Error::Invalid(Invalid::Service));
        }
        Ok(Self {
            main,
            fg,
            chg,
            vi,
            cfg,
        })
    }
    /// Whether cleanup is still necessary.
    pub const fn pending(&self) -> bool {
        self.main.service.is_some()
    }
    async fn version<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<(u8, u8)> {
        let mut v = [0; 2];
        self.main
            .c
            .write_read(b, h, &[FW_REV], &mut v)
            .await
            .map_err(bus)?;
        Ok((v[0], v[1]))
    }
    async fn preflight<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        image: Image<'_>,
    ) -> Result<u8> {
        self.main.running()?;
        if !image.compatible(self.version(b, h).await?) {
            return Err(Error::Unsupported(Unsupported::Firmware));
        }
        let mode = self.chg.mode(b, h).await?;
        let status = self.chg.status(b, h).await?;
        if !status.ready(Some(self.cfg.input)) {
            return Err(Error::Device(Fault::Source));
        }
        self.fg.valid(b, h).await?;
        let raw = self.fg.read(b, h, AVG_VCELL).await?;
        if raw == u16::MAX || wire::voltage_uv(raw) < self.cfg.minimum_uv {
            return Err(Error::Device(Fault::Source));
        }
        // Never restore an active charging mode after a gauge reboot.
        Ok(mode & 0x10 | if mode.trailing_zeros() >= 4 { 0 } else { BUCK })
    }
    async fn mode<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        value: u8,
    ) -> Result<()> {
        self.chg
            .c
            .write_reg8(b, h, MODE, value)
            .await
            .map_err(bus)?;
        if self.chg.c.read_reg8(b, h, MODE).await.map_err(bus)? & 0x3f != value {
            return Err(Error::Device(Fault::Mismatch(MODE)));
        }
        Ok(())
    }
    async fn opcode<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        value: u8,
    ) -> Result<()> {
        self.main
            .c
            .write_reg8(b, h, AP_DATAOUT_OPCODE, value)
            .await
            .map_err(bus)
    }
    async fn reboot<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        // linux: max77779_wait_riscv_reboot. Address NAKs are expected
        // while the gauge core is restarting.
        let mut poll = Paced::start(h, Wait::Reboot, self.cfg.timeouts.reboot);
        poll.not_yet_unread().await?;
        loop {
            match self.fg.read(b, h, INT_STS).await {
                Ok(v) if v != u16::MAX && v & POR != 0 => return poll.ready(Ok(())),
                Ok(v) => poll.not_yet(v).await?,
                Err(Error::Device(Fault::Bus(ErrorKind::NoAck))) => poll.not_yet_unread().await?,
                Err(e) => return Err(e),
            }
        }
    }
    async fn response<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        start: bool,
    ) -> Result<()> {
        let mut poll = if start {
            Paced::start(h, Wait::Session, self.cfg.timeouts.startup)
        } else {
            Paced::start(h, Wait::Response, self.cfg.timeouts.response)
        };
        poll.not_yet_unread().await?;
        loop {
            match self.main.c.read_reg8(b, h, AP_DATAIN0).await.map_err(bus) {
                Ok(0xf0) if start => return poll.ready(Ok(())),
                Ok(0) if !start => return poll.ready(Ok(())),
                Ok(v) if v == 0xff || start && v == 0 => poll.not_yet(v).await?,
                Ok(v) => return Err(Error::Device(Fault::Response(v))),
                Err(Error::Device(Fault::Bus(ErrorKind::NoAck))) => poll.not_yet_unread().await?,
                Err(e) => return Err(e),
            }
        }
    }

    // linux: max77779_load_fw_binary. Page three holds 224 bytes.
    // A 20-packet frame only needs its first 72 bytes.
    async fn stage<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        data: &[u8],
    ) -> Result<()> {
        let mut page = [0; 257];
        page[0] = 0x80;
        for (n, chunk) in data.chunks(256).enumerate() {
            self.vi
                .c
                .write_reg16_le(b, h, PAGE, n as u16)
                .await
                .map_err(bus)?;
            page[1..=chunk.len()].copy_from_slice(chunk);
            self.vi
                .c
                .send(b, h, &page[..=chunk.len()])
                .await
                .map_err(bus)?;
        }
        Ok(())
    }
    async fn transfer<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        data: &[u8],
        op: u8,
    ) -> Result<()> {
        self.stage(b, h, data).await?;
        delay(h, self.cfg.timeouts.transfer).await;
        self.opcode(b, h, op).await?;
        self.response(b, h, false).await
    }
    async fn send<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        image: Image<'_>,
    ) -> Result<u16> {
        // linux: max77779_session_start. Initial packet follows, not
        // precedes, the loader's CPU reset indication.
        self.opcode(b, h, 0x70).await?;
        self.response(b, h, true).await?;
        self.stage(b, h, &image.data[HEADER..HEADER + PACKET])
            .await?;
        self.response(b, h, false).await?;
        for frame in image.payload().chunks(FRAME) {
            self.transfer(b, h, frame, 0x72).await?;
        }
        let trailer = &image.data[HEADER + PACKET + image.len..];
        self.transfer(b, h, &trailer[..PACKET], 0x77).await?;
        let crc = self
            .main
            .c
            .read_reg16_le(b, h, AP_DATAIN2)
            .await
            .map_err(bus)?;
        self.transfer(b, h, &trailer[PACKET..], 0x74).await?;
        if crc == 0 || self.fg.read(b, h, SECUPDATE).await? != 3 {
            return Err(Error::Device(Fault::Verification));
        }
        Ok(crc)
    }
    async fn reset<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self
            .main
            .service
            .is_some_and(|s| s.reset == Reset::Required)
        {
            self.opcode(b, h, 0).await?;
            self.main
                .c
                .write_reg8(b, h, COMMAND_HW, 15)
                .await
                .map_err(bus)?;
            if let Some(service) = &mut self.main.service {
                service.reset = Reset::Pending;
            }
        }
        self.reboot(b, h).await?;
        self.fg
            .wait(
                b,
                h,
                (Wait::Boot, self.cfg.timeouts.startup),
                BOOT,
                0x82,
                0x82,
            )
            .await?;
        if let Some(service) = &mut self.main.service {
            service.reset = Reset::Idle;
        }
        Ok(())
    }
    async fn program<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        image: Image<'_>,
        mode: u8,
    ) -> Result<Installed> {
        self.vi.stop(b, h).await?;
        self.mode(b, h, mode & 0x10 | BOOST).await?;
        // Save cleanup obligations before publishing the corresponding write.
        if let Some(s) = &mut self.main.service {
            s.lock = true;
        }
        self.fg.locks(b, h, ALL, false).await?;
        self.fg.write(b, h, INT_STS, POR).await?;
        self.fg.write(b, h, COMMAND_FW, 0).await?;
        self.opcode(b, h, 0).await?;
        if let Some(s) = &mut self.main.service {
            s.reset = Reset::Required;
        }
        self.fg.loading = true;
        self.fg.reset_counter();
        self.fg.write(b, h, COMMAND_FW, REBOOT_RISCV).await?;
        self.reboot(b, h).await?;
        // Leave unrelated read-to-clear events to their owners. Wait
        // for a new POR on the second reboot.
        self.fg.write(b, h, INT_STS, POR).await?;
        let crc = self.send(b, h, image).await?;
        self.reset(b, h).await?;
        let version = self.version(b, h).await?;
        if version != image.version() {
            return Err(Error::Device(Fault::Version));
        }
        let first = self.fg.read(b, h, TIMER).await?;
        delay(h, self.cfg.timeouts.timer).await;
        let elapsed = self.fg.read(b, h, TIMER).await?.wrapping_sub(first);
        if elapsed == 0 || elapsed >= 0x8000 {
            return Err(Error::Device(Fault::Timer));
        }
        Ok(Installed { version, crc })
    }
    /// Validate supply and revision, then enter the update service.
    /// Cleanup runs on completion or error unless the bus has gone
    /// away. A failed cleanup takes precedence over a transfer error.
    pub async fn update<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        image: Image<'_>,
    ) -> Result<Installed> {
        let mode = self.preflight(b, h, image).await?;
        self.main.service = Some(Recovery {
            peers: [self.fg.c.addr, self.chg.c.addr, self.vi.c.addr],
            mode,
            reset: Reset::Idle,
            lock: false,
        });
        enter(h, &mut self.main.state, State::Updating);
        self.chg.limits = None;
        enter(h, &mut self.chg.state, ChargeState::Programming);
        let r = self.program(b, h, image, mode).await;
        if r != Err(Error::Gone) {
            self.recover(b, h).await?;
        }
        r
    }
    /// Abort any active loader, reinstate all gauge locks and release
    /// boost. Retry after restoring the adapter if cleanup itself fails.
    /// This function never retries a firmware transfer.
    pub async fn recover<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let Some(saved) = self.main.service else {
            return Ok(());
        };
        let mut status = Ok(());
        if saved.reset != Reset::Idle {
            status = self.reset(b, h).await;
            if status == Err(Error::Gone) {
                return status;
            }
        }
        if saved.lock {
            let secured = self.fg.secure(b, h).await;
            if secured == Err(Error::Gone) {
                return secured;
            }
            status = secured.and(status);
        }
        self.mode(b, h, saved.mode).await?;
        enter(h, &mut self.chg.state, ChargeState::Stopped);
        status?;
        self.main.service = None;
        enter(h, &mut self.main.state, State::Running);
        Ok(())
    }
}
