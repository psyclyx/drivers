//! Optional legacy I²C host download to volatile program memory.
//!
//! linux: synaptics_tcm_zeroflash.c zeroflash_check_uboot,
//! zeroflash_download_app_fw and zeroflash_download_config_work.
//! A host must independently authenticate and bind the image to the
//! selected device. Program transfer is only offered when RMI F35
//! reports a firmware request. The interface does not erase flash.

use crate::{
    Controller, Endpoint, Error, Fault, I2cEndpoint, Identity, Info, Invalid, Result, State,
    Unsupported, Wait,
    ctrl::SCRATCH,
    identity::Identify,
    image::{Area, Image},
    transport::Link,
};
use core::time::Duration;
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms, wait::Paced};
use i2c::{BusError, Client, ErrorKind, I2c};
use touch::power::{Error as Failure, Platform};

/// Reset-to-download interval used by the legacy driver. Select this
/// settling time in the externally controlled reset pulse.
pub const SETTLE: Duration = ms(12);

/// Bounded post-transfer startup and configuration handling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Time allowed for firmware attention.
    pub startup: Bound,
    /// Time allowed for the unsolicited configuration request.
    pub status: Bound,
    /// Extra attempts at an explicitly requested configuration.
    pub retries: u8,
}
impl Timing {
    /// Legacy core command deadline and download retry count.
    pub const LINUX: Self = Self {
        startup: Bound::new(ms(3000), ms(5)),
        status: Bound::new(ms(3000), ms(5)),
        retries: 10,
    };
}
/// Authenticated host image and the address of its microbootloader.
pub struct Request<'a> {
    /// RMI function address. This may differ from the TouchComm address.
    pub loader: Client,
    /// Expected post-download part.
    pub part: [u8; 16],
    /// Image containing F35_APP_CODE and APP_CONFIG, plus DISPLAY when
    /// requested by the controller.
    pub image: &'a Image<'a>,
    /// Bounds on attention and configuration.
    pub timing: Timing,
}
fn payload(len: usize, app: bool) -> Result<usize> {
    let body = if app {
        len.checked_next_multiple_of(8).ok_or(Invalid::Image)?
    } else {
        len
    };
    let bytes = body.checked_add(2).ok_or(Invalid::Image)?;
    if bytes > usize::from(u16::MAX) {
        return Err(Invalid::Image.into());
    }
    Ok(bytes)
}
impl Request<'_> {
    /// Required workspace, including one whole RMI write message. The
    /// adapter must support that message without inserting a STOP.
    pub fn workspace(&self) -> Result<usize> {
        let firmware = self
            .image
            .section(Area::Host)
            .ok_or(Invalid::Image)?
            .data
            .len();
        let cfg = self
            .image
            .section(Area::Config)
            .ok_or(Invalid::Image)?
            .data
            .len();
        let display = self
            .image
            .section(Area::Display)
            .map_or(0, |s| s.data.len());
        let n = payload(cfg, true)?.max(payload(display, false)?);
        Ok((SCRATCH + n).max(firmware.checked_add(1).ok_or(Invalid::Image)?))
    }
}

fn bus(error: impl BusError) -> Error {
    match error.bus_kind() {
        ErrorKind::Gone => Error::Gone,
        k => Fault::I2c(k).into(),
    }
}
/// Read-only RMI capability report.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Loader {
    /// Function revision.
    pub revision: u8,
    /// Function-specific firmware request or error.
    pub status: u8,
    command: u8,
    data: u8,
}
impl Loader {
    /// Check the page description table and host-download capabilities.
    pub async fn probe<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        client: Client,
        b: &mut B,
        h: &H,
    ) -> Result<Self> {
        let mut entry = [0; 6];
        client
            .write_read(b, h, &[0xe9], &mut entry)
            .await
            .map_err(bus)?;
        let [query, _, control, status, _, function] = entry;
        if function != 0x35 {
            return Err(Unsupported::Loader.into());
        }
        let mut caps = [0; 3];
        client
            .write_read(b, h, &[query], &mut caps)
            .await
            .map_err(bus)?;
        if caps[0] & 0x80 == 0 || caps[2] & 3 != 3 {
            return Err(Unsupported::Loader.into());
        }
        let mut state = [0];
        client
            .write_read(b, h, &[status], &mut state)
            .await
            .map_err(bus)?;
        let data = control.checked_add(22).ok_or(Unsupported::Loader)?;
        Ok(Self {
            revision: caps[0] & 15,
            status: state[0] & 31,
            command: control + 18,
            data,
        })
    }
    /// Requesting firmware or reporting a failed firmware checksum.
    pub const fn requested(self) -> bool {
        matches!(self.status, 6 | 11)
    }
    async fn load<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        buf: &mut [u8],
        job: &Request<'_>,
    ) -> Result<()> {
        let code = job.image.section(Area::Host).ok_or(Invalid::Image)?.data;
        let packet = buf.get_mut(..=code.len()).ok_or(Invalid::Buffer)?;
        packet[0] = self.data;
        packet[1..].copy_from_slice(code);
        job.loader
            .send(b, h, &[self.command, 4])
            .await
            .map_err(bus)?;
        job.loader.send(b, h, packet).await.map_err(bus)
    }
}

#[derive(Clone, Copy)]
struct Status(u16);
impl Status {
    fn parse(data: &[u8]) -> Result<Self> {
        let word = *data.first_chunk::<2>().ok_or(Fault::Packet)?;
        Ok(Self(u16::from_le_bytes(word)))
    }
    fn next(self) -> Result<Option<(u8, Area)>> {
        let area = if self.0 & 4 != 0 {
            Area::Config
        } else if self.0 & 2 != 0 {
            Area::Display
        } else if self.0 & 1 != 0 {
            return Err(Fault::Status(1).into());
        } else {
            return Ok(None);
        };
        let revision = ((self.0 >> 3) & 15) as u8;
        if revision > 1 {
            return Err(Unsupported::Loader.into());
        }
        Ok(Some((revision + 1, area)))
    }
}
impl<E: Endpoint<B>, B: ?Sized, H: Sleep + Diag + ?Sized> Link<'_, E, B, H> {
    async fn status(&mut self, buf: &mut [u8], bound: Bound) -> Result<Status> {
        let mut poll = Paced::start(self.h, Wait::Configuration, bound);
        loop {
            let msg = self.report(buf).await?;
            if msg.code == 0x1b {
                let state = Status::parse(&buf[..msg.len])?;
                return poll.ready(Ok(state));
            }
            poll.not_yet(msg.code).await?;
        }
    }
    async fn configure_host(&mut self, buf: &mut [u8], job: &Request<'_>) -> Result<()> {
        let (rx, tx) = buf.split_at_mut(SCRATCH);
        let mut status = self.status(rx, job.timing.status).await?;
        let mut counts = [u16::from(job.timing.retries) + 1; 2];
        while let Some((version, area)) = status.next()? {
            let app = area == Area::Config;
            let remaining = &mut counts[usize::from(!app)];
            *remaining = remaining.checked_sub(1).ok_or(Fault::Status(0x0f))?;
            let section = job.image.section(area).ok_or(Invalid::Image)?;
            let n = payload(section.data.len(), app)?;
            let chunk = tx.get_mut(..n).ok_or(Invalid::Buffer)?;
            chunk[0] = version;
            chunk[1] = if app { 1 } else { 2 };
            chunk[2..].fill(0);
            chunk[2..2 + section.data.len()].copy_from_slice(section.data);
            let reply = self.response(0x30, chunk, rx, Duration::ZERO).await?;
            status = Status::parse(&rx[..reply.len])?;
            if reply.code != 1 && status.0 & 6 == 0 {
                return Err(Fault::Status(reply.code).into());
            }
        }
        Ok(())
    }
}
impl Controller<I2cEndpoint<'_>> {
    async fn host_application<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        buf: &mut [u8],
        job: &Request<'_>,
    ) -> Result<Info> {
        let mut id = self.identify(b, h, buf).await?;
        if id.part != job.part {
            return Err(Fault::Identity.into());
        }
        if id.mode == 2 {
            enter(h, &mut self.state, State::Handoff);
            self.link(b, h).configure_host(buf, job).await?;
            id = self
                .identify_from(b, h, buf, Identify::Command(2, Duration::ZERO))
                .await?;
        }
        let Identity { build, part, .. } = id;
        if !id.application() || part != job.part || build != job.image.version().build {
            return Err(Fault::Identity.into());
        }
        let app = self.run(b, h, buf).await?;
        if app.config != job.image.version().config {
            return Err(Fault::Identity.into());
        }
        Ok(app)
    }

    /// Serve an explicit request for a volatile image. Begin in a
    /// prepared [`touch::power::Session`], with the RMI page accessible.
    /// Check the request, pulse reset, transfer the application and
    /// satisfy bounded configuration requests before starting reports.
    /// On success continue with [`crate::power::Cold::Prepared`]. After
    /// cancellation or failure reset and probe anew.
    pub async fn download<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, P: Platform + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        p: &mut P,
        buf: &mut [u8],
        job: &Request<'_>,
    ) -> core::result::Result<Info, Failure<Error, P::Error>> {
        if !matches!(
            self.state,
            State::Attached | State::Failed | State::Identified
        ) {
            return Err(Failure::State);
        }
        if buf.len() < job.workspace().map_err(Failure::Panel)? {
            return Err(Failure::Panel(Invalid::Buffer.into()));
        }
        let loader = Loader::probe(job.loader, b, h)
            .await
            .map_err(Failure::Panel)?;
        if !loader.requested() {
            return Err(Failure::Panel(Fault::Status(loader.status).into()));
        }
        enter(h, &mut self.state, State::Handoff);
        self.info = None;
        let result = async {
            p.reset(h).await.map_err(Failure::Platform)?;
            loader.load(b, h, buf, job).await.map_err(Failure::Panel)?;
            let mut poll = Paced::start(h, Wait::Download, job.timing.startup);
            while !p.asserted().map_err(Failure::Platform)? {
                poll.not_yet(false)
                    .await
                    .map_err(|e| Failure::Panel(e.into()))?;
            }
            poll.ready(());
            self.host_application(b, h, buf, job)
                .await
                .map_err(Failure::Panel)
        }
        .await;
        if result.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
}

#[cfg(kani)]
#[kani::proof]
fn configuration_size() {
    let len = usize::from(kani::any::<u16>());
    if let Ok(n) = payload(len, true) {
        assert!(n <= u16::MAX as usize && n >= len + 2 && n < len + 10);
        assert!((n - 2).is_multiple_of(8));
    } else {
        assert!(len > 65528);
    }
}
