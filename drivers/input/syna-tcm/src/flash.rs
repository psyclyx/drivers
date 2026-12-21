//! Authorized application programming via the normal TouchComm bootloader.
//!
//! linux: synaptics_touchcom_func_reflash.c and synaptics_tcm_reflash.c.
//! Authenticate the image and authorize the target mapping in the host.
//! Keep power, bus ownership and IRQ quiescence for the entire update.
//! Never cancel a flash operation intentionally. After an interruption
//! recover the bus and reset before probing again. A partial write can
//! require repeating the complete update in bootloader mode.

use crate::{
    Controller, Endpoint, Error, Fault, Identity, Info, Invalid, Result, State, Timeouts,
    Unsupported, Wait,
    ctrl::SCRATCH,
    identity::Identify,
    image::{Area, Image, Section, Version},
    transport::Link,
};
use core::time::Duration;
use hw::{Diag, Sleep, lifecycle::enter, time::ms, wait::Paced};

/// ID comparison policy. This only recommends an action to the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Compare {
    /// TouchComm compares build and configuration IDs for inequality.
    Different,
    /// The legacy core compares build first, then configuration bytes.
    Newer,
}
/// Selected scope of a firmware operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Change {
    /// Firmware and matching application configuration.
    Firmware,
    /// Only configuration for the same installed build.
    Configuration,
}
impl Version {
    /// Return the recommended update for a working application.
    pub fn compare(self, installed: &Info, rule: Compare) -> Option<Change> {
        if self.build != installed.build {
            return (rule == Compare::Different || self.build > installed.build)
                .then_some(Change::Firmware);
        }
        (self.config != installed.config
            && (rule == Compare::Different || self.config > installed.config))
            .then_some(Change::Configuration)
    }
}

/// Authorized flash partition, including the full erase-page extent.
/// Bind each address to its specific role independently of the image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Window {
    /// Partition role. Never use host RAM or ROM descriptors here.
    pub area: Area,
    /// Byte address, aligned to an erase page.
    pub start: u32,
    /// Available bytes.
    pub size: u32,
}
/// Authorized silicon and partition map.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Target<'a> {
    /// Padded part number as returned by CMD_IDENTIFY.
    pub part: [u8; 16],
    /// ASIC identifier as returned by CMD_GET_BOOT_INFO.
    pub asic: u16,
    /// Allowed application partitions. Each role appears at most once.
    pub windows: &'a [Window],
}
/// Initial polling delays. The ordinary response timeout follows each
/// minimum delay.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Entering the bootloader.
    pub switch: Duration,
    /// Erasing a complete area.
    pub erase: Duration,
    /// Programming one packet.
    pub write: Duration,
    /// Reading back a packet.
    pub read: Duration,
    /// Returning to application firmware.
    pub reset: Duration,
}
impl Timing {
    /// TouchComm and legacy reflash polling intervals.
    pub const LINUX: Self = Self {
        switch: Timeouts::SWITCH,
        erase: ms(500),
        write: ms(20),
        read: ms(10),
        reset: Timeouts::RESET,
    };
}

/// One explicit operation over a previously validated image. Additional
/// windows beyond Code and Config opt in to in-cell partitions.
pub struct Request<'a> {
    /// Caller-authenticated bytes.
    pub image: &'a Image<'a>,
    /// Identity and independent address limits.
    pub target: Target<'a>,
    /// Selected replacement.
    pub change: Change,
    /// Read every written partition back before reset. Enable only if
    /// the device supports reads of all selected application regions.
    pub read_back: bool,
    /// Polling delays.
    pub timing: Timing,
}

const WINDOW: Error = Error::Invalid(Invalid::Window);
const TARGET: Error = Error::Invalid(Invalid::Target);
const GEOMETRY: Error = Error::Unsupported(Unsupported::Geometry);
const GENERIC: [Area; 4] = [Area::Code, Area::Production, Area::Display, Area::Config];
const TDDI: [Area; 6] = [
    Area::Code,
    Area::Config,
    Area::Production,
    Area::Display,
    Area::OpenShort,
    Area::Ppdt,
];

fn le(bytes: &[u8], i: usize) -> u32 {
    u32::from(u16::from_le_bytes([bytes[i], bytes[i + 1]]))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Range {
    start: u32,
    end: u32,
}
impl Range {
    fn new(start: u32, len: u32) -> Result<Self> {
        let end = start.checked_add(len).ok_or(WINDOW)?;
        if len == 0 {
            return Err(WINDOW);
        }
        Ok(Self { start, end })
    }
    fn blocks(first: u32, count: u32, unit: u32) -> Result<Option<Self>> {
        if count == 0 {
            return Ok(None);
        }
        Self::new(
            first.checked_mul(unit).ok_or(GEOMETRY)?,
            count.checked_mul(unit).ok_or(GEOMETRY)?,
        )
        .map(Some)
    }
    const fn overlaps(self, other: Self) -> bool {
        self.start < other.end && other.start < self.end
    }
}

/// Information from CMD_GET_BOOT_INFO. Sizes and addresses use bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Boot {
    /// Bootloader protocol version.
    pub version: u8,
    /// Boot status.
    pub status: u8,
    /// Silicon identifier.
    pub asic: u16,
    /// Bytes in one write block.
    pub block: u32,
    /// Bytes in one erase page.
    pub page: u32,
    /// Maximum data length in a flash write.
    pub payload: u16,
    /// Last controller reset reason.
    pub reset_reason: u8,
    protected: Option<Range>,
    display: Option<Range>,
    backup: Option<Range>,
    otp: Option<Range>,
}
impl Boot {
    /// Decode the complete boot descriptor. Reject invalid word and
    /// page sizes, including any range that would wrap.
    pub fn parse(data: &[u8]) -> Result<Self> {
        let b = data.first_chunk::<32>().ok_or(Fault::Packet)?;
        let block = u32::from(b[4]) * 2;
        let page = le(b, 5) * 2;
        let payload = le(b, 7) as u16;
        if block == 0 || page == 0 || !page.is_multiple_of(block) || u32::from(payload) < block {
            return Err(GEOMETRY);
        }
        Ok(Self {
            version: b[0],
            status: b[1],
            asic: le(b, 2) as u16,
            block,
            page,
            payload,
            reset_reason: b[9],
            protected: Range::blocks(le(b, 12), le(b, 14), block)?,
            display: Range::blocks(le(b, 16) | (le(b, 18) << 16), le(b, 20), block)?,
            backup: Range::blocks(le(b, 22) | (le(b, 24) << 16), le(b, 26), block)?,
            otp: Range::blocks(le(b, 28), le(b, 30), block)?,
        })
    }
}

impl Window {
    fn range(self) -> Result<Range> {
        Range::new(self.start, self.size)
    }
    fn erase(self, size: u32, boot: &Boot, legacy: bool) -> Result<Erase> {
        if size == 0 || !size.is_multiple_of(2) || !self.start.is_multiple_of(boot.page) {
            return Err(WINDOW);
        }
        let count = size.div_ceil(boot.page);
        let start = self.start / boot.page;
        let bytes = count.checked_mul(boot.page).ok_or(WINDOW)?;
        let erase = Range::new(self.start, bytes)?;
        let cap = if legacy { 256 } else { 65536 };
        if bytes > self.size
            || count >= cap
            || start >= cap
            || start + count > cap
            || (erase.end - 1) / boot.block > u32::from(u16::MAX)
        {
            return Err(WINDOW);
        }
        if [boot.protected, boot.backup, boot.otp]
            .into_iter()
            .flatten()
            .any(|r| r.overlaps(erase))
        {
            return Err(WINDOW);
        }
        if self.area == Area::Display {
            if boot.display != Some(Range::new(self.start, size)?) {
                return Err(TARGET);
            }
        } else if boot.display.is_some_and(|r| r.overlaps(erase)) {
            return Err(WINDOW);
        }
        Ok(Erase {
            start: start as u16,
            count: count as u16,
        })
    }
}
#[derive(Clone, Copy)]
struct Erase {
    start: u16,
    count: u16,
}
impl Erase {
    const fn bytes(self) -> ([u8; 4], usize) {
        let [a, b] = self.start.to_le_bytes();
        let [c, d] = self.count.to_le_bytes();
        if b == 0 && d == 0 {
            ([a, c, 0, 0], 2)
        } else {
            ([a, b, c, d], 4)
        }
    }
}

impl Request<'_> {
    fn selected(&self, area: Area) -> bool {
        self.change == Change::Firmware || matches!(area, Area::Config | Area::Display)
    }
    fn section(&self, area: Area) -> Option<Section<'_>> {
        (self.selected(area) && self.target.windows.iter().any(|w| w.area == area))
            .then(|| self.image.section(area))
            .flatten()
    }
    fn check(&self, id: Identity, installed: Option<Info>) -> Result<()> {
        if self.target.part != id.part || !matches!(id.mode, 1 | 0x0b | 0x0c) {
            return Err(TARGET);
        }
        if self.change == Change::Configuration
            && installed.is_none_or(|app| app.build != self.image.version().build)
        {
            return Err(TARGET);
        }
        if self.section(Area::Config).is_none()
            || self.change == Change::Firmware && self.section(Area::Code).is_none()
        {
            return Err(TARGET);
        }
        let windows = self.target.windows;
        for (i, w) in windows.iter().enumerate() {
            let range = w.range()?;
            if !TDDI.contains(&w.area) {
                return Err(WINDOW);
            }
            for old in &windows[..i] {
                if old.area == w.area || range.overlaps(old.range()?) {
                    return Err(WINDOW);
                }
            }
            if self.selected(w.area) {
                let section = self.image.section(w.area).ok_or(TARGET)?;
                if section.address != w.start || section.data.len() > w.size as usize {
                    return Err(WINDOW);
                }
            }
        }
        Ok(())
    }
}

struct Plan {
    erase: [Option<Erase>; 6],
    order: &'static [Area],
    together: bool,
    block: u32,
    chunk: usize,
}
impl Plan {
    fn new(
        request: &Request<'_>,
        boot: &Boot,
        id: Identity,
        installed: Option<Info>,
        legacy: bool,
    ) -> Result<Self> {
        if boot.asic != request.target.asic || id.part != request.target.part {
            return Err(TARGET);
        }
        if !matches!(id.mode, 0x0b | 0x0c) {
            return Err(Unsupported::Mode(id.mode).into());
        }
        let together = id.mode == 0x0c && !legacy;
        let order = if together { &TDDI[..] } else { &GENERIC[..] };
        let mut erase = [None; 6];
        for &w in request.target.windows {
            if !request.selected(w.area) {
                continue;
            }
            if !order.contains(&w.area)
                || (!legacy && !together && !matches!(w.area, Area::Code | Area::Config))
            {
                return Err(WINDOW);
            }
            let section = request.image.section(w.area).ok_or(TARGET)?;
            let size = section.data.len() as u32;
            if w.area == Area::Config
                && let Some(info) = installed
                && (info.config_block != 0 || info.config_size != 0)
                && (u32::from(info.config_block) * boot.block != w.start
                    || u32::from(info.config_size) != size)
            {
                return Err(TARGET);
            }
            erase[w.area as usize] = Some(w.erase(size, boot, legacy)?);
        }
        // linux: syna_tcm_write_flash and reflash_write_flash. A v2
        // write uses header, CRC and address. Legacy uses three header
        // and two address bytes. Round down *after* applying all limits.
        let cap = if id.max_write == 0 {
            SCRATCH
        } else {
            usize::from(id.max_write)
        };
        let overhead = if legacy { 5 } else { 8 };
        let block = boot.block as usize;
        let max = cap
            .saturating_sub(overhead)
            .min(usize::from(boot.payload))
            .min(SCRATCH / 2 - 2);
        let chunk = max - max % block;
        if chunk == 0 || request.read_back && cap < overhead + 4 {
            return Err(GEOMETRY);
        }
        Ok(Self {
            erase,
            order,
            together,
            block: boot.block,
            chunk,
        })
    }
}

impl<E: Endpoint<B>, B: ?Sized, H: Sleep + Diag + ?Sized> Link<'_, E, B, H> {
    async fn boot(&mut self, buf: &mut [u8]) -> Result<Boot> {
        let mut poll = Paced::start(self.h, Wait::Boot, self.session.config.timeouts.application);
        loop {
            let n = self.command(0x10, &[], buf).await?;
            if n < 2 {
                return Err(Fault::Packet.into());
            }
            if buf[1] == 1 {
                poll.not_yet(1_u8).await?;
                continue;
            }
            let boot = Boot::parse(&buf[..n])?;
            if !matches!(boot.status, 0 | 0xfc..=0xff) {
                return Err(Fault::Status(boot.status).into());
            }
            return poll.ready(Ok(boot));
        }
    }
    async fn erase(&mut self, e: Erase, buf: &mut [u8], timing: Timing) -> Result<()> {
        let (data, n) = e.bytes();
        self.command_after(0x11, &data[..n], buf, timing.erase)
            .await?;
        Ok(())
    }
    async fn program(
        &mut self,
        section: Section<'_>,
        plan: &Plan,
        buf: &mut [u8],
        request: &Request<'_>,
    ) -> Result<()> {
        let (tx, rx) = buf.split_at_mut(SCRATCH / 2);
        let mut address = section.address;
        for bytes in section.data.chunks(plan.chunk) {
            let block = (address / plan.block) as u16;
            tx[..2].copy_from_slice(&block.to_le_bytes());
            let n = bytes.len() + 2;
            tx[2..n].copy_from_slice(bytes);
            self.command_after(0x12, &tx[..n], rx, request.timing.write)
                .await?;
            address += bytes.len() as u32;
        }
        if request.read_back {
            address = section.address;
            for bytes in section.data.chunks(SCRATCH / 2) {
                tx[..4].copy_from_slice(&(address / 2).to_le_bytes());
                tx[4..6].copy_from_slice(&((bytes.len() / 2) as u16).to_le_bytes());
                let n = self
                    .command_after(0x13, &tx[..6], rx, request.timing.read)
                    .await?;
                if &rx[..n] != bytes {
                    return Err(Fault::Verify(address).into());
                }
                address += bytes.len() as u32;
            }
        }
        Ok(())
    }
    async fn write_image(
        &mut self,
        request: &Request<'_>,
        plan: &Plan,
        buf: &mut [u8],
    ) -> Result<()> {
        // linux: syna_tcm_do_reflash_tddi erases every selected area
        // before programming. The generic and legacy bootloaders update
        // one application partition at a time.
        if plan.together {
            for &area in plan.order {
                if let Some(e) = plan.erase[area as usize] {
                    self.erase(e, buf, request.timing).await?;
                }
            }
        }
        for &area in plan.order {
            let Some(e) = plan.erase[area as usize] else {
                continue;
            };
            if !plan.together {
                self.erase(e, buf, request.timing).await?;
            }
            self.program(
                request.image.section(area).ok_or(TARGET)?,
                plan,
                buf,
                request,
            )
            .await?;
        }
        Ok(())
    }

    async fn flash(
        &mut self,
        buf: &mut [u8],
        prior: Identity,
        installed: Option<Info>,
        request: &Request<'_>,
    ) -> Result<Identity> {
        let mut id = self
            .identity(Identify::Command(2, Duration::ZERO), buf)
            .await?;
        if id.part != prior.part || id.mode != prior.mode || id.build != prior.build {
            return Err(Fault::Identity.into());
        }
        if id.application() {
            id = self
                .identity(Identify::Command(0x1f, request.timing.switch), buf)
                .await?;
        }
        if !matches!(id.mode, 0x0b | 0x0c) {
            return Err(Unsupported::Mode(id.mode).into());
        }
        if !E::LEGACY {
            id.max_write = self.session.max_write.min(u16::MAX as usize) as u16;
        }
        let boot = self.boot(buf).await?;
        let plan = Plan::new(request, &boot, id, installed, E::LEGACY)?;
        self.write_image(request, &plan, buf).await?;
        let id = self
            .identity(Identify::Command(4, request.timing.reset), buf)
            .await?;
        if !id.application()
            || id.part != request.target.part
            || id.build != request.image.version().build
        {
            return Err(Fault::Identity.into());
        }
        Ok(id)
    }
}
impl<E> Controller<E> {
    /// Read bootloader geometry after [`Self::identify`] confirmed a
    /// bootloader. Does not initiate a mode change.
    pub async fn boot_info<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        buf: &mut [u8],
    ) -> Result<Boot>
    where
        E: Endpoint<B>,
    {
        if self.state != State::Identified || !self.id.is_some_and(Identity::bootloader) {
            return Err(Invalid::State.into());
        }
        if buf.len() < SCRATCH {
            return Err(Invalid::Buffer.into());
        }
        enter(h, &mut self.state, State::Handoff);
        let result = self.link(bus, h).boot(buf).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Identified
            } else {
                State::Failed
            },
        );
        result
    }
    /// Program the selected application areas and re-read application
    /// identity and geometry after reset. Start with [`Self::start`] for
    /// a working application. For recovery from a failed application,
    /// begin with a fresh [`Self::identify`] and a full firmware request.
    ///
    /// No erase is issued before all selected windows and the reported
    /// geometry have been validated. Cancellation may leave the device
    /// in bootloader mode with a partially written image. Do not resume
    /// input or give the bus to another owner on failure.
    pub async fn flash<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        buf: &mut [u8],
        request: &Request<'_>,
    ) -> Result<Info>
    where
        E: Endpoint<B>,
    {
        let id = self
            .id
            .filter(|_| matches!(self.state, State::Running | State::Identified))
            .ok_or(Invalid::State)?;
        if buf.len() < SCRATCH {
            return Err(Invalid::Buffer.into());
        }
        request.check(id, self.info)?;
        enter(h, &mut self.state, State::Handoff);
        let installed = self.info.take();
        match self.link(bus, h).flash(buf, id, installed, request).await {
            Ok(next) => {
                self.id = Some(next);
                enter(h, &mut self.state, State::Identified);
            }
            Err(error) => {
                enter(h, &mut self.state, State::Failed);
                return Err(error);
            }
        }
        let info = self.run(bus, h, buf).await?;
        if info.config != request.image.version().config {
            enter(h, &mut self.state, State::Failed);
            return Err(Fault::Identity.into());
        }
        Ok(info)
    }
}

#[cfg(kani)]
#[kani::proof]
fn erase_fields() {
    let (start, count): (u16, u16) = kani::any();
    let (data, n) = Erase { start, count }.bytes();
    if n == 2 {
        assert_eq!(u16::from(data[0]), start);
        assert_eq!(u16::from(data[1]), count);
    } else {
        assert_eq!(n, 4);
        assert_eq!(u16::from_le_bytes([data[0], data[1]]), start);
        assert_eq!(u16::from_le_bytes([data[2], data[3]]), count);
        assert!(start > 255 || count > 255);
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(5)]
fn erase_window() {
    let legacy: bool = kani::any();
    let start: u32 = kani::any();
    let size: u32 = kani::any();
    let len: u32 = kani::any();
    let w = Window {
        area: Area::Code,
        start,
        size,
    };
    let boot = Boot {
        version: 1,
        status: 0,
        asic: 1,
        block: 8,
        page: 64,
        payload: 32,
        reset_reason: 0,
        protected: Some(Range { start: 0, end: 128 }),
        display: None,
        backup: None,
        otp: Some(Range {
            start: 512,
            end: 576,
        }),
    };
    if let Ok(erase) = w.erase(len, &boot, legacy) {
        assert_eq!(u32::from(erase.start) * 64, start);
        let total = u32::from(erase.count) * 64;
        assert!(total >= len && total <= size && total - len < 64);
        assert!(start >= 128 && (start >= 576 || start + total <= 512));
        assert!(start + total <= 65536 * 8);
        assert!(!legacy || (erase.start <= 255 && erase.count <= 255));
    }
}
