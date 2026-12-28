//! One ITS: its queue, its tables, and what is mapped.
use hw::time::{s, us};
use hw::{Barrier, Bound, Diag, DmaBuffer, Fence, Hal, Mmio, Sleep, lifecycle::enter, wait};

use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::regs::{
    CACHE_NC, CACHE_RAWAWB, GitsBaser, GitsCbaser, GitsCtlr, GitsTyper, INNER_SHAREABLE, TABLES,
    TYPE_DEVICE, TYPE_VCPU, gits,
};
use crate::wire::{COMMAND_BYTES, Command, Layout, PageSize, layout};

/// Bytes and alignment of the command queue (`ITS_CMD_QUEUE_SZ`).
const QUEUE_BYTES: usize = 0x1_0000;
const COMMANDS: u32 = (QUEUE_BYTES / COMMAND_BYTES) as u32;
/// `ITS_ITT_ALIGN`.
const ITT_ALIGN: usize = 256;
/// Parts with a workaround in Linux's `its_quirks[]` that this crate does
/// not have, as `GITS_IIDR` value and mask.
const ERRATA: [(u32, u32); 5] = [
    (0xa100_034c, 0xffff_0fff), // Cavium 22375, 24313, 23144
    (0x0000_1070, u32::MAX),    // QDF2400 0065
    (0x0001_143b, u32::MAX),    // Synquacer pre-ITS
    (0x0000_0004, u32::MAX),    // Hip07 161600802
    (0x0005_1736, u32::MAX),    // Hip09 162100801
];

/// Bounds of the waits, each 1 s in Linux with a look every microsecond.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `its_force_quiescent`.
    pub quiescent: Bound,
    /// `its_allocate_entry` and `its_wait_for_range_completion`.
    pub commands: Bound,
    /// `redist_disable_lpis`.
    pub lpis_off: Bound,
    /// `wait_for_syncr`, which Linux does not bound.
    pub sync: Bound,
}
impl Timeouts {
    /// The values of Linux.
    pub const LINUX: Self = {
        let b = Bound::new(s(1), us(1));
        Self {
            quiescent: b,
            commands: b,
            lpis_off: b,
            sync: b,
        }
    };
}

/// What the caller knows about the system.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Where devices see the ITS frame.
    pub base: u64,
    /// The GIC may use shareable, cacheable accesses. Clear it for
    /// `dma-noncoherent` in the device tree and for the RK3588.
    pub coherent: bool,
    /// Bounds of the waits.
    pub timeouts: Timeouts,
}
impl Config {
    /// A coherent ITS whose frame is at `base`.
    #[must_use]
    pub const fn new(base: u64) -> Self {
        Self {
            base,
            coherent: true,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Shareability and cacheability to ask for first.
    pub(crate) const fn memory(&self) -> (u64, u64) {
        if self.coherent {
            (INNER_SHAREABLE, CACHE_RAWAWB)
        } else {
            (0, CACHE_NC)
        }
    }
}

/// Controller lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Not looked at.
    New,
    /// Off, and it touches no memory.
    Quiet,
    /// It translates.
    Running,
    /// Off, to be resumed with the same memory.
    Suspended,
    /// A start or resume did not finish.
    Failed,
}
hw::staged! {
    State {
        New => Attached,
        Quiet => Stopped,
        Running => Running,
        Suspended => Stopped,
        Failed => Failed,
    }
}

/// A table that the ITS wants.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Table {
    /// `GITS_BASER_TYPE_*`.
    pub kind: u8,
    /// Its shape. `bytes` is what to allocate.
    pub layout: Layout,
    /// The alignment to give it, and the size of a second level page.
    pub page: PageSize,
    entry: u8,
}

/// What [`Its::start`] needs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Needs {
    /// Bytes and alignment of the queue.
    pub queue: usize,
    /// One buffer for each `Some`.
    pub tables: [Option<Table>; TABLES],
}

/// The memory of an ITS.
#[derive(Debug)]
pub struct Buffers<D, const PAGES: usize> {
    /// The command queue.
    pub queue: Option<D>,
    /// The tables.
    pub tables: [Option<D>; TABLES],
    /// The second level pages.
    pub pages: [Option<D>; PAGES],
}

/// Is there room for a device in the device table?
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Place {
    /// Yes.
    Ready,
    /// After [`Its::add_page`] with a page of this many bytes, aligned to
    /// its size.
    Page(u64),
    /// Never.
    OutOfRange,
}

/// The redistributor of a CPU, in both forms an ITS may ask for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Target {
    /// Physical address of its `RD_base` frame, a multiple of 64 KiB.
    pub address: u64,
    /// `GICR_TYPER.Processor_Number`.
    pub processor: u16,
}

// Does the ITS know about it?
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Use {
    Free,
    // A command is or was on its way.
    Open,
    Mapped,
}

/// A device and its translation table, which the ITS writes.
#[derive(Debug)]
pub struct Device<D> {
    id: u32,
    bits: u8,
    itt: D,
    used: Use,
}
impl<D> Device<D> {
    /// The number the device sends with its writes.
    pub const fn id(&self) -> u32 {
        self.id
    }
    /// Events it can have.
    pub const fn events(&self) -> u64 {
        1 << self.bits
    }
    /// The translation table, or the device back if the ITS may use it.
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.used == Use::Free {
            Ok(self.itt)
        } else {
            Err(self)
        }
    }
}

/// One event of a device, and the LPI it becomes.
#[derive(Debug, PartialEq, Eq)]
pub struct Event {
    device: u32,
    number: u32,
    lpi: u32,
    cpu: u16,
    used: Use,
}
impl Event {
    /// Event `number`, which shall be interrupt `lpi`.
    #[must_use]
    pub const fn new(number: u32, lpi: u32) -> Self {
        Self {
            device: 0,
            number,
            lpi,
            cpu: 0,
            used: Use::Free,
        }
    }
    /// The interrupt number.
    pub const fn lpi(&self) -> u32 {
        self.lpi
    }
    /// The CPU that gets it, if mapped.
    pub const fn cpu(&self) -> Option<u16> {
        match self.used {
            Use::Mapped => Some(self.cpu),
            _ => None,
        }
    }
}

/// What a device has to write to raise an event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message {
    /// Where.
    pub address: u64,
    /// What.
    pub data: u32,
}

/// Entries that can be added when the ITS reads at `read` and the driver
/// writes at `write`. One entry always stays free.
pub(crate) const fn free(read: u32, write: u32) -> u32 {
    COMMANDS - 1 - (write + COMMANDS - read) % COMMANDS
}

/// The ITS. `CPUS` collections, one per CPU, and room for `PAGES` second
/// level pages of the device table.
#[derive(Debug)]
pub struct Its<M, D, const CPUS: usize, const PAGES: usize> {
    regs: M,
    cfg: Config,
    state: State,
    typer: GitsTyper,
    shapes: [Option<Table>; TABLES],
    bufs: Buffers<D, PAGES>,
    // First level entry of each page.
    indexes: [u64; PAGES],
    // Register values, to restore.
    basers: [GitsBaser; TABLES],
    cbaser: GitsCbaser,
    // Command target of each collection.
    cpus: [Option<u64>; CPUS],
    write: u32,
}

impl<M: Mmio, D: DmaBuffer, const CPUS: usize, const PAGES: usize> Its<M, D, CPUS, PAGES> {
    /// Attach. Touches nothing.
    pub const fn new(regs: M, cfg: Config) -> Self {
        Self {
            regs,
            cfg,
            state: State::New,
            typer: GitsTyper(0),
            shapes: [None; TABLES],
            bufs: Buffers {
                queue: None,
                tables: [const { None }; TABLES],
                pages: [const { None }; PAGES],
            },
            indexes: [0; PAGES],
            basers: [GitsBaser(0); TABLES],
            cbaser: GitsCbaser(0),
            cpus: [None; CPUS],
            write: 0,
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// `GITS_TYPER`, after [`Its::probe`].
    pub const fn typer(&self) -> GitsTyper {
        self.typer
    }
    /// The memory. Only after [`Its::stop`], or before a start: the ITS
    /// still uses it in any other state.
    pub fn into_buffers(self) -> Buffers<D, PAGES> {
        self.bufs
    }

    fn need(&self, state: State) -> Result<()> {
        if self.state == state {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    fn ctlr(&self) -> Result<GitsCtlr> {
        let v = self.regs.read(gits::CTLR);
        if v.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(v)
    }
    // `its_force_quiescent`: only then are writes to the table and queue
    // registers defined.
    async fn quiesce<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let v = self.ctlr()?;
        if v.is_set(GitsCtlr::QUIESCENT) && !v.is_set(GitsCtlr::ENABLE) {
            return Ok(());
        }
        let off = v.without(GitsCtlr::ENABLE).without(GitsCtlr::IMDE);
        self.regs.write(gits::CTLR, off);
        wait::bit(
            hal,
            Wait::Quiescent,
            &self.regs,
            gits::CTLR,
            GitsCtlr::QUIESCENT,
            true,
            self.cfg.timeouts.quiescent,
        )
        .await?;
        Ok(())
    }

    /// Turn the ITS off and ask it for its tables. linux:
    /// `its_probe_baser_psz()`, `its_parse_indirect_baser()`.
    pub async fn probe<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<Needs> {
        if !matches!(self.state, State::New | State::Quiet) {
            return Err(Invalid::State.into());
        }
        let iidr = self.regs.read(gits::IIDR);
        self.typer = self.regs.read(gits::TYPER);
        if self.typer.is_all_ones() {
            return Err(Error::Gone);
        }
        if ERRATA.iter().any(|&(v, mask)| iidr & mask == v) {
            return Err(Unsupported::Erratum { iidr }.into());
        }
        if !self.typer.is_set(GitsTyper::PLPIS) {
            return Err(Unsupported::Lpis.into());
        }
        self.quiesce(hal).await?;
        for i in 0..TABLES {
            self.shapes[i] = self.shape(i)?;
        }
        enter(hal, &mut self.state, State::Quiet);
        Ok(Needs {
            queue: QUEUE_BYTES,
            tables: self.shapes,
        })
    }

    fn baser(&self, i: usize, v: GitsBaser) -> Result<GitsBaser> {
        let r = gits::BASER.at(i, 8);
        self.regs.write(r, v);
        let v = self.regs.read(r);
        if v.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(v)
    }
    fn shape(&self, i: usize) -> Result<Option<Table>> {
        let v = self.regs.read(gits::BASER.at(i, 8));
        if v.is_all_ones() {
            return Err(Error::Gone);
        }
        let v = v.without(GitsBaser::VALID);
        let kind = v.get(GitsBaser::TYPE);
        if kind == 0 {
            return Ok(None);
        }
        if kind == TYPE_VCPU {
            // Without the commands for guests its table stays off.
            self.baser(i, v)?;
            return Ok(None);
        }
        let mut found = None;
        for page in PageSize::ALL {
            let got = self.baser(i, v.with(GitsBaser::PAGE_SIZE, page.code()))?;
            if got.get(GitsBaser::PAGE_SIZE) == page.code() {
                found = Some(page);
                break;
            }
        }
        let page = found.ok_or(Fault::Table { index: i as u8 })?;
        let entry = v.get(GitsBaser::ENTRY_SIZE) + 1;
        let layout = if kind == TYPE_DEVICE {
            let v = v
                .with(GitsBaser::PAGE_SIZE, page.code())
                .with(GitsBaser::INDIRECT, 1);
            let two = self.baser(i, v)?.is_set(GitsBaser::INDIRECT);
            layout(self.device_bits(), entry, page, two)
        } else {
            // One page, as Linux gives it.
            Layout {
                indirect: false,
                bytes: page.bytes(),
                covers: 1,
                ids: page.bytes() / entry,
            }
        };
        Ok(Some(Table {
            kind: kind as u8,
            layout,
            page,
            entry: entry as u8,
        }))
    }
    fn device_bits(&self) -> u32 {
        self.typer.get(GitsTyper::DEVBITS) as u32 + 1
    }

    /// Give the ITS its memory and turn it on. The buffers are kept also
    /// if this fails. linux: `its_probe_one()`.
    pub fn start<H: Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
        queue: D,
        tables: [Option<D>; TABLES],
    ) -> Result<()> {
        self.need(State::Quiet)?;
        self.bufs.queue = Some(queue);
        self.bufs.tables = tables;
        let v = self.ctlr()?;
        if v.is_set(GitsCtlr::ENABLE) || !v.is_set(GitsCtlr::QUIESCENT) {
            return Err(Invalid::State.into());
        }
        let r = self.set_up(hal);
        let to = if r.is_ok() {
            State::Running
        } else {
            State::Failed
        };
        enter(hal, &mut self.state, to);
        r
    }
    fn set_up<H: Barrier + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let (mut share, mut cache) = self.cfg.memory();
        for i in 0..TABLES {
            let Some(shape) = self.shapes[i] else {
                continue;
            };
            let bytes = shape.layout.bytes;
            let buf = usable(self.bufs.tables[i].as_mut(), bytes, shape.page.bytes())?;
            buf.zero(0, bytes as usize);
            buf.sync_for_device(0, bytes as usize);
            hal.fence(Fence::DmaWrite);
            let want = GitsBaser(buf.bus_addr().0)
                .with(GitsBaser::TYPE, shape.kind.into())
                .with(GitsBaser::ENTRY_SIZE, u64::from(shape.entry) - 1)
                .with(GitsBaser::PAGES, bytes / shape.page.bytes() - 1)
                .with(GitsBaser::PAGE_SIZE, shape.page.code())
                .with(GitsBaser::INDIRECT, shape.layout.indirect.into())
                .with(GitsBaser::VALID, 1);
            let with = |share, cache| {
                want.with(GitsBaser::SHAREABILITY, share)
                    .with(GitsBaser::INNER_CACHE, cache)
            };
            let mut v = with(share, cache);
            let mut got = self.baser(i, v)?;
            if got.get(GitsBaser::SHAREABILITY) != share {
                // Take what it offers. Not shareable means not cacheable.
                share = got.get(GitsBaser::SHAREABILITY);
                if share == 0 {
                    cache = CACHE_NC;
                }
                v = with(share, cache);
                got = self.baser(i, v)?;
            }
            if got != v {
                return Err(Fault::Table { index: i as u8 }.into());
            }
            self.basers[i] = v;
        }
        let (share, cache) = self.cfg.memory();
        let queue = usable(
            self.bufs.queue.as_mut(),
            QUEUE_BYTES as u64,
            QUEUE_BYTES as u64,
        )?;
        queue.zero(0, QUEUE_BYTES);
        queue.sync_for_device(0, QUEUE_BYTES);
        hal.fence(Fence::DmaWrite);
        let mut v = GitsCbaser(queue.bus_addr().0)
            .with(GitsCbaser::PAGES, QUEUE_BYTES as u64 / 4096 - 1)
            .with(GitsCbaser::SHAREABILITY, share)
            .with(GitsCbaser::INNER_CACHE, cache)
            .with(GitsCbaser::VALID, 1);
        self.regs.write(gits::CBASER, v);
        let got = self.regs.read(gits::CBASER);
        if got.is_all_ones() {
            return Err(Error::Gone);
        }
        if share != 0 && got.get(GitsCbaser::SHAREABILITY) == 0 {
            v = v
                .with(GitsCbaser::SHAREABILITY, 0)
                .with(GitsCbaser::INNER_CACHE, CACHE_NC);
            self.regs.write(gits::CBASER, v);
        }
        self.cbaser = v;
        self.enable()
    }
    // Writing CBASER put the read pointer to 0.
    fn enable(&mut self) -> Result<()> {
        self.write = 0;
        self.regs.write(gits::CWRITER, 0);
        let v = self.ctlr()?;
        self.regs.write(gits::CTLR, v.with(GitsCtlr::ENABLE, 1));
        Ok(())
    }
    /// Does the ITS snoop the caches? If not, `sync_for_device` of every
    /// buffer has to clean them, whatever the caller thought.
    pub fn shareable(&self) -> bool {
        let tables = self.basers.iter().filter(|v| v.0 != 0);
        tables
            .map(|v| v.get(GitsBaser::SHAREABILITY))
            .chain([self.cbaser.get(GitsCbaser::SHAREABILITY)])
            .all(|v| v != 0)
    }

    /// Turn the ITS off for good. Its memory is free after that. Call
    /// [`Its::unmap_device`] for each device to get the others back.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.state == State::New {
            return Err(Invalid::State.into());
        }
        self.quiesce(hal).await?;
        for (i, v) in self.basers.iter_mut().enumerate() {
            if v.0 != 0 {
                let off = v.without(GitsBaser::VALID);
                self.regs.write(gits::BASER.at(i, 8), off);
                *v = GitsBaser(0);
            }
        }
        self.cbaser = GitsCbaser(0);
        self.regs.write(gits::CBASER, self.cbaser);
        self.cpus = [None; CPUS];
        enter(hal, &mut self.state, State::Quiet);
        Ok(())
    }

    /// Turn the ITS off with all mappings kept in its memory. linux:
    /// `its_save_disable()`.
    pub async fn suspend<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.need(State::Running)?;
        // Before the wait, so that a dropped one can be resumed.
        enter(hal, &mut self.state, State::Suspended);
        let r = self.quiesce(hal).await;
        if matches!(r, Err(Error::Timeout { .. })) {
            let v = self.ctlr()?;
            self.regs.write(gits::CTLR, v.with(GitsCtlr::ENABLE, 1));
            enter(hal, &mut self.state, State::Running);
        }
        r
    }

    /// Give the ITS its registers back, and the collections that it kept
    /// inside. linux: `its_restore_enable()`, which does this for the CPU
    /// that resumes, as the others start again later.
    pub async fn resume<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.need(State::Suspended)?;
        self.quiesce(hal).await?;
        hal.fence(Fence::DmaWrite);
        self.regs.write(gits::CBASER, self.cbaser);
        for (i, v) in self.basers.into_iter().enumerate() {
            if v.0 != 0 && self.baser(i, v)? != v {
                enter(hal, &mut self.state, State::Failed);
                return Err(Fault::Table { index: i as u8 }.into());
            }
        }
        self.enable()?;
        enter(hal, &mut self.state, State::Running);
        let inside = self.typer.get(GitsTyper::HCC) as usize;
        for cpu in 0..CPUS.min(inside) {
            if let Some(target) = self.cpus[cpu] {
                self.collect(hal, cpu as u16, target).await?;
            }
        }
        Ok(())
    }

    // Add the commands and wait until the ITS has read them all.
    async fn run<H: Hal + ?Sized>(&mut self, hal: &H, commands: &[Command]) -> Result<()> {
        self.need(State::Running)?;
        let bound = self.cfg.timeouts.commands;
        let (regs, write) = (&self.regs, self.write);
        // The entry the ITS reads next, once `ok` likes it.
        let reader = |ok: &dyn Fn(u32) -> bool| match regs.read(gits::CREADR) {
            u32::MAX => Some(Err(Error::Gone)),
            v => (v as usize)
                .is_multiple_of(COMMAND_BYTES)
                .then_some(v / COMMAND_BYTES as u32)
                .filter(|&v| v < COMMANDS && ok(v))
                .map(Ok),
        };
        let count = commands.len() as u32;
        wait::until(hal, Wait::Space, bound, || {
            reader(&|v| free(v, write) >= count)
        })
        .await??;
        let queue = self.bufs.queue.as_mut().ok_or(Invalid::Buffer)?;
        let mut at = write;
        for c in commands {
            let offset = at as usize * COMMAND_BYTES;
            for (i, w) in c.encode().into_iter().enumerate() {
                queue.write_u64_le(offset + 8 * i, w);
            }
            queue.sync_for_device(offset, COMMAND_BYTES);
            at = (at + 1) % COMMANDS;
        }
        self.write = at;
        hal.fence(Fence::DmaWrite);
        regs.write(gits::CWRITER, at * COMMAND_BYTES as u32);
        wait::until(hal, Wait::Commands, bound, || reader(&|v| v == at)).await??;
        Ok(())
    }

    fn target(&self, cpu: u16) -> Result<u64> {
        let t = self.cpus.get(usize::from(cpu)).copied().flatten();
        Ok(t.ok_or(Invalid::Cpu { cpu })?)
    }
    async fn collect<H: Hal + ?Sized>(&mut self, hal: &H, cpu: u16, target: u64) -> Result<()> {
        let map = Command::MapCollection {
            collection: cpu,
            target,
            valid: true,
        };
        let all = Command::InvalidateAll { collection: cpu };
        let sync = Command::Sync { target };
        self.run(hal, &[map, sync, all, sync]).await
    }
    /// Let events go to a CPU whose redistributor has LPIs on. linux:
    /// `its_cpu_init_collection()`.
    pub async fn map_collection<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        cpu: u16,
        target: Target,
    ) -> Result<()> {
        self.need(State::Running)?;
        if usize::from(cpu) >= CPUS {
            return Err(Invalid::Cpu { cpu }.into());
        }
        let target = if self.typer.is_set(GitsTyper::PTA) {
            target.address
        } else {
            u64::from(target.processor) << 16
        };
        self.collect(hal, cpu, target).await?;
        self.cpus[usize::from(cpu)] = Some(target);
        Ok(())
    }

    // The device table and its register.
    fn devices(&self) -> Option<(usize, Table)> {
        let t = |i: usize| Some((i, self.shapes[i]?));
        (0..TABLES)
            .filter_map(t)
            .find(|(_, t)| u64::from(t.kind) == TYPE_DEVICE)
    }
    /// Can this device be mapped? linux: `its_alloc_table_entry()`.
    pub fn place(&self, device: u32) -> Place {
        let id = u64::from(device);
        let Some((_, t)) = self.devices() else {
            return if id < 1 << self.device_bits() {
                Place::Ready
            } else {
                Place::OutOfRange
            };
        };
        if id >= t.layout.ids {
            return Place::OutOfRange;
        }
        let index = id / t.layout.covers;
        let mut have = self.bufs.pages.iter().zip(self.indexes);
        if !t.layout.indirect || have.any(|(p, i)| p.is_some() && i == index) {
            Place::Ready
        } else {
            Place::Page(t.page.bytes())
        }
    }
    /// Add the page that [`Its::place`] asks for. A page that does not fit
    /// comes back.
    pub fn add_page<H: Barrier + ?Sized>(
        &mut self,
        hal: &H,
        device: u32,
        mut page: D,
    ) -> core::result::Result<(), (Error, D)> {
        let bytes = match self.place(device) {
            Place::Page(b) if self.state == State::Running => b,
            _ => return Err((Invalid::Page { device }.into(), page)),
        };
        let slot = self.bufs.pages.iter().position(Option::is_none);
        let (Some(slot), Some((i, t))) = (slot, self.devices()) else {
            return Err((Invalid::Page { device }.into(), page));
        };
        let Some(table) = self.bufs.tables[i].as_mut() else {
            return Err((Invalid::Buffer.into(), page));
        };
        if usable(Some(&mut page), bytes, bytes).is_err() {
            return Err((Invalid::Buffer.into(), page));
        }
        page.zero(0, bytes as usize);
        page.sync_for_device(0, bytes as usize);
        hal.fence(Fence::DmaWrite);
        let index = u64::from(device) / t.layout.covers;
        let entry = page.bus_addr().0 | 1 << 63;
        table.write_u64_le(index as usize * 8, entry);
        table.sync_for_device(index as usize * 8, 8);
        hal.fence(Fence::Full);
        self.indexes[slot] = index;
        self.bufs.pages[slot] = Some(page);
        Ok(())
    }

    /// Bits of an event number and bytes of the translation table for a
    /// device with this many vectors. The table is aligned to 256 bytes.
    /// linux: `its_create_device()`.
    pub fn table_for(&self, vectors: u32) -> (u8, usize) {
        let limit = self.typer.get(GitsTyper::IDBITS) as u32 + 1;
        let bits = vectors.max(2).next_power_of_two().ilog2();
        let bits = bits.min(limit);
        let entry = self.typer.get(GitsTyper::ITT_ENTRY_SIZE) as usize + 1;
        (bits as u8, (entry << bits).max(ITT_ALIGN))
    }
    /// A device with its translation table, not mapped yet. A table that
    /// does not fit comes back.
    pub fn device(
        &self,
        id: u32,
        vectors: u32,
        mut itt: D,
    ) -> core::result::Result<Device<D>, (Error, D)> {
        let (bits, bytes) = self.table_for(vectors.min(1 << 31));
        if usable(Some(&mut itt), bytes as u64, ITT_ALIGN as u64).is_err() {
            return Err((Invalid::Buffer.into(), itt));
        }
        Ok(Device {
            id,
            bits,
            itt,
            used: Use::Free,
        })
    }
    /// Make the device known.
    pub async fn map_device<H: Hal + ?Sized>(&mut self, hal: &H, d: &mut Device<D>) -> Result<()> {
        self.need(State::Running)?;
        let device = d.id;
        match self.place(device) {
            Place::Ready => (),
            Place::Page(_) => return Err(Invalid::Page { device }.into()),
            Place::OutOfRange => return Err(Invalid::Device { device }.into()),
        }
        if d.used != Use::Free {
            return Err(Invalid::Mapping.into());
        }
        let bytes = d.itt.len();
        d.itt.zero(0, bytes);
        d.itt.sync_for_device(0, bytes);
        d.used = Use::Open;
        self.run(hal, &[map(d, true)]).await?;
        d.used = Use::Mapped;
        Ok(())
    }
    /// Forget the device. Unmap its events before. After [`Its::stop`]
    /// this only frees the table.
    pub async fn unmap_device<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        d: &mut Device<D>,
    ) -> Result<()> {
        if d.used == Use::Free {
            return Err(Invalid::Mapping.into());
        }
        if self.state != State::Quiet {
            d.used = Use::Open;
            self.run(hal, &[map(d, false)]).await?;
        }
        d.used = Use::Free;
        Ok(())
    }

    /// Turn an event of the device into its LPI, on this CPU.
    pub async fn map_event<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        d: &Device<D>,
        e: &mut Event,
        cpu: u16,
    ) -> Result<()> {
        if d.used != Use::Mapped || e.used != Use::Free {
            return Err(Invalid::Mapping.into());
        }
        if u64::from(e.number) >= d.events() {
            return Err(Invalid::Event { event: e.number }.into());
        }
        if e.lpi < crate::FIRST_LPI {
            return Err(Invalid::Lpi { lpi: e.lpi }.into());
        }
        let target = self.target(cpu)?;
        self.need(State::Running)?;
        (e.device, e.cpu, e.used) = (d.id, cpu, Use::Open);
        let map = Command::MapEvent {
            device: d.id,
            event: e.number,
            lpi: e.lpi,
            collection: cpu,
        };
        self.run(hal, &[map, Command::Sync { target }]).await?;
        e.used = Use::Mapped;
        Ok(())
    }
    // One command for a mapped event, then the redistributor it goes to.
    async fn tell<H: Hal + ?Sized>(&mut self, hal: &H, e: &Event, c: Command) -> Result<()> {
        if e.used == Use::Free {
            return Err(Invalid::Mapping.into());
        }
        let target = self.target(e.cpu)?;
        self.run(hal, &[c, Command::Sync { target }]).await
    }
    /// Send the event to another CPU.
    pub async fn move_event<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        e: &mut Event,
        cpu: u16,
    ) -> Result<()> {
        mapped(e)?;
        self.target(cpu)?;
        self.need(State::Running)?;
        if cpu == e.cpu {
            return Ok(());
        }
        let (device, event) = (e.device, e.number);
        // If dropped, either CPU may have it, and only unmapping helps.
        e.used = Use::Open;
        let c = Command::Move {
            device,
            event,
            collection: cpu,
        };
        self.tell(hal, e, c).await?;
        (e.cpu, e.used) = (cpu, Use::Mapped);
        Ok(())
    }
    /// Take the LPI off the event, also after a dropped command. After
    /// [`Its::stop`] this only marks it.
    pub async fn unmap_event<H: Hal + ?Sized>(&mut self, hal: &H, e: &mut Event) -> Result<()> {
        if self.state != State::Quiet {
            let (device, event) = (e.device, e.number);
            self.tell(hal, e, Command::Discard { device, event })
                .await?;
        }
        e.used = Use::Free;
        Ok(())
    }
    /// Have the redistributor read the LPI's properties again, after
    /// [`Properties::set`](crate::Properties::set).
    pub async fn invalidate<H: Hal + ?Sized>(&mut self, hal: &H, e: &Event) -> Result<()> {
        mapped(e)?;
        let (device, event) = (e.device, e.number);
        self.tell(hal, e, Command::Invalidate { device, event })
            .await
    }
    /// Make the LPI pending as if the device had sent the event, or not
    /// pending. linux: `its_irq_set_irqchip_state()`.
    pub async fn set_pending<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        e: &Event,
        pending: bool,
    ) -> Result<()> {
        mapped(e)?;
        let (device, event) = (e.device, e.number);
        let c = if pending {
            Command::Trigger { device, event }
        } else {
            Command::Clear { device, event }
        };
        self.tell(hal, e, c).await
    }
    /// What the device writes for this event. linux:
    /// `its_irq_compose_msi_msg()`.
    pub const fn message(&self, e: &Event) -> Message {
        Message {
            address: self.cfg.base + gits::TRANSLATER,
            data: e.number,
        }
    }
}

fn mapped(e: &Event) -> Result<()> {
    if e.used == Use::Mapped {
        Ok(())
    } else {
        Err(Invalid::Mapping.into())
    }
}
fn map<D: DmaBuffer>(d: &Device<D>, valid: bool) -> Command {
    Command::MapDevice {
        device: d.id,
        bits: d.bits,
        itt: d.itt.bus_addr().0,
        valid,
    }
}
/// A buffer that is there, large enough, aligned, and below 48 bits: the
/// registers have no plain place for more.
pub(crate) fn usable<D: DmaBuffer>(buf: Option<&mut D>, bytes: u64, align: u64) -> Result<&mut D> {
    let ok = |b: &&mut D| {
        let (at, len) = (b.bus_addr(), b.len() as u64);
        len >= bytes && at.is_aligned(align) && at.0 < 1 << 48 && bytes <= (1 << 48) - at.0
    };
    Ok(buf.filter(ok).ok_or(Invalid::Buffer)?)
}
