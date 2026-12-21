//! Power request, image handoff and firmware startup.
//! linux: aoc.c and aoc_v1.c.
use crate::{
    Error, Fault, Image, Info, Invalid, Parameter, Port, Result, Service, Wait,
    directory::{self, Directory},
    heap::{Area, Layout, Sizes},
    image,
    manager::{self, Command, Status},
    mapped::{Mapped, Storage},
    recovery::{self, Progress},
    regs::{REQ, STATUS},
};
use aoc_command::clock::{Clock, Stamp};
use gs_mailbox::{Mailbox, channel};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Hal, Mmio, Sleep, lifecycle::enter, time::ms, wait,
};
use ipc::Packet;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Window and memory mapped.
    Attached,
    /// Exclusive firmware transition in progress.
    Pending,
    /// Body installed, waiting for authentication by GSA.
    Staged,
    /// Service table validated.
    Online,
    /// Reset asserted, firmware unloaded.
    Stopped,
    /// PCU recovery in progress, hold all mappings and votes.
    Recovering,
    /// PCU cycle complete with AOC_REQ held through reloading.
    Restarted,
    /// Watchdog or incomplete boot, requires recovery.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Pending => Handoff,
        Staged => Configured,
        Online => Running,
        Stopped => Stopped,
        Failed => Failed,
        Recovering => Handoff,
        Restarted => Reset,
    }
}
/// Deadlines for independent phases.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Timeouts {
    /// REQ to STATUS.
    pub power: Bound,
    /// Trusted manager send and reply, per message.
    pub manager: Bound,
    /// Start to publication of the service table.
    pub boot: Bound,
}
impl Timeouts {
    /// Linux power deadline and firmware management budgets.
    pub const LINUX: Self = Self {
        power: Bound::new(ms(2000), ms(100)),
        manager: Bound::new(ms(2000), ms(1)),
        boot: Bound::new(ms(10000), ms(10)),
    };
}
/// Controller configuration.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Config {
    /// Power and firmware deadlines.
    pub timeouts: Timeouts,
}
impl Config {
    /// Configuration with Linux request timings.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
    };
}
/// One AOC_REQ mapping and its associated firmware memory.
pub struct Controller<M, B> {
    regs: M,
    mem: B,
    cfg: Config,
    state: State,
    directory: Option<Directory>,
    generation: u64,
    control_bound: u64,
    recovery: Option<Progress>,
    heaps: Option<Layout>,
    ipc: usize,
}
const BAD: Error = Error::Invalid(Invalid::State);
const MEMORY: Error = Error::Invalid(Invalid::Memory);
const MANAGER: Error = Error::Device(Fault::Manager);
impl<M: Mmio, B: DmaBuffer> Controller<M, B> {
    /// Check geometry without touching the hardware. The mapping
    /// must be coherent for simultaneous access to adjacent 32-bit counters.
    pub fn new(regs: M, mem: B, cfg: Config) -> Result<Self> {
        if mem.len() < directory::CONTROL
            || !mem.bus_addr().0.is_multiple_of(4)
            || mem.bus_addr().0.checked_add(mem.len() as u64).is_none()
        {
            return Err(MEMORY);
        }
        if [cfg.timeouts.power, cfg.timeouts.manager, cfg.timeouts.boot]
            .iter()
            .any(|b| b.poll.is_zero())
        {
            return Err(Error::Invalid(Invalid::Timing));
        }
        Ok(Self {
            regs,
            mem,
            cfg,
            state: State::Attached,
            directory: None,
            generation: 0,
            control_bound: 0,
            recovery: None,
            heaps: None,
            ipc: 0,
        })
    }
    /// Number of successful boots or handoffs on this controller.
    /// Preserve it across service withdrawal to identify stale bindings.
    pub const fn generation(&self) -> u64 {
        self.generation
    }
    pub(crate) fn claim_control(&mut self, service: Service) -> Result<(hw::BusAddr, usize)> {
        let d = self.live()?;
        for r in [service.up, service.down].into_iter().flatten() {
            d.exclusive(&self.mem, service, r)?;
        }
        if self.control_bound == self.generation {
            return Err(BAD);
        }
        self.control_bound = self.generation;
        Ok((self.mem.bus_addr(), self.mem.len()))
    }
    fn next_generation(&self) -> Result<u64> {
        self.generation.checked_add(1).ok_or(BAD)
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Published control fields. Read status again after a firmware transition.
    pub fn info(&self) -> Option<Info> {
        self.directory.map(|d| d.info)
    }
    /// Reserve the DRAM tail for sensor reports and AAudio. Select the
    /// same layout on every boot that uses this controller. Call before
    /// [Self::stage] or [Self::handoff]. For a handoff, the caller must
    /// know the layout accepted by the running firmware.
    pub fn reserve_heaps(&mut self, remote: u32, sizes: Sizes) -> Result<Layout> {
        if !matches!(self.state, State::Attached | State::Stopped) || self.heaps.is_some() {
            return Err(BAD);
        }
        let plan = Layout::new(self.mem.bus_addr(), self.mem.len(), remote, sizes)?;
        self.heaps = Some(plan);
        Ok(plan)
    }
    /// Previously reserved layout. None for caller-managed memory.
    pub const fn heaps(&self) -> Option<Layout> {
        self.heaps
    }
    fn usable(&self) -> usize {
        self.heaps.map_or(self.mem.len(), Layout::prefix)
    }
    /// Borrow a caller-authorized sensor allocation while online.
    /// Ensure exclusive access to the range. The direct-report protocol
    /// determines when to synchronize its DMA data.
    pub fn sensor(&mut self, offset: usize, len: usize) -> Result<hw::dma::View<'_, B>> {
        self.live()?;
        let area = self.heaps.ok_or(MEMORY)?.window(Area::Sensor);
        if len == 0
            || offset
                .checked_add(len)
                .is_none_or(|end| end > area.buffer.len as usize)
        {
            return Err(Error::Invalid(Invalid::Length));
        }
        hw::dma::View::new(&mut self.mem, area.offset + offset, len).ok_or(MEMORY)
    }
    /// Borrow a mapped, one-way ring. Check for competing service
    /// payloads before lending the window. The service directory must
    /// remain stable for the loan. Discard observations on reset.
    pub fn mapped<'a, H: Barrier + ?Sized>(
        &'a mut self,
        h: &'a H,
        index: u16,
        flow: ipc::cyclic::Flow,
        storage: Storage,
    ) -> Result<Mapped<'a, B, H>> {
        let directory = self.live()?;
        h.fence(Fence::DmaRead);
        let heap = match storage {
            Storage::Service => None,
            Storage::Heap => Some(self.heaps.ok_or(MEMORY)?),
        };
        Mapped::new(
            &mut self.mem,
            h,
            directory,
            index,
            flow,
            self.generation,
            heap,
        )
    }
    fn check_base(&self, ipc: usize) -> Result<()> {
        if !ipc.is_multiple_of(4) || ipc > self.usable() - directory::CONTROL {
            Err(MEMORY)
        } else {
            Ok(())
        }
    }
    fn power(regs: &M, on: bool) -> Result<()> {
        if regs.read(STATUS) == u32::MAX {
            return Err(Error::Gone);
        }
        regs.write(REQ, u32::from(on));
        Ok(())
    }
    async fn request(regs: &M, bound: Bound, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        Self::power(regs, true)?;
        wait::until(h, Wait::Power, bound, || match regs.read(STATUS) {
            0 => None,
            u32::MAX => Some(Err(Error::Gone)),
            _ => Some(Ok(())),
        })
        .await?
    }
    /// Adopt a running service directory without issuing a reset or modifying
    /// the power vote. The caller guarantees this mapping belongs to it.
    pub fn handoff(&mut self, h: &(impl Barrier + Diag + ?Sized), ipc: usize) -> Result<Info> {
        if self.state != State::Attached {
            return Err(BAD);
        }
        self.check_base(ipc)?;
        let d = Directory::parse(&self.mem, h, ipc, self.usable())?;
        self.generation = self.next_generation()?;
        self.ipc = ipc;
        self.directory = Some(d);
        enter(h, &mut self.state, State::Online);
        Ok(d.info)
    }
    /// Stage a compatible superbin in stopped, unloaded memory. The caller
    /// must have exclusive access and the processor must be in reset. Then
    /// submit the separate header and the **physical** base to the GSA loader.
    /// The DMA address of this mapping need not be a physical address.
    pub async fn stage(&mut self, h: &(impl Hal + ?Sized), image: &Image<'_>) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Restarted
        ) {
            return Err(BAD);
        }
        self.check_base(image.ipc())?;
        if image.body().len() > self.usable() {
            return Err(MEMORY);
        }
        enter(h, &mut self.state, State::Pending);
        if let Err(e) = Self::request(&self.regs, self.cfg.timeouts.power, h).await {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.mem.write_bytes(0, image.body());
        self.mem.sync_for_device(0, image.body().len());
        h.fence(Fence::DmaWrite);
        self.ipc = image.ipc();
        enter(h, &mut self.state, State::Staged);
        Ok(())
    }
    async fn boot<P: Packet + ?Sized>(
        &mut self,
        h: &(impl Hal + ?Sized),
        p: &mut P,
        params: &[Parameter],
    ) -> Result<Directory> {
        if manager::command(p, h, Command::Get, self.cfg.timeouts.manager).await? != Status::Loaded
        {
            return Err(MANAGER);
        }
        image::boot_data(&mut self.mem, h, self.ipc, params)?;
        if manager::command(p, h, Command::Start, self.cfg.timeouts.manager).await?
            != Status::Running
        {
            return Err(MANAGER);
        }
        wait::until(h, Wait::Boot, self.cfg.timeouts.boot, || {
            directory::ready(&self.mem, self.ipc).then_some(())
        })
        .await?;
        let dir = Directory::parse(&self.mem, h, self.ipc, self.usable())?;
        Self::power(&self.regs, false)?;
        Ok(dir)
    }
    /// Verify GSA state, publish parameters, start firmware and validate all services.
    /// An interrupted boot leaves the memory reserved. Recover with [Self::stop].
    pub async fn start<P: Packet + ?Sized>(
        &mut self,
        h: &(impl Hal + ?Sized),
        p: &mut P,
        params: &[Parameter],
    ) -> Result<Info> {
        if self.state != State::Staged {
            return Err(BAD);
        }
        if let Some(plan) = self.heaps {
            plan.check(params)?;
        }
        if image::parameter_size(params.len())? > self.usable() - self.ipc {
            return Err(Error::Invalid(Invalid::Parameters));
        }
        let generation = self.next_generation()?;
        enter(h, &mut self.state, State::Pending);
        match self.boot(h, p, params).await {
            Ok(dir) => {
                self.generation = generation;
                self.directory = Some(dir);
                enter(h, &mut self.state, State::Online);
                Ok(dir.info)
            }
            Err(e) => {
                enter(h, &mut self.state, State::Failed);
                Err(e)
            }
        }
    }
    fn live(&self) -> Result<Directory> {
        let dir = self.directory.ok_or(BAD)?;
        if !directory::ready(&self.mem, dir.base) {
            return Err(Error::Device(Fault::Boot));
        }
        Ok(dir)
    }
    fn offset(&self, h: &(impl Barrier + ?Sized)) -> Result<u64> {
        let directory = self.live()?;
        let index = directory.base + directory::CLOCK;
        // system_clock_offset is only four-byte aligned. Keep the
        // bytewise load used by the directory decoder.
        let mut le = [0; 8];
        h.fence(Fence::DmaRead);
        self.mem.sync_for_cpu(index, le.len());
        self.mem.read_bytes(index, &mut le);
        h.fence(Fence::DmaRead);
        Ok(u64::from_le_bytes(le))
    }
    fn measure<T>(
        &self,
        h: &(impl Barrier + ?Sized),
        divider: u32,
        read: impl FnOnce() -> T,
    ) -> Result<(Clock, T)> {
        if divider == 0 {
            return Err(Error::Invalid(Invalid::Timing));
        }
        let first = self.offset(h)?;
        let sample = read();
        if first != self.offset(h)? {
            return Err(Error::Device(Fault::Clock));
        }
        let clock = Clock::new(first, divider).ok_or(Error::Invalid(Invalid::Timing))?;
        Ok((clock, sample))
    }
    /// Refresh the firmware clock relation. The platform supplies its
    /// AP-to-AoC tick divider. Reject an offset change between samples.
    /// linux: aoc.c clock_offset and sys_tick_to_aoc_tick.
    pub fn clock(&self, h: &(impl Barrier + ?Sized), divider: u32) -> Result<Clock> {
        self.measure(h, divider, || ()).map(|(clock, ())| clock)
    }
    /// Bracket a paired architectural-counter and boottime reading
    /// with two fresh clock offset samples. The callback returns the
    /// system counter in ticks followed by boottime in nanoseconds.
    /// Reject apparent epoch crossings. For a known counter wrap,
    /// [`Clock::wrapping`] preserves the Linux unsigned arithmetic.
    /// linux: aoc.c aoc_clock_and_kernel_boottime_show.
    pub fn correlate(
        &self,
        h: &(impl Barrier + ?Sized),
        divider: u32,
        read: impl FnOnce() -> (u64, u64),
    ) -> Result<Stamp> {
        let (clock, (system, host_ns)) = self.measure(h, divider, read)?;
        clock
            .correlate(system, host_ns)
            .ok_or(Error::Device(Fault::Clock))
    }
    /// Look up an endpoint by firmware index.
    pub fn service(&self, index: u16) -> Result<Service> {
        self.live()?.get(&self.mem, index)
    }
    /// Resolve an exact firmware name, without a trailing zero.
    pub fn find(&self, name: &[u8]) -> Result<Service> {
        let dir = self.live()?;
        for i in 0..dir.info.count {
            let s = dir.get(&self.mem, i)?;
            if s.name() == name {
                return Ok(s);
            }
        }
        Err(Error::Invalid(Invalid::Index))
    }
    /// Borrow an endpoint, given the caller's routing of [Service::irq] to
    /// a mailbox window and bit. Opening never consumes a message.
    pub fn open<'a, N: Mmio, H: Barrier + ?Sized>(
        &'a mut self,
        index: u16,
        mailbox: &'a Mailbox<N>,
        bit: u8,
        h: &'a H,
    ) -> Result<Port<'a, B, N, H>> {
        let mask = channel(bit).ok_or(Error::Invalid(Invalid::Channel))?;
        let service = self.service(index)?;
        Ok(Port {
            generation: self.generation,
            service,
            base: self.ipc,
            mem: &mut self.mem,
            mailbox,
            mask,
            h,
        })
    }
    /// Invalidate all services on a watchdog IRQ. The caller captures dumps
    /// and rebinds the manager channel before recovery.
    pub fn watchdog(&mut self, h: &(impl Diag + ?Sized)) {
        if self.state == State::Recovering {
            return;
        }
        self.directory = None;
        enter(h, &mut self.state, State::Failed);
    }
    async fn shutdown<P: Packet + ?Sized>(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &mut P,
    ) -> Result<()> {
        Self::request(&self.regs, self.cfg.timeouts.power, h).await?;
        let b = self.cfg.timeouts.manager;
        let state = manager::command(p, h, Command::Get, b).await?;
        if state == Status::Running
            && manager::command(p, h, Command::Shutdown, b).await? != Status::Loaded
        {
            return Err(MANAGER);
        }
        if state != Status::Inactive {
            manager::unload(p, h, b).await?;
        }
        Ok(())
    }
    /// After a watchdog event, stop and unload through GSA but retain
    /// AOC_REQ for the PCU cycle. May also follow an ordinary stop.
    /// If interrupted during a manager call, rebind that channel before
    /// repeating this method. Use [Self::restart] once it succeeds.
    pub async fn begin_restart<P: Packet + ?Sized>(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &mut P,
        cfg: recovery::Config,
    ) -> Result<()> {
        if !matches!(self.state, State::Failed | State::Pending | State::Stopped) {
            return Err(BAD);
        }
        let progress = Progress::new(cfg)?;
        if self.state != State::Stopped {
            enter(h, &mut self.state, State::Pending);
            if let Err(e) = self.shutdown(h, p).await {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
        }
        self.recovery = Some(progress);
        enter(h, &mut self.state, State::Recovering);
        Ok(())
    }
    /// Current PCU restart step. Successful completion leaves
    /// [State::Restarted] and clears this progress.
    pub fn recovery(&self) -> Option<recovery::Phase> {
        self.recovery.as_ref().map(|r| r.phase)
    }
    /// Complete or resume a PCU reset. `take` removes one notification
    /// from the dedicated ACPM channel and returns false if it is empty.
    /// `set(index, enabled)` must reconcile the actual sensor rail level
    /// with the desired state, returning true only once verified. False
    /// permits an immediate retry. A transport error interrupts the call.
    /// Recover any interrupted provider operation before calling again.
    ///
    /// Retain the same bindings across cancellation. This does not replay
    /// a published reset before its deadline or skip an unfinished dwell.
    /// After the last allowed timeout a late reset acknowledgment can
    /// still finish the cycle. Otherwise obtain a platform reset before
    /// discarding the controller. On success restore the platform IOMMU
    /// before [Self::stage], or release AOC_REQ with [Self::stop].
    pub async fn restart(
        &mut self,
        h: &(impl Hal + ?Sized),
        pcu: &impl Mmio,
        take: impl FnMut() -> core::result::Result<bool, hw::Kind>,
        set: impl AsyncFnMut(u8, bool) -> core::result::Result<bool, hw::Kind>,
    ) -> Result<()> {
        if self.state != State::Recovering {
            return Err(BAD);
        }
        let progress = self.recovery.as_mut().ok_or(BAD)?;
        let regs = &self.regs;
        let bound = self.cfg.timeouts.power;
        progress
            .finish(h, pcu, || Self::request(regs, bound, h), take, set)
            .await?;
        self.recovery = None;
        enter(h, &mut self.state, State::Restarted);
        Ok(())
    }
    /// Invalidate the directory, reset the processor and unload the image.
    /// Use a fresh connection if an earlier transaction was interrupted.
    pub async fn stop<P: Packet + ?Sized>(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &mut P,
    ) -> Result<()> {
        if self.state == State::Stopped {
            return Ok(());
        }
        if self.state == State::Recovering {
            return Err(BAD);
        }
        let unloaded = self.state == State::Restarted;
        self.directory = None;
        enter(h, &mut self.state, State::Pending);
        let r = async {
            if !unloaded {
                self.shutdown(h, p).await?;
            }
            Self::power(&self.regs, false)
        }
        .await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        r
    }
    /// Reclaim the carveout. Stop and unload or confirm a platform reset
    /// before unmapping or reusing the memory.
    pub fn into_buffer(self) -> B {
        self.mem
    }
}
