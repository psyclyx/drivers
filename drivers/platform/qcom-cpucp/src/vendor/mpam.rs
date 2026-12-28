//! Memory partitions (MPAM) of the CPU caches, the bus and the system
//! cache. CPUCP programs the hardware and copies the monitors to shared
//! memory. linux: drivers/soc/qcom/mpam/.
use super::{Algorithm, Param, Vendor};
use crate::{Error, Fault, Invalid, Result, Unsupported, Wait};
use hw::{Barrier, Bound, Diag, Fence, Mmio, Reg, Sleep, time::ms, time::us, wait};

/// `MPAMEXTN`: CPU caches and bus. linux: mpam.c.
pub const PARTITIONS: Algorithm = Algorithm(0x4d50_414d_4558_544e);
/// `SLCMPAM`: the system cache. linux: mpam_msc_slc.c.
pub const SYSTEM_CACHE: Algorithm = Algorithm(0x53_4c43_4d50_414d);
/// Wait for steady monitors. Linux looks 5000 times without a pause.
pub const LINUX: Bound = Bound::new(ms(10), us(5));
/// Monitors of a CPU cache that the CPUs may use. linux: `MONITOR_MAX`.
pub const MONITORS: u32 = 12;

/// What a partition gets of a CPU cache.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Partition {
    /// Most capacity, in the unit of the firmware.
    pub capacity: u32,
    /// Mask of the portions it may fill.
    pub portions: u32,
    /// Priority downstream.
    pub priority: u32,
    /// Its partition in the system cache.
    pub slice: u32,
}
impl Partition {
    /// The least a partition can have. The hardware needs one portion.
    /// linux: `cpu_mpam_set_param()`.
    pub const fn least(self) -> Self {
        Self {
            capacity: 0,
            portions: 1,
            ..self
        }
    }
}
/// What a monitor of a CPU cache counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Counts {
    /// Bytes to and from memory.
    Bandwidth = 1,
    /// Space in the cache.
    Capacity = 2,
}
/// Setting of a client in the system cache. Which numbers a client takes is
/// up to the firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gear(pub u32);
/// A monitor of the system cache.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Watch {
    /// Cache lines in use.
    Lines,
    /// Read misses.
    Misses,
    /// Bytes at the front.
    Front,
    /// Bytes to memory.
    Back,
    /// Bytes at the front of all clients.
    TotalFront,
    /// Bytes to memory of all clients.
    TotalBack,
}
/// A partition of a client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Client {
    /// The client.
    pub id: u16,
    /// Its partition, from zero.
    pub part: u16,
}
// linux: struct msc_query, with type SLC and class CACHE_TYPE. The phone has
// one system cache, index 0.
const fn query(c: Client) -> [u32; 2] {
    [2 << 16, c.part as u32 | (c.id as u32) << 16]
}
const fn with(c: Client, v: u32) -> [u32; 3] {
    let [a, b] = query(c);
    [a, b, v]
}

/// Layout of the monitor memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Layout {
    V0,
    V0_3,
    V1,
}
impl Layout {
    const fn new(version: u32) -> Result<Self> {
        match version {
            0 => Ok(Self::V0),
            3 => Ok(Self::V0_3),
            0x1_0000 => Ok(Self::V1),
            v => Err(Error::Unsupported(Unsupported::Version(v))),
        }
    }
    // First entry and bytes of an entry.
    const fn entries(self) -> (usize, usize) {
        match self {
            Self::V0 => (8, 32),
            Self::V0_3 => (24, 88),
            Self::V1 => (24, 40),
        }
    }
    const fn time(self) -> usize {
        match self {
            Self::V0 => 168,
            _ => 8,
        }
    }
}
/// The system cache as [`Vendor::start_system_cache`] found it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SystemCache {
    layout: Layout,
    parts: usize,
    /// Monitors for lines, misses, front and back. Zero when the firmware
    /// does not say.
    pub monitors: [u32; 4],
}
impl SystemCache {
    /// Partitions of all clients.
    pub const fn parts(&self) -> usize {
        self.parts
    }
    // Index of the sums. linux: slc_mon_stats_read().
    const fn total(&self) -> Option<usize> {
        match self.layout {
            Layout::V0 => None,
            Layout::V0_3 => self.parts.checked_sub(1),
            Layout::V1 => Some(self.parts),
        }
    }
    // Whether all entries are inside of `bytes`.
    pub(crate) const fn fits(&self, bytes: usize) -> bool {
        let (first, size) = self.layout.entries();
        let n = match self.total() {
            Some(t) if t >= self.parts => t + 1,
            _ => self.parts,
        };
        match n.checked_mul(size) {
            Some(all) => all <= bytes.saturating_sub(first),
            None => false,
        }
    }
    /// Read the monitors of a client, or the sums. A monitor that is off
    /// is `None`.
    pub async fn read<H: Sleep + Diag + Barrier>(
        &self,
        hal: &H,
        m: &impl Mmio,
        bound: Bound,
        who: Option<Client>,
    ) -> Result<Usage> {
        let (first, size) = self.layout.entries();
        let index = match who {
            None => self.total(),
            Some(c) => (0..self.parts).find(|i| {
                let at = first + i * size;
                m.read(word(at)) == u32::from(c.id) && m.read(word(at + 4)) == u32::from(c.part)
            }),
        };
        let Some(index) = index else {
            // An absent device matches no client.
            return Err(if m.read(word(4)) == u32::MAX {
                Error::Gone
            } else {
                Invalid::Monitor(who.map_or(0, |c| u32::from(c.id))).into()
            });
        };
        let at = first + index * size;
        let layout = self.layout;
        steady(hal, m, bound, || {
            let long = |o: usize| m.read(double(at + o));
            let on = match layout {
                // Each monitor has its own switch.
                Layout::V0 => {
                    let lines = m.read(word(at + 12)) != 0;
                    let misses = m.read(word(at + 28)) != 0;
                    u32::from(lines) | u32::from(misses) << 1
                }
                _ => m.read(word(at + 8)) >> 16,
            };
            let lines = match layout {
                Layout::V0 => m.read(word(at + 8)),
                _ => m.read(word(at + 12)),
            };
            let (front, back) = match layout {
                Layout::V0 => (0, 0),
                Layout::V0_3 => (
                    long(24).wrapping_add(long(32)),
                    long(40).wrapping_add(long(48)),
                ),
                Layout::V1 => (long(24), long(32)),
            };
            let on = |bit: u32| on >> bit & 1 != 0;
            Usage {
                time: m.read(double(layout.time())),
                lines: on(0).then_some(lines),
                misses: on(1).then(|| long(16)),
                front: on(2).then_some(front),
                back: on(3).then_some(back),
            }
        })
        .await
    }
}
/// What a client of the system cache used since its monitors started.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Usage {
    /// When the firmware read the monitors, in its own unit.
    pub time: u64,
    /// Cache lines.
    pub lines: Option<u32>,
    /// Read misses.
    pub misses: Option<u64>,
    /// Bytes at the front.
    pub front: Option<u64>,
    /// Bytes to memory.
    pub back: Option<u64>,
}
/// Monitor values of a CPU cache or a client of the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// When the firmware read the monitors, in its own unit.
    pub time: u64,
    /// Space in the cache. Zero for the bus.
    pub capacity: u32,
    /// Bytes.
    pub bytes: u64,
}
const fn word(at: usize) -> Reg<u32> {
    Reg::new(at)
}
const fn double(at: usize) -> Reg<u64> {
    Reg::new(at)
}
// The firmware makes the first word odd while it writes.
async fn steady<H: Sleep + Diag + Barrier, T>(
    hal: &H,
    m: &impl Mmio,
    bound: Bound,
    read: impl Fn() -> T,
) -> Result<T> {
    if !bound.is_paced() {
        return Err(Invalid::Timing.into());
    }
    let look = || {
        let before = m.read(word(0));
        if !before.is_multiple_of(2) {
            // All ones is odd too. The next word has the block number.
            let gone = before == u32::MAX && m.read(word(4)) == u32::MAX;
            return gone.then_some(Err(Error::Gone));
        }
        hal.fence(Fence::DmaRead);
        let v = read();
        hal.fence(Fence::DmaRead);
        (m.read(word(0)) == before).then_some(Ok(v))
    };
    wait::until(hal, Wait::Counters, bound, look).await?
}
/// Read a monitor of a CPU cache. `m` has one block for each cache.
/// linux: `cpu_mpam_monitor_data_show()`, struct `monitors_value`.
pub async fn cache_sample<H: Sleep + Diag + Barrier>(
    hal: &H,
    m: &impl Mmio,
    bound: Bound,
    cache: u32,
    monitor: u32,
) -> Result<Sample> {
    // Three blocks fit in the memory of the phone.
    if cache > 2 || monitor >= MONITORS {
        return Err(Invalid::Monitor(monitor).into());
    }
    let m = m.window(cache as usize * 336);
    let i = monitor as usize;
    steady(hal, &m, bound, || Sample {
        time: m.read(double(328)),
        capacity: m.read(word(72 + 4 * i)),
        bytes: m.read(double(200 + 8 * i)),
    })
    .await
}
/// Read the monitor of a bus client, by its place in the device tree.
/// `version` is from [`Vendor::mpam_version`]. linux:
/// `platform_mpam_monitor_data_show()`, union `platform_monitor_value`.
pub async fn bus_sample<H: Sleep + Diag + Barrier>(
    hal: &H,
    m: &impl Mmio,
    bound: Bound,
    version: u32,
    index: u32,
) -> Result<Sample> {
    if index >= 32 {
        return Err(Invalid::Monitor(index).into());
    }
    let wide = version >= 0x1_0002;
    let m = m.window(index as usize * if wide { 32 } else { 24 });
    steady(hal, &m, bound, || {
        let (time, bytes) = if wide {
            (m.read(double(24)), m.read(double(16)))
        } else {
            (m.read(double(16)), u64::from(m.read(word(12))))
        };
        Sample {
            time,
            capacity: 0,
            bytes,
        }
    })
    .await
}

impl<M: Mmio, T: Mmio> Vendor<M, T> {
    /// Version of the partitions in the firmware.
    pub async fn mpam_version<H: Sleep + Diag>(&mut self, hal: &H) -> Result<u32> {
        let [v] = self.get(hal, &Param::new(PARTITIONS, 1, [])).await?;
        Ok(v)
    }
    /// Set a partition of a CPU cache. `id` is the number in the MPAM
    /// registers. Linux leaves the first 16 to others.
    /// linux: struct `mpam_set_cache_partition`.
    pub async fn set_partition<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        cache: u32,
        id: u32,
        p: &Partition,
    ) -> Result<()> {
        if p.portions == 0 {
            return Err(Invalid::Portions.into());
        }
        // Mode 6 sets all of them.
        let words = [id, p.capacity, p.portions, p.priority, 6, 0, cache, p.slice];
        self.set(hal, &Param::new(PARTITIONS, 1, words)).await
    }
    /// Read a partition of a CPU cache.
    pub async fn partition<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        cache: u32,
        id: u32,
    ) -> Result<Partition> {
        let p = Param::new(PARTITIONS, 2, [cache, id]);
        let [portions, capacity, priority, slice] = self.get(hal, &p).await?;
        Ok(Partition {
            capacity,
            portions,
            priority,
            slice,
        })
    }
    /// Let a monitor of a CPU cache count for a partition, or stop it.
    pub async fn watch_partition<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        (cache, monitor): (u32, u32),
        id: u32,
        what: Counts,
        on: bool,
    ) -> Result<()> {
        if monitor >= MONITORS {
            return Err(Invalid::Monitor(monitor).into());
        }
        let words = [cache, id, monitor, what as u32, u32::from(on), 0];
        self.set(hal, &Param::new(PARTITIONS, 2, words)).await
    }
    /// Set the bandwidth gear of a client of the bus.
    pub async fn set_bus_gear<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        (msc, client): (u32, u32),
        gear: u32,
    ) -> Result<()> {
        let p = Param::new(PARTITIONS, 4, [msc, client, gear, 0, 0]);
        self.set(hal, &p).await
    }
    /// Read it.
    pub async fn bus_gear<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        (msc, client): (u32, u32),
    ) -> Result<u32> {
        let p = Param::new(PARTITIONS, 3, [msc, client]);
        let [gear] = self.get(hal, &p).await?;
        Ok(gear)
    }
    /// Start or stop the monitor of a client of the bus. Linux leaves the
    /// monitor number and type unset, here they are zero.
    pub async fn watch_bus<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        (msc, client): (u32, u32),
        on: bool,
    ) -> Result<()> {
        let words = [msc, client, 0, 0, u32::from(on), 0];
        self.set(hal, &Param::new(PARTITIONS, 5, words)).await
    }

    async fn switch<H: Sleep + Diag>(&mut self, hal: &H, v: u32) -> Result<()> {
        let words = with(Client { id: 0, part: 0 }, v);
        self.set(hal, &Param::new(SYSTEM_CACHE, 4, words)).await
    }
    /// Start the monitors of the system cache. `m` is their memory of
    /// `bytes` bytes, and `msc` the block number that has to be in it.
    /// linux: `mpam_msc_slc_probe()`, `slc_client_info_read()`.
    pub async fn start_system_cache<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        m: &impl Mmio,
        bytes: usize,
        msc: u16,
    ) -> Result<SystemCache> {
        let any = query(Client { id: 0, part: 0 });
        // The first firmware does not know the question.
        let version = match self.get(hal, &Param::new(SYSTEM_CACHE, 4, any)).await {
            Ok([v]) => v,
            Err(Error::Device(Fault::Refused(_))) => 0,
            Err(e) => return Err(e),
        };
        let layout = Layout::new(version)?;
        let first = if layout == Layout::V0 { 1 } else { 2 };
        self.switch(hal, first).await?;
        let r = self.clients(hal, m, layout, msc).await;
        let r = r.and_then(|c| {
            if c.fits(bytes) {
                Ok(c)
            } else {
                Err(Fault::Reply.into())
            }
        });
        match r {
            Ok(c) if layout == Layout::V0 => Ok(c),
            Ok(c) => self.switch(hal, 3).await.map(|()| c),
            Err(Error::Gone) => Err(Error::Gone),
            // The first error says more than one of the stop.
            Err(e) => self.stop_system_cache(hal).await.and(Err(e)),
        }
    }
    async fn clients<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        m: &impl Mmio,
        layout: Layout,
        msc: u16,
    ) -> Result<SystemCache> {
        match m.read(word(4)) {
            u32::MAX => return Err(Error::Gone),
            v if v as u16 != msc => return Err(Fault::Reply.into()),
            _ => (),
        }
        if layout == Layout::V0 {
            // linux: SLC_NUM_PARTIDS.
            return Ok(SystemCache {
                layout,
                parts: 5,
                monitors: [0; 4],
            });
        }
        // Until the last step the memory has a list of the clients.
        let n = m.read(word(24));
        let monitors = [28, 32, 36, 40].map(|at| m.read(word(at)));
        if n == u32::MAX {
            return Err(Error::Gone);
        }
        if n == 0 || n > 32 {
            return Err(Fault::Reply.into());
        }
        let mut parts = 0;
        for id in 0..n as u16 {
            match self.client_parts(hal, id).await {
                Ok(n) => parts += usize::from(n),
                Err(Error::Device(Fault::Refused(_))) => (),
                Err(e) => return Err(e),
            }
        }
        Ok(SystemCache {
            layout,
            parts,
            monitors,
        })
    }
    /// How many partitions a client of the system cache has.
    pub async fn client_parts<H: Sleep + Diag>(&mut self, hal: &H, id: u16) -> Result<u16> {
        let p = Param::new(SYSTEM_CACHE, 1, query(Client { id, part: 0 }));
        let [v] = self.get(hal, &p).await?;
        // linux: SLC_INVALID_PARTID.
        Ok(match (v >> 16) as u16 {
            u16::MAX => 0,
            n => n,
        })
    }
    /// Stop the monitors of the system cache.
    pub async fn stop_system_cache<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        self.switch(hal, 0).await
    }
    /// Set the gear of a client.
    pub async fn set_gear<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        who: Client,
        gear: Gear,
    ) -> Result<()> {
        let p = Param::new(SYSTEM_CACHE, 1, with(who, gear.0));
        self.set(hal, &p).await
    }
    /// Read it.
    pub async fn gear<H: Sleep + Diag>(&mut self, hal: &H, who: Client) -> Result<Gear> {
        let p = Param::new(SYSTEM_CACHE, 3, query(who));
        let [v] = self.get(hal, &p).await?;
        Ok(Gear(v))
    }
    /// Back to the gear of the firmware. Linux sends a gear here too.
    pub async fn reset_gear<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        who: Client,
        gear: Gear,
    ) -> Result<()> {
        let p = Param::new(SYSTEM_CACHE, 2, with(who, gear.0));
        self.set(hal, &p).await
    }
    /// Start or stop a monitor. There are only [`SystemCache::monitors`] of
    /// each kind. With firmware 0.3 the bytes need the QDSS clock on, and
    /// they exist only for partition 0.
    /// linux: `slc_mon_config()`.
    pub async fn watch<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        cache: &SystemCache,
        who: Client,
        what: Watch,
        on: bool,
    ) -> Result<()> {
        let bytes = !matches!(what, Watch::Lines | Watch::Misses);
        let single = matches!(what, Watch::Front | Watch::Back);
        let missing = match cache.layout {
            Layout::V0 => bytes,
            Layout::V0_3 => single && who.part != 0,
            Layout::V1 => false,
        };
        if missing {
            return Err(Unsupported::Monitor(who.id).into());
        }
        if cache.layout != Layout::V0 && (single || !bytes) {
            let p = Param::new(SYSTEM_CACHE, 2, query(who));
            let [_, _, _, support] = self.get(hal, &p).await?;
            if support >> what as u32 & 1 == 0 {
                return Err(Unsupported::Monitor(who.id).into());
            }
        }
        let [a, b] = query(who);
        let words = [a, b, what as u32, u32::from(on)];
        self.set(hal, &Param::new(SYSTEM_CACHE, 3, words)).await
    }
}
#[cfg(kani)]
impl SystemCache {
    pub(crate) const fn any(version: u32, parts: usize) -> Result<Self> {
        match Layout::new(version) {
            Ok(layout) => Ok(Self {
                layout,
                parts,
                monitors: [0; 4],
            }),
            Err(e) => Err(e),
        }
    }
    pub(crate) const fn end(&self, index: usize) -> usize {
        let (first, size) = self.layout.entries();
        first + (index + 1) * size
    }
    pub(crate) const fn sums(&self) -> Option<usize> {
        self.total()
    }
}
