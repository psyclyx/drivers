//! Setup, messages, locks and crashes.
use crate::fifo::{MESSAGE, filled, has_room, next, sane};
use crate::layout::{
    ENTRY, GLOBAL, GLOBAL_ENTRY, GLOBAL_LEN, HEADER_WORDS, HOST_INFO, Hosts, INDICES, LOCK_TABLE,
    LOCKS_LEN, PAIR_ENTRIES, PAIR_INFO, PAIR_LEN, QUEUE_LEN, QUEUES, REGION, STATUS, pair,
};
use crate::{Bell, Fault, Host, Invalid, Result, Shared, Signal, To, Unsupported, Wait};
use hw::{Barrier, Bound, Diag, Fence, Sleep, wait};

/// `IPCLITE_MAX_GLOBAL_LOCK`.
pub const LOCKS: usize = 256;

/// `enum ipclite_feature_mask`.
const ATOMICS: u64 = 1;
const LOCK_FEATURE: u64 = 1 << 2;
const LOCK_WORDS: u64 = 1 << 3;
/// `IPCMEM_INVALID_HOST`.
const NOBODY: u32 = 0xff;
/// `IPCMEM_GLOBAL_HOST`.
const EVERYBODY: u32 = 0xfe;
/// `IPCMEM_FLAGS_ENABLE_RW_PROTECTION`.
const PROTECTED: u32 = 3;

/// What the device tree says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The processors that take part (`qcom,remote-pid`).
    pub hosts: Hosts,
    /// `major_version` and `minor_version`.
    pub version: (u32, u32),
    /// `feature_mask_high` and `feature_mask_low`.
    pub features: u64,
    /// `global_par_custom_val`, for the clients of the region.
    pub custom: u32,
}

impl Config {
    /// The SM8850's (`/soc/ipclite`).
    pub const CANOE: Self = Self {
        hosts: Hosts::new(&[
            Host::Cam1,
            Host::Gpu,
            Host::Soccp,
            Host::Cdsp,
            Host::Cvp,
            Host::Cam,
        ]),
        version: (1, 0),
        features: 0xf,
        custom: 0x30,
    };
}

/// How far a processor is (`enum ipclite_channel_status`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// It takes no part, or this side is not started.
    Absent,
    /// It has not said yet that it is there.
    Waiting,
    /// It takes messages.
    Ready,
}

/// `INACTIVE`, `IN_PROGRESS` and `ACTIVE` as the memory has them.
const INACTIVE: u32 = 0;
const IN_PROGRESS: u32 = 1;
const ACTIVE: u32 = 2;

/// What an interrupt means.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// Call [`Controller::receive`] until it returns `None`.
    Messages,
    /// The processor has asked whether the memory is ready, and was told.
    Answered,
    /// Nothing to do.
    Nothing,
}

/// The region the clients share.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    /// Where it is in the memory.
    pub offset: usize,
    /// Bytes.
    pub len: usize,
    /// [`Config::custom`].
    pub custom: u32,
}

/// What is left to do after a crash.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use = "a hardware lock may have to be released"]
pub struct Recovered {
    /// The processor held the hardware lock (`hwlocks`). Release it by
    /// force, or nobody gets it again.
    pub release_hwlock: bool,
}

/// The shared memory, seen from the application processors.
#[derive(Debug)]
pub struct Controller<D, B> {
    memory: D,
    bell: B,
    cfg: Config,
    /// Laid out, and not paused.
    up: bool,
    laid_out: bool,
}

/// What a lock holds while `host` has it.
pub(crate) const fn lock_word(host: Host) -> u32 {
    host as u32 + 1
}

const OURS: u32 = lock_word(Host::Apps);

impl<D: Shared, B: Bell> Controller<D, B> {
    /// Touches nothing. The memory has [`Hosts::bytes`] or more.
    pub fn new(memory: D, bell: B, cfg: Config) -> Result<Self> {
        // Without them every atomic access takes the hardware lock, and
        // locks are bit masks. No sources of such a phone are at hand to
        // test against.
        let needed = ATOMICS | LOCK_FEATURE | LOCK_WORDS;
        if cfg.features & needed != needed || cfg.version != (1, 0) {
            return Err(Unsupported::Features(cfg.features).into());
        }
        if memory.len() < cfg.hosts.bytes() || !memory.bus_addr().is_aligned(4096) {
            return Err(Invalid::Memory.into());
        }
        Ok(Self {
            memory,
            bell,
            cfg,
            up: false,
            laid_out: false,
        })
    }

    /// Lay the memory out and tell everybody. All that was in it is lost,
    /// so do this once per boot, and again only after hibernation.
    pub fn start<F: Barrier + ?Sized>(&mut self, b: &F) {
        let len = self.memory.len();
        self.memory.zero(0, len);
        // Nobody may see a table of contents before what it describes.
        b.fence(Fence::DmaWrite);
        let hosts = self.cfg.hosts;
        let count = hosts.pairs();
        let atomics = PAIR_ENTRIES + count * ENTRY;

        let m = &mut self.memory;
        put(m, 8, &[self.cfg.version.0, self.cfg.version.1]);
        m.write_u64_le(16, self.cfg.features);
        put(
            m,
            HEADER_WORDS * 4,
            &[
                HOST_INFO as u32,
                GLOBAL_ENTRY as u32,
                PAIR_INFO as u32,
                PAIR_ENTRIES as u32,
                // Linux leaves the offset of the debug space out too.
                0,
                atomics as u32,
            ],
        );
        put(m, HOST_INFO, &[NOBODY, hosts.0]);
        entry(m, GLOBAL_ENTRY, GLOBAL, GLOBAL_LEN, EVERYBODY, EVERYBODY);
        put(m, PAIR_INFO, &[count as u32, ENTRY as u32]);
        for (i, (first, second)) in hosts.each().enumerate() {
            let (at, own) = (PAIR_ENTRIES + i * ENTRY, first == second);
            entry(m, at, pair(i), PAIR_LEN, first as u32, second as u32);
            // `default_partition_hdr` and `loopback_partition_hdr`. One's
            // messages to itself go through one queue.
            let back = QUEUES[usize::from(!own)] as u32;
            let header = [
                u32::from(own),
                INDICES as u32,
                0xc00,
                QUEUES[0] as u32,
                QUEUE_LEN,
                back,
                QUEUE_LEN,
                INACTIVE,
            ];
            put(m, pair(i), &header);
        }
        let region = [
            0xff,
            REGION as u32,
            (GLOBAL_LEN - REGION) as u32,
            self.cfg.custom,
        ];
        put(m, GLOBAL, &region);
        entry(m, atomics, hosts.locks(), LOCKS_LEN, EVERYBODY, EVERYBODY);
        put(
            m,
            hosts.locks(),
            &[0xfe, LOCK_TABLE as u32, (LOCKS_LEN - LOCK_TABLE) as u32],
        );
        // Linux does this after it has declared the memory ready, and a
        // processor that is quick has its own word overwritten.
        self.announce();
        b.fence(Fence::DmaWrite);
        self.memory.write_u32_le(4, 1);
        // linux: insert_magic_number()
        let sum = (1..HEADER_WORDS).fold(0, |x, i| x ^ self.memory.read_u32_le(i * 4));
        self.memory.write_u32_le(0, !sum);
        self.laid_out = true;
        self.up = true;
        self.tell(b, To::All, Signal::Ready);
    }

    /// Every channel of ours as `ipclite_channel_init()` leaves it.
    fn announce(&mut self) {
        for host in self.remotes() {
            self.memory
                .write_u32_le(self.pair(host) + STATUS, IN_PROGRESS);
        }
        self.memory
            .write_u32_le(self.pair(Host::Apps) + STATUS, ACTIVE);
    }

    fn remotes(&self) -> impl Iterator<Item = Host> + use<D, B> {
        let hosts = self.cfg.hosts;
        let on = move |h: &Host| hosts.contains(*h);
        Host::ALL.into_iter().skip(1).filter(on)
    }

    fn pair(&self, host: Host) -> usize {
        self.cfg.hosts.of_apps(host)
    }

    fn tell<F: Barrier + ?Sized>(&mut self, b: &F, to: To, signal: Signal) {
        b.fence(Fence::DmaWrite);
        self.bell.ring(to, signal);
    }

    fn check(&self, host: Host) -> Result<()> {
        if !self.cfg.hosts.contains(host) {
            Err(Invalid::Host.into())
        } else if !self.up {
            Err(Invalid::Stopped.into())
        } else {
            Ok(())
        }
    }

    // ---- messages --------------------------------------------------------

    /// How far a processor is.
    #[must_use]
    pub fn status(&self, host: Host) -> Status {
        if self.check(host).is_err() {
            return Status::Absent;
        }
        match self.memory.read_u32_le(self.pair(host) + STATUS) {
            ACTIVE => Status::Ready,
            // Linux trusts nothing else either.
            _ => Status::Waiting,
        }
    }

    /// Queue a message and interrupt the processor.
    /// [`Invalid::NotReady`] and [`Invalid::Full`] mean: not now.
    #[inline]
    pub fn send<F: Barrier + ?Sized>(&mut self, b: &F, host: Host, message: u64) -> Result<()> {
        self.check(host)?;
        if self.status(host) != Status::Ready {
            return Err(Invalid::NotReady.into());
        }
        let base = self.pair(host);
        // The lower processor writes the first queue, and that is us.
        let [tail, head] = self.indices(host, base + INDICES)?;
        if !has_room(head, tail) {
            return Err(Invalid::Full.into());
        }
        // The space may be used only once the other side has let go of it.
        b.fence(Fence::Full);
        self.memory
            .write_u64_le(base + QUEUES[0] + head as usize, message);
        b.fence(Fence::DmaWrite);
        self.memory.write_u32_le(base + INDICES + 4, next(head));
        self.tell(b, To::One(host), Signal::Message);
        Ok(())
    }

    /// The next message from a processor. The interrupt is only a hint, so
    /// look until there is none.
    #[inline]
    pub fn receive<F: Barrier + ?Sized>(&mut self, b: &F, host: Host) -> Result<Option<u64>> {
        self.check(host)?;
        let base = self.pair(host);
        let queue = usize::from(host != Host::Apps);
        let at = base + INDICES + queue * 8;
        let [tail, head] = self.indices(host, at)?;
        if filled(head, tail) < MESSAGE {
            return Ok(None);
        }
        b.fence(Fence::DmaRead);
        let message = self
            .memory
            .read_u64_le(base + QUEUES[queue] + tail as usize);
        // The other side may write there again as soon as it sees the index.
        b.fence(Fence::Full);
        self.memory.write_u32_le(at, next(tail));
        Ok(Some(message))
    }

    /// Tail and head. The other side writes one of them.
    fn indices(&self, host: Host, at: usize) -> Result<[u32; 2]> {
        let both = [0, 4].map(|i| self.memory.read_u32_le(at + i));
        if both.into_iter().all(sane) {
            Ok(both)
        } else {
            Err(Fault::Index(host as u8).into())
        }
    }

    /// A processor has raised a signal (`ipclite_intr()`).
    pub fn on_signal<F: Barrier + ?Sized>(
        &mut self,
        b: &F,
        host: Host,
        signal: Signal,
    ) -> Result<Event> {
        self.check(host)?;
        Ok(match signal {
            Signal::Message => Event::Messages,
            Signal::Ready if host != Host::Apps => {
                self.tell(b, To::One(host), Signal::Ready);
                Event::Answered
            }
            // The broadcast reaches this side too.
            _ => Event::Nothing,
        })
    }

    // ---- what the clients share ------------------------------------------

    /// Where the clients' region is.
    #[must_use]
    pub const fn region(&self) -> Region {
        Region {
            offset: GLOBAL + REGION,
            len: GLOBAL_LEN - REGION,
            custom: self.cfg.custom,
        }
    }

    /// The memory, for the owner of the region. The rest is the driver's.
    pub const fn memory(&mut self) -> &mut D {
        &mut self.memory
    }

    fn lock_at(&self, index: usize) -> Result<usize> {
        if index >= LOCKS {
            Err(Invalid::LockIndex.into())
        } else if !self.laid_out {
            Err(Invalid::Stopped.into())
        } else {
            Ok(self.cfg.hosts.locks() + LOCK_TABLE + index * 4)
        }
    }

    /// Take a lock, or see that somebody has it. The others spin on it:
    /// hold it for a few accesses, with interrupts off.
    pub fn try_lock(&self, index: usize) -> Result<bool> {
        let at = self.lock_at(index)?;
        Ok(self.memory.compare_exchange(at, 0, OURS) == 0)
    }

    /// Take a lock within `bound` (`ipclite_global_spin_lock_timeout()`).
    /// Dropping the future leaves nothing taken.
    pub async fn lock<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        index: usize,
        bound: Bound,
    ) -> Result<()> {
        let at = self.lock_at(index)?;
        let taken = || (self.memory.compare_exchange(at, 0, OURS) == 0).then_some(());
        wait::until(hal, Wait::Lock, bound, taken).await?;
        Ok(())
    }

    /// Give a lock back. What was written under it is visible to the next
    /// owner: the exchange is fully ordered.
    pub fn unlock(&self, index: usize) -> Result<()> {
        let at = self.lock_at(index)?;
        if self.memory.compare_exchange(at, OURS, 0) == OURS {
            Ok(())
        } else {
            Err(Invalid::NotOwner.into())
        }
    }

    // ---- crashes and sleep -----------------------------------------------

    /// A processor has crashed and is in reset (`ipclite_recover()`). Its
    /// queues are emptied, its locks freed, and the others told. Messages it
    /// had not taken are lost, and so are those it had sent and nobody has
    /// received. [`send`](Self::send) works again once it is back.
    pub fn recover<F: Barrier + ?Sized>(&mut self, b: &F, host: Host) -> Result<Recovered> {
        self.check(host)?;
        if host == Host::Apps {
            return Err(Invalid::Host.into());
        }
        let release_hwlock = self.memory.read_u32_le(HOST_INFO) == host as u32;
        if release_hwlock {
            self.memory.write_u32_le(HOST_INFO, NOBODY);
        }
        for (i, (first, second)) in self.cfg.hosts.each().enumerate() {
            if first == host || second == host {
                self.memory.write_u32_le(pair(i) + STATUS, INACTIVE);
            }
        }
        b.fence(Fence::Full);
        let base = self.pair(host);
        // Our half: where we write, and where we read. The other half is
        // the processor's, which resets it when it comes back.
        self.memory.write_u32_le(base + INDICES + 4, 0);
        self.memory.write_u32_le(base + INDICES + 8, 0);
        b.fence(Fence::DmaWrite);
        // By addition, so that it does not matter who is first.
        self.memory.fetch_add(base + STATUS, 1);
        // linux: ipclite_global_spin_bust(), which synx calls for each.
        for index in 0..LOCKS {
            let at = self.lock_at(index)?;
            self.memory.compare_exchange(at, lock_word(host), 0);
        }
        for other in self.remotes().filter(|h| *h != host) {
            if self.status(other) == Status::Ready {
                self.tell(b, To::One(other), Signal::Crash);
            }
        }
        Ok(Recovered { release_hwlock })
    }

    /// The system goes into deep sleep. Nothing is sent or received until
    /// [`resume`](Self::resume).
    pub const fn pause(&mut self) {
        self.up = false;
    }

    /// It is back, and so is the memory, but all the others start afresh
    /// (`ipclite_driver_resume()`): queues are empty and locks free. The
    /// clients' region is as it was.
    pub fn resume<F: Barrier + ?Sized>(&mut self, b: &F) -> Result<()> {
        if !self.laid_out || self.up {
            return Err(Invalid::Stopped.into());
        }
        for i in 0..self.cfg.hosts.pairs() {
            self.memory.write_u32_le(pair(i) + STATUS, INACTIVE);
        }
        b.fence(Fence::Full);
        let both = self.pair(Host::Apps) + INDICES;
        put(&mut self.memory, both, &[0, 0]);
        for host in self.remotes() {
            let at = self.pair(host) + INDICES;
            self.memory.write_u32_le(at + 4, 0);
            self.memory.write_u32_le(at + 8, 0);
        }
        let locks = self.lock_at(0)?;
        self.memory.zero(locks, LOCKS * 4);
        b.fence(Fence::DmaWrite);
        self.announce();
        self.up = true;
        self.tell(b, To::All, Signal::Ready);
        Ok(())
    }

    /// The memory and the bell. The others must be down.
    pub fn into_parts(self) -> (D, B) {
        (self.memory, self.bell)
    }
}

fn put<D: Shared>(m: &mut D, at: usize, words: &[u32]) {
    for (i, w) in words.iter().enumerate() {
        m.write_u32_le(at + i * 4, *w);
    }
}

/// `struct ipcmem_partition_entry`.
fn entry<D: Shared>(m: &mut D, at: usize, base: usize, len: usize, first: u32, second: u32) {
    let words = [base as u32, len as u32, PROTECTED, first, second];
    put(m, at, &words);
}

const _: () = assert!(Config::CANOE.hosts.bytes() <= 0x20_0000);
