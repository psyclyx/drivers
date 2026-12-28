//! Serialized access to firmware-owned SMEM metadata.
use crate::{
    Error, Info, Invalid, Item, Result, Target, View,
    layout::{HOSTS, Layout},
    lock::Mutex,
};
use hw::{
    Bound, Diag, DmaBuffer, Hal, Mmio,
    lifecycle::enter,
    time::{ms, us},
};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Resources supplied.
    Attached,
    /// Bootloader directory validated.
    Ready,
    /// Client access quiesced, local directory dropped.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Ready => Running,
        Stopped => Stopped,
    }
}
/// SMEM wait bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Wait for the remote hardware lock.
    pub mutex: Bound,
}

impl Timeouts {
    /// linux: smem.c HWSPINLOCK_TIMEOUT in milliseconds.
    pub const LINUX: Self = Self {
        mutex: Bound::new(ms(1000), us(50)),
    };
}
/// Local processor identity and deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Local SMEM host number.
    pub host: u16,
    /// Nonzero TCSR owner code.
    pub owner: u32,
    /// Lock acquisition bound.
    pub timeouts: Timeouts,
}

impl Config {
    /// SMEM_HOST_APPS and QCOM_MUTEX_APPS_PROC_ID.
    pub const APPS: Self = Self {
        host: 0,
        owner: 1,
        timeouts: Timeouts::LINUX,
    };
}
/// A coherent shared-memory mapping and dedicated metadata lock.
pub struct Controller<M, B> {
    memory: B,
    lock: Mutex<M>,
    local: u16,
    layout: Option<Layout>,
    state: State,
}
const BAD: Error = Error::Invalid(Invalid::State);
impl<M: Mmio, B: DmaBuffer> Controller<M, B> {
    /// Supply one TCSR mutex register and the primary SMEM mapping. The
    /// physical lock index and mapped memory come from the platform.
    pub fn new(m: M, memory: B, cfg: Config) -> Result<Self> {
        if usize::from(cfg.host) >= HOSTS {
            return Err(Error::Invalid(Invalid::Config));
        }
        if memory.len() < 4096 + 208
            || memory.len() > u32::MAX as usize
            || !memory.len().is_multiple_of(4)
            || !memory.bus_addr().is_aligned(4)
            || memory
                .bus_addr()
                .0
                .checked_add(memory.len() as u64)
                .is_none()
        {
            return Err(Error::Invalid(Invalid::Memory));
        }
        Ok(Self {
            memory,
            lock: Mutex::new(m, cfg.owner, cfg.timeouts.mutex)?,
            local: cfg.host,
            layout: None,
            state: State::Attached,
        })
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Published SBL format and item count when active.
    pub fn info(&self) -> Option<Info> {
        self.layout.as_ref().map(|d| d.info)
    }
    /// Discover the global and private partitions with the mutex held.
    pub async fn start(&mut self, h: &(impl Hal + ?Sized)) -> Result<Info> {
        if self.state == State::Ready {
            return Err(BAD);
        }
        let layout = self
            .lock
            .transaction(h, || Layout::parse(&self.memory, self.local))
            .await?;
        let info = layout.info;
        self.layout = Some(layout);
        enter(h, &mut self.state, State::Ready);
        Ok(info)
    }
    /// Return an existing item, or None when a remote has yet to create it.
    pub async fn get(
        &mut self,
        h: &(impl Hal + ?Sized),
        target: Target,
        id: u16,
    ) -> Result<Option<Item>> {
        let layout = self.layout.as_ref().ok_or(BAD)?;
        self.lock
            .transaction(h, || layout.get(&self.memory, target, id))
            .await
    }
    async fn create(
        &mut self,
        h: &(impl Hal + ?Sized),
        target: Target,
        id: u16,
        size: usize,
        ensure: bool,
    ) -> Result<Item> {
        let layout = self.layout.as_ref().ok_or(BAD)?;
        self.lock
            .transaction(h, || {
                layout.allocate(&mut self.memory, h, target, id, size, ensure)
            })
            .await
    }
    /// Append a zeroed uncached item. Reject fixed IDs and duplicates.
    pub async fn allocate(
        &mut self,
        h: &(impl Hal + ?Sized),
        target: Target,
        id: u16,
        size: usize,
    ) -> Result<Item> {
        self.create(h, target, id, size, false).await
    }
    /// Return a matching allocation or create it. Never clear or resize an
    /// existing item, which may already be in use by the peer.
    pub async fn ensure(
        &mut self,
        h: &(impl Hal + ?Sized),
        target: Target,
        id: u16,
        size: usize,
    ) -> Result<Item> {
        self.create(h, target, id, size, true).await
    }
    /// Current gap between the two heaps, including space needed for any
    /// further allocation headers.
    pub async fn free_space(&mut self, h: &(impl Hal + ?Sized), target: Target) -> Result<usize> {
        let layout = self.layout.as_ref().ok_or(BAD)?;
        self.lock
            .transaction(h, || layout.free(&self.memory, target))
            .await
    }
    /// Release the metadata lock if a crashed remote processor still holds
    /// it. Halt the processor first. Metadata it was changing is checked
    /// again by the next lookup.
    /// linux: qcom_smem_bust_hwspin_lock_by_host, where the owner is the
    /// host number plus one.
    pub fn bust(&mut self, h: &(impl Diag + hw::Barrier + ?Sized), host: u16) -> Result<bool> {
        if host == self.local || usize::from(host) >= HOSTS {
            return Err(Error::Invalid(Invalid::Host));
        }
        self.lock.bust(h, u32::from(host) + 1)
    }
    /// Borrow a single item for data-plane access without a metadata lock.
    #[inline]
    pub fn view(&mut self, item: Item) -> Result<View<'_, B>> {
        item.view(self.memory()?)
    }
    /// Lend this mapping to a client using multiple SMEM items. Only the
    /// payload ranges of previously obtained items may be modified.
    #[inline]
    pub fn memory(&mut self) -> Result<&mut B> {
        if self.state != State::Ready {
            return Err(BAD);
        }
        Ok(&mut self.memory)
    }
    /// Forget the cached partition directory after clients are quiesced.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) {
        self.layout = None;
        enter(h, &mut self.state, State::Stopped);
    }
    /// Return the original mapping after client shutdown.
    pub fn into_buffer(self) -> B {
        self.memory
    }
}
