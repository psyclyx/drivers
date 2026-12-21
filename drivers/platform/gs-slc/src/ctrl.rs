//! Generation-checked system cache partitions and resize notifications.
use crate::{
    Error, Fault, Invalid, Result,
    wire::{Config, Granule, PARTITIONS, Version, command, issue, split},
};
use hw::lifecycle::enter;
use hw::{Diag, Sleep};
use ipc::Rpc;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Before discovery.
    Attached,
    /// Reading version.
    Starting,
    /// Allocations accepted.
    Running,
    /// Pending ownership transaction.
    Changing,
    /// Firmware state uncertain.
    Failed,
    /// No allocations outstanding.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Changing => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// One physical partition and allocation generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Partition {
    id: u8,
    serial: u64,
}
impl Partition {
    /// Physical cache ID.
    pub const fn id(self) -> u8 {
        self.id
    }
}
#[derive(Clone, Copy)]
struct Slot {
    handle: Partition,
    cfg: Config,
    enabled: bool,
    bytes: u64,
}
/// One PT_CHECK completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Resize {
    /// Physical partition.
    pub id: u8,
    /// Owner, absent for a late notification after release.
    pub partition: Option<Partition>,
    /// New capacity in bytes.
    pub bytes: u64,
}

/// One ACPM partition manager.
pub struct Controller {
    slots: [Option<Slot>; PARTITIONS],
    granule: Granule,
    serial: u64,
    state: State,
}
impl Controller {
    /// Attach without claiming resources.
    pub const fn new(granule: Granule) -> Self {
        Self {
            slots: [None; PARTITIONS],
            granule,
            serial: 0,
            state: State::Attached,
        }
    }
    /// Lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    /// Validate firmware version without changing existing partitions.
    pub async fn start<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Version> {
        if matches!(self.state, State::Changing | State::Failed | State::Running) {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        let result = issue(b, h, command(0xd005, 0, 0))
            .await
            .and_then(|r| Version::parse(r[1]));
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Attached
            },
        );
        result
    }
    fn get(&self, key: Partition) -> Result<Slot> {
        self.running()?;
        self.slots[usize::from(key.id)]
            .filter(|s| s.handle == key)
            .ok_or(Error::Invalid(Invalid::Handle))
    }
    /// Current configuration, including the full PBHA.
    pub fn config(&self, key: Partition) -> Result<Config> {
        Ok(self.get(key)?.cfg)
    }
    /// Last capacity reported by firmware via PT_CHECK.
    pub fn size(&self, key: Partition) -> Result<u64> {
        Ok(self.get(key)?.bytes)
    }
    /// Whether the client has requested a nonzero allocation.
    pub fn enabled(&self, key: Partition) -> Result<bool> {
        Ok(self.get(key)?.enabled)
    }
    async fn change<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cmd: [u32; 8],
    ) -> Result<u32> {
        self.running()?;
        enter(h, &mut self.state, State::Changing);
        let result = issue(b, h, cmd).await.map(|r| r[1]);
        let next = match result {
            Ok(_) | Err(Error::Device(Fault::Status(_))) => State::Running,
            Err(_) => State::Failed,
        };
        enter(h, &mut self.state, next);
        result
    }
    /// Reserve a partition without consuming cache ways.
    pub async fn allocate<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cfg: Config,
    ) -> Result<Partition> {
        let data = self.change(b, h, cfg.allocate()?).await?;
        let (id, _) = split(data).inspect_err(|_| enter(h, &mut self.state, State::Failed))?;
        let entry = &mut self.slots[usize::from(id)];
        if entry.is_some() {
            enter(h, &mut self.state, State::Failed);
            return Err(Error::Device(Fault::Duplicate(u32::from(id))));
        }
        self.serial = self.serial.wrapping_add(1);
        let handle = Partition {
            id,
            serial: self.serial,
        };
        *entry = Some(Slot {
            handle,
            cfg,
            enabled: false,
            bytes: 0,
        });
        Ok(handle)
    }
    async fn resize<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        key: Partition,
        cfg: Config,
        enabled: bool,
    ) -> Result<()> {
        let slot = self.get(key)?;
        if slot.cfg.pbha != cfg.pbha || slot.cfg.priority != cfg.priority {
            return Err(Error::Invalid(Invalid::Attribute));
        }
        self.change(b, h, cfg.resize(key.id, enabled)?).await?;
        self.slots[usize::from(key.id)] = Some(Slot {
            cfg,
            enabled,
            ..slot
        });
        Ok(())
    }
    /// Request the partition's configured list of sizes.
    pub async fn enable<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        key: Partition,
    ) -> Result<()> {
        let cfg = self.get(key)?.cfg;
        self.resize(b, h, key, cfg, true).await
    }
    /// Request zero capacity without releasing the physical ID.
    pub async fn disable<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        key: Partition,
    ) -> Result<()> {
        let cfg = self.get(key)?.cfg;
        self.resize(b, h, key, cfg, false).await
    }
    /// Switch an allocation to a different virtual partition or size set,
    /// leaving its memory attribute and allocation priority unchanged.
    pub async fn mutate<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        key: Partition,
        cfg: Config,
    ) -> Result<()> {
        self.resize(b, h, key, cfg, true).await
    }
    /// Free the ID after quiescing the client. Drain any pending resize
    /// notifications before reusing the same hardware ID.
    pub async fn free<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        key: Partition,
    ) -> Result<()> {
        self.get(key)?;
        self.change(b, h, command(0xd002, u32::from(key.id), 0))
            .await?;
        self.slots[usize::from(key.id)] = None;
        Ok(())
    }
    /// Consume one notification. A zero response means the queue is empty.
    pub async fn check<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Option<Resize>> {
        self.running()?;
        let data = issue(b, h, command(0xd003, 0, 0)).await?[1];
        if data == 0 {
            return Ok(None);
        }
        let (id, units) = split(data)?;
        let bytes = self.granule.bytes(units);
        let partition = self.slots[usize::from(id)].as_mut().map(|slot| {
            slot.bytes = bytes;
            slot.handle
        });
        Ok(Some(Resize {
            id,
            partition,
            bytes,
        }))
    }
    /// Enable or stop firmware preload tracing. Either zero selector stops it.
    pub async fn tracing<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        first: u8,
        second: u8,
    ) -> Result<()> {
        self.running()?;
        let op = if first == 0 || second == 0 {
            0x6b
        } else {
            0x6a
        };
        issue(b, h, command(op, u32::from(first), u32::from(second)))
            .await
            .map(|_| ())
    }
    /// Stop an idle service. Keep live allocations on failure.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.running()?;
        if self.slots.iter().any(Option::is_some) {
            return Err(Error::Invalid(Invalid::Busy));
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Invalidate handles only once firmware has discarded all allocations.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.slots.fill(None);
        enter(h, &mut self.state, State::Attached);
    }
}
