//! Single-block MVM mappings. linux: voice_map_memory_physical_cmd.
use crate::{
    Controller, Result,
    error::{BUSY, MAPPING, MEMORY, OWNED, request},
};
use hw::{Barrier, DmaBuffer, Fence};
use q6::{
    memory::Region,
    voice::{Access, Area, Command, Exchange, Map},
};
/// Permitted device access to a window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// Calibration and module parameters read by firmware.
    Tables,
    /// Two shared CVS vocoder pages.
    Exchange,
    /// PCM capture and injection.
    Pcm,
    /// Directional source tracking results.
    Activity,
}

impl Role {
    /// Check the access bits required by this class of CVD memory.
    /// PCM tap directions are checked separately at activation.
    pub const fn accepts(self, access: Access) -> bool {
        match self {
            Self::Tables => access.permits(Access::Read),
            Self::Activity => access.permits(Access::Write),
            Self::Exchange => access.permits(Access::ReadWrite),
            Self::Pcm => true,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Owner {
    Local,
    Pending,
    Remote(u32),
}
/// One page-aligned window. Dedicated roles prevent mutable PCM or
/// vocoder data from aliasing live calibration and parameter tables.
#[must_use]
pub struct Window<D> {
    pub(crate) data: D,
    role: Role,
    access: Access,
    region: Region,
    owner: Owner,
}
impl<D: DmaBuffer> Window<D> {
    /// Reserve a page-aligned buffer. The bus address includes the full
    /// remote address translation selected by the embedding.
    pub fn new(data: D, role: Role) -> Result<Self> {
        Self::with_access(data, role, Access::ReadWrite)
    }
    /// Reserve a window for a specified CVD access mask. Use read for
    /// DSP-consumed tables, write for results and both for an exchange.
    /// The platform must independently authorize and map the allocation.
    pub fn with_access(data: D, role: Role, access: Access) -> Result<Self> {
        if !role.accepts(access) {
            return Err(MAPPING);
        }
        let region = region(&data)?;
        region.check().map_err(|_| MEMORY)?;
        if role == Role::Exchange && region.bytes < 8192 {
            return Err(MEMORY);
        }
        Ok(Self {
            data,
            role,
            access,
            region,
            owner: Owner::Local,
        })
    }
    /// Permitted use.
    pub const fn role(&self) -> Role {
        self.role
    }
    /// Exact memory access mask to publish to MVM on every boot.
    pub const fn access(&self) -> Access {
        self.access
    }
    /// Allocation visible to MVM.
    pub const fn region(&self) -> Region {
        self.region
    }
    /// Confirmed MVM handle, if any.
    pub const fn handle(&self) -> Option<u32> {
        if let Owner::Remote(h) = self.owner {
            Some(h)
        } else {
            None
        }
    }
    /// True while a map may still exist, including an unanswered command.
    pub const fn assigned(&self) -> bool {
        !matches!(self.owner, Owner::Local)
    }
    /// Populate the allocation before mapping or inspect it after release.
    pub fn local(&mut self) -> Result<&mut D> {
        if self.assigned() {
            Err(OWNED)
        } else {
            Ok(&mut self.data)
        }
    }
    /// Return the allocation after successful unmap or reset.
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.assigned() {
            Err(self)
        } else {
            Ok(self.data)
        }
    }
    /// Address one subrange of a confirmed mapping.
    pub fn area(&self, offset: u32, bytes: u32) -> Result<Area> {
        let handle = self.handle().ok_or(MAPPING)?;
        let data = self.subrange(offset, bytes)?;
        Ok(Area { handle, data })
    }
    /// Build the default two-page exchange configuration.
    pub fn exchange(&self) -> Result<Exchange> {
        if self.role != Role::Exchange {
            return Err(MAPPING);
        }
        Exchange::new(self.handle().ok_or(MAPPING)?, self.region).map_err(request)
    }
    pub(crate) fn subrange(&self, offset: u32, bytes: u32) -> Result<Region> {
        self.region.subrange(offset, bytes).ok_or(MEMORY)
    }
    pub(crate) fn sync<B: Barrier + ?Sized>(&self, h: &B) {
        h.fence(Fence::DmaRead);
        self.data.sync_for_cpu(0, self.data.len());
    }
    pub(crate) fn reclaim<B: Barrier + ?Sized>(&mut self, h: &B) {
        if self.assigned() {
            self.sync(h);
            self.owner = Owner::Local;
        }
    }
    pub(crate) fn sent(&mut self) {
        self.owner = Owner::Pending;
    }
    pub(crate) fn confirmed(&mut self, handle: u32) {
        self.owner = Owner::Remote(handle);
    }
}
fn region(d: &impl DmaBuffer) -> Result<Region> {
    let r = Region {
        address: d.bus_addr().0,
        bytes: u32::try_from(d.len()).map_err(|_| MEMORY)?,
    };
    if r.bytes == 0 || r.address.checked_add(u64::from(r.bytes)).is_none() {
        return Err(MEMORY);
    }
    Ok(r)
}
pub(crate) fn validate<D: DmaBuffer>(table: Option<&D>, windows: &[Window<D>]) -> Result<()> {
    if windows.is_empty() {
        return Ok(());
    }
    let table = region(table.ok_or(MEMORY)?)?;
    if table.bytes < Map::SIZE as u32 {
        return Err(MEMORY);
    }
    for (i, w) in windows.iter().enumerate() {
        if w.assigned() {
            return Err(BUSY);
        }
        if region(&w.data)? != w.region
            || table.overlaps(w.region)
            || windows[..i].iter().any(|p| p.region.overlaps(w.region))
        {
            return Err(MEMORY);
        }
        Map {
            table: table.address,
            block: w.region,
        }
        .check()
        .map_err(request)?;
    }
    Ok(())
}
impl<D: DmaBuffer> Controller<'_, D> {
    /// Inspect a registered window without exposing live memory.
    pub fn window(&self, index: usize) -> Result<&Window<D>> {
        self.windows.get(index).ok_or(MAPPING)
    }
    /// Access a local window before mapping.
    pub fn local(&mut self, index: usize) -> Result<&mut D> {
        self.windows.get_mut(index).ok_or(MAPPING)?.local()
    }
    /// Physical map descriptor, excluding access rights. Use
    /// [Self::map_command] to retain the window's configured mask.
    pub fn descriptor(&self, index: usize) -> Result<Map> {
        Ok(Map {
            table: self.table.as_ref().ok_or(MEMORY)?.bus_addr().0,
            block: self.window(index)?.region,
        })
    }
    /// Assemble a mapping command without publishing a descriptor.
    pub fn map_command(&self, index: usize) -> Result<Command<'static>> {
        let m = self.descriptor(index)?;
        Ok(match self.window(index)?.access {
            Access::ReadWrite => Command::Map(m),
            a => Command::MapWithAccess(m, a),
        })
    }
    pub(crate) fn index(&self, handle: u32) -> Result<usize> {
        self.windows
            .iter()
            .position(|w| w.handle() == Some(handle))
            .ok_or(MAPPING)
    }
    pub(crate) fn checked(&self, a: Area, role: Role) -> Result<usize> {
        let i = self.index(a.handle)?;
        let w = &self.windows[i];
        if w.role != role || !w.region.contains(a.data) {
            return Err(MAPPING);
        }
        Ok(i)
    }
    pub(crate) fn begin_map(&mut self, m: Map, access: Access) -> Result<usize> {
        let i = self
            .windows
            .iter()
            .position(|w| w.region == m.block)
            .ok_or(MAPPING)?;
        if self.descriptor(i)? != m || self.windows[i].access != access {
            return Err(MAPPING);
        }
        let window = &self.windows[i];
        if window.assigned() {
            return Err(OWNED);
        }
        let table = self.table.as_mut().ok_or(MEMORY)?;
        if table.len() < Map::SIZE || region(&window.data)? != m.block {
            return Err(MEMORY);
        }
        let mut desc = [0; Map::SIZE];
        m.descriptor(&mut desc).map_err(request)?;
        table.write_bytes(0, &desc);
        table.sync_for_device(0, Map::SIZE);
        window.data.sync_for_device(0, window.data.len());
        Ok(i)
    }
    pub(crate) fn table_done<B: Barrier + ?Sized>(&self, h: &B) {
        Self::sync_table(h, self.table.as_deref());
    }
    fn sync_table<B: Barrier + ?Sized>(h: &B, table: Option<&D>) {
        if let Some(table) = table {
            h.fence(Fence::DmaRead);
            table.sync_for_cpu(0, Map::SIZE.min(table.len()));
        }
    }
    /// Reclaim storage if a controller was dropped with live windows.
    /// Call only after the remote processor has been reset, DMA has
    /// stopped and the old APR queues have been drained.
    pub fn reset_storage<B: Barrier + ?Sized>(h: &B, table: Option<&D>, windows: &mut [Window<D>]) {
        Self::sync_table(h, table);
        for w in windows {
            w.reclaim(h);
        }
    }
}

#[cfg(kani)]
#[kani::proof]
fn role_access() {
    let access = match kani::any::<u8>() {
        0 => Access::Read,
        1 => Access::Write,
        _ => Access::ReadWrite,
    };
    let read = Role::Tables.accepts(access);
    let write = Role::Activity.accepts(access);
    assert_eq!(read, access != Access::Write);
    assert_eq!(write, access != Access::Read);
    assert_eq!(Role::Exchange.accepts(access), read && write);
    assert!(Role::Pcm.accepts(access));
    use q6::voice::Transfer;
    assert_eq!(access.permits(Access::pcm(Transfer::Capture)), write);
    assert_eq!(access.permits(Access::pcm(Transfer::Playback)), read);
    assert_eq!(access.permits(Access::pcm(Transfer::Both)), read && write);
}
