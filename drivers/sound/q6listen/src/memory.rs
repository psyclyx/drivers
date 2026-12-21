//! Contiguous LSM mappings, parameter storage and model registration.
use crate::{
    Controller, Result,
    error::{BUSY, MAPPING, MEMORY, MODEL, OWNED, SESSION, STATE, request},
};
use hw::{Barrier, DmaBuffer, Fence};
use q6::{
    Id,
    lsm::{Layout, Session},
    memory::{External, Handle, Region},
};
/// Permitted DSP use of one whole allocation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// Read-only custom topologies or packed calibration.
    Tables,
    /// Dedicated read-only sound model.
    Sound,
    /// DSP-written microphone audio.
    LookAhead,
}

/// Byte interval in one window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Block {
    /// Window index.
    pub index: usize,
    /// First byte.
    pub offset: u32,
    /// Length in bytes.
    pub bytes: u32,
}

impl Block {
    /// Select a prefix of a window.
    pub const fn prefix(index: usize, bytes: u32) -> Self {
        Self {
            index,
            offset: 0,
            bytes,
        }
    }
}
/// Model registration and its inverse.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Model {
    /// Raw model for the original wakeup session.
    Wakeup,
    /// Model for a particular module in a custom graph.
    Graph {
        /// Zero-based detection stage.
        stage: u8,
        /// Registration parameter.
        register: Id,
        /// Deregistration parameter.
        deregister: Id,
        /// Zero for the ordinary per-stage model, nonzero for the multi-model interface.
        id: u32,
    },
}
impl Model {
    /// Stage and model key for matching a deregistration.
    pub const fn key(self) -> (u8, u32) {
        match self {
            Self::Wakeup => (0, 0),
            Self::Graph { stage, id, .. } => (stage, id),
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Image {
    pub session: Session,
    pub model: Model,
    pub bytes: u32,
    pub layout: Layout,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Owner {
    Local,
    Pending(Session),
    Mapped(Session, Handle),
}
/// One page-aligned allocation. The embedding supplies the complete
/// translated DSP bus address, including any address space selector.
#[must_use]
pub struct Window<D> {
    pub(crate) data: D,
    region: Region,
    role: Role,
    owner: Owner,
    image: Option<Image>,
    pub(crate) registered: bool,
}
impl<D: DmaBuffer> Window<D> {
    /// Reserve a contiguous page-aligned allocation.
    pub fn new(data: D, role: Role) -> Result<Self> {
        let region = region(&data)?;
        Ok(Self {
            data,
            region,
            role,
            owner: Owner::Local,
            image: None,
            registered: false,
        })
    }
    /// Valid uses.
    pub const fn role(&self) -> Role {
        self.role
    }
    /// Whole DSP address range.
    pub const fn region(&self) -> Region {
        self.region
    }
    /// Session holding the mapping or awaiting confirmation.
    pub const fn session(&self) -> Option<Session> {
        match self.owner {
            Owner::Local => None,
            Owner::Pending(s) | Owner::Mapped(s, _) => Some(s),
        }
    }
    /// Remote allocation is possible or confirmed.
    pub const fn assigned(&self) -> bool {
        self.session().is_some()
    }
    /// Confirmed mapping.
    pub const fn handle(&self) -> Option<Handle> {
        if let Owner::Mapped(_, handle) = self.owner {
            Some(handle)
        } else {
            None
        }
    }
    /// Sound model held by firmware.
    pub fn registered(&self) -> Option<Model> {
        self.image.filter(|_| self.registered).map(|i| i.model)
    }
    /// Access a local allocation. This discards any prepared model metadata.
    pub fn local(&mut self) -> Result<&mut D> {
        if self.assigned() {
            return Err(OWNED);
        }
        self.image = None;
        Ok(&mut self.data)
    }
    /// Return the caller's memory only after release.
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.assigned() {
            Err(self)
        } else {
            Ok(self.data)
        }
    }
    pub(crate) fn image(&self, s: Session) -> Result<Image> {
        self.image.filter(|i| i.session == s).ok_or(MODEL)
    }
    pub(crate) fn checked(&self, s: Session) -> Result<Handle> {
        if self.session() != Some(s) {
            return Err(SESSION);
        }
        self.handle().ok_or(MAPPING)
    }
    pub(crate) fn mapping(&self, s: Session) -> Result<Region> {
        if self.assigned() {
            return Err(OWNED);
        }
        if region(&self.data)? != self.region {
            return Err(MEMORY);
        }
        if self.role == Role::Sound {
            self.image(s)?;
        }
        Ok(self.region)
    }
    pub(crate) fn sent(&mut self, s: Session) {
        self.owner = Owner::Pending(s);
    }
    pub(crate) fn mapped(&mut self, s: Session, handle: Handle) {
        self.owner = Owner::Mapped(s, handle);
    }
    pub(crate) fn sync<H: Barrier + ?Sized>(&self, h: &H) {
        h.fence(Fence::DmaRead);
        self.data.sync_for_cpu(0, self.data.len());
    }
    pub(crate) fn reclaim<H: Barrier + ?Sized>(&mut self, h: &H) {
        if self.assigned() {
            self.sync(h);
        }
        self.owner = Owner::Local;
        self.registered = false;
    }
}
fn region(d: &impl DmaBuffer) -> Result<Region> {
    let r = Region {
        address: d.bus_addr().0,
        bytes: u32::try_from(d.len()).map_err(|_| MEMORY)?,
    };
    r.check().map_err(|_| MEMORY)?;
    Ok(r)
}
pub(crate) fn validate<D: DmaBuffer>(quantum: u32, windows: &[Window<D>]) -> Result<()> {
    if !quantum.is_power_of_two() || !(32..=4096).contains(&quantum) {
        return Err(MEMORY);
    }
    for (i, w) in windows.iter().enumerate() {
        if w.assigned() {
            return Err(BUSY);
        }
        if region(&w.data)? != w.region || windows[..i].iter().any(|p| p.region.overlaps(w.region))
        {
            return Err(MEMORY);
        }
    }
    Ok(())
}
impl<D: DmaBuffer> Controller<'_, D> {
    /// Inspect a reserved allocation without exposing its live bytes.
    pub fn window(&self, index: usize) -> Result<&Window<D>> {
        self.windows.get(index).ok_or(MAPPING)
    }
    /// Populate a window before mapping it.
    pub fn local(&mut self, index: usize) -> Result<&mut D> {
        self.windows.get_mut(index).ok_or(MAPPING)?.local()
    }
    pub(crate) fn external(&self, s: Session, block: Block, role: Role) -> Result<External> {
        let w = self.window(block.index)?;
        let handle = w.checked(s)?;
        if w.role != role {
            return Err(MAPPING);
        }
        let data = w.region.subrange(block.offset, block.bytes).ok_or(MEMORY)?;
        Ok(External { data, handle })
    }
    pub(crate) fn can_add(&self, s: Session, model: Model) -> Result<Layout> {
        let stream = self.stream(s);
        if !stream.open() {
            return Err(STATE);
        }
        let (stage, id) = model.key();
        if stage >= stream.stages || stream.legacy != matches!(model, Model::Wakeup) {
            return Err(SESSION);
        }
        let mut multi = 0;
        for w in &*self.windows {
            if w.session() == Some(s)
                && let Some(old) = w.registered()
            {
                let key = old.key();
                if key == (stage, id) {
                    return Err(MODEL);
                }
                if key.1 != 0 {
                    multi += 1;
                }
            }
        }
        if id != 0 && multi >= 8 {
            return Err(MODEL);
        }
        Ok(self.config.parameters(stream.legacy))
    }
    /// Stage a sound model before mapping its window. The caller supplies
    /// the exact model bytes, including any module-private identifiers.
    /// For a graph model the parameter header is written separately.
    pub fn prepare(&mut self, s: Session, index: usize, model: Model, bytes: &[u8]) -> Result<u32> {
        self.available()?;
        let layout = self.can_add(s, model)?;
        let w = self.windows.get_mut(index).ok_or(MAPPING)?;
        if w.role != Role::Sound || w.assigned() {
            return Err(OWNED);
        }
        if region(&w.data)? != w.region {
            return Err(MEMORY);
        }
        if bytes.is_empty() {
            return Err(MODEL);
        }
        let size = u32::try_from(bytes.len()).map_err(|_| MEMORY)?;
        let mut header = [0; 16];
        let n = match model {
            Model::Wakeup => 0,
            Model::Graph {
                register,
                deregister,
                ..
            } => {
                layout.prefix(deregister, 0, &mut header).map_err(request)?;
                layout
                    .prefix(register, size, &mut header)
                    .map_err(request)?
            }
        };
        let total = size
            .checked_add(n as u32)
            .filter(|&t| t <= w.region.bytes)
            .ok_or(MEMORY)?;
        if n != 0 {
            w.data.write_bytes(0, &header[..n]);
        }
        w.data.write_bytes(n, bytes);
        w.image = Some(Image {
            session: s,
            model,
            bytes: total,
            layout,
        });
        Ok(total)
    }
}
