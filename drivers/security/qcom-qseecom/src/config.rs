//! Caller-approved application classes, signatures and listener records.
use crate::{
    Result,
    error::{CONFIG, COUNT, HANDLE, IDENTITY, POLICY, REGION, wire},
};
use hw::Bound;
use qtee::app::{ALIGN, Features, Format, Layout, Width, name};
use scm::memory::Region;
/// Trusted descriptor of an already approved, pinned, immutable image.
/// It names the contiguous signed package, including its MDT prefix.
/// The caller owns the image lifetime and publishes it before opening.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SignedImage {
    /// Complete physical image including metadata.
    pub region: Region,
    /// Length of the signed MDT prefix.
    pub metadata: u32,
}
impl SignedImage {
    pub(super) fn valid(self, workspace: Region) -> bool {
        self.region.base != 0
            && self.metadata != 0
            && u64::from(self.metadata) < self.region.size
            && u32::try_from(self.region.size).is_ok()
            && !self.region.intersects(workspace)
    }
}
/// Authority over the lifetime of an application.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ownership {
    /// A separate owner provides and keeps the application running.
    Resident,
    /// The kernel owns an existing application and shuts it down on last close.
    Managed,
    /// If absent, submit the configured package for normal firmware
    /// authentication. Shut down only an instance started by this client.
    Authenticate(SignedImage),
}
/// A kernel command beginning with a little-endian 32-bit command ID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Method {
    /// Authorized application opcode.
    pub opcode: u32,
    /// Exact unrounded request bytes including the opcode.
    pub request: u32,
    /// Exact unrounded response bytes.
    pub response: u32,
    /// Kernel wire-length convention.
    pub format: Format,
}
impl Method {
    /// Calculate the command pair reserved inside the shared buffer.
    pub fn layout(self) -> Result<Layout> {
        Layout::plan(self.format, self.request, self.response).map_err(wire)
    }
}
/// Stable authorization profile for one application.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Profile<'a> {
    /// Firmware application name without the trailing NUL.
    pub name: &'a [u8],
    /// Address width of the application's ABI.
    pub width: Width,
    /// Lifetime and optional authenticated startup.
    pub ownership: Ownership,
    /// Authorized command signatures.
    pub methods: &'a [Method],
}
/// Controller-local application reference. Copying this value does
/// not acquire another reference. Each successful open requires a close.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Handle {
    pub(super) index: u16,
    generation: u32,
}
/// Storage for one approved application and its live references.
#[derive(Debug, Clone, Copy)]
pub struct Application<'a> {
    pub(super) profile: Profile<'a>,
    pub(super) id: u32,
    pub(super) refs: u32,
    pub(super) managed: bool,
    generation: u32,
}
impl<'a> Application<'a> {
    /// Prepare an empty application slot.
    pub const fn new(profile: Profile<'a>) -> Self {
        Self {
            profile,
            id: 0,
            refs: 0,
            managed: false,
            generation: 0,
        }
    }
    /// Approved application profile.
    pub const fn profile(&self) -> Profile<'a> {
        self.profile
    }
    /// Number of confirmed open references.
    pub const fn references(&self) -> u32 {
        self.refs
    }
    /// Whether this controller owns the running application.
    pub const fn managed(&self) -> bool {
        self.managed
    }
    pub(super) fn reset(&mut self) {
        self.id = 0;
        self.refs = 0;
        self.managed = false;
    }
    pub(super) fn method(&self, opcode: u32) -> Result<Method> {
        self.profile
            .methods
            .iter()
            .find(|m| m.opcode == opcode)
            .copied()
            .ok_or(POLICY)
    }
    pub(super) fn lookup(apps: &[Self], h: Handle) -> Result<&Self> {
        apps.get(usize::from(h.index))
            .filter(|a| a.refs != 0 && a.generation == h.generation)
            .ok_or(HANDLE)
    }
    pub(super) fn reserve(&mut self, index: u16) -> Result<Option<Handle>> {
        if self.refs != 0 {
            self.refs = self.refs.checked_add(1).ok_or(COUNT)?;
            return Ok(Some(Handle {
                index,
                generation: self.generation,
            }));
        }
        self.generation.checked_add(1).ok_or(COUNT)?;
        Ok(None)
    }
    pub(super) fn opened(apps: &mut [Self], index: u16, id: u32, started: bool) -> Result<Handle> {
        if id == 0 || apps.iter().any(|a| a.id == id) {
            return Err(IDENTITY);
        }
        let slot = &mut apps[usize::from(index)];
        slot.generation = slot.generation.checked_add(1).ok_or(COUNT)?;
        slot.id = id;
        slot.refs = 1;
        slot.managed = started || slot.profile.ownership == Ownership::Managed;
        Ok(Handle {
            index,
            generation: slot.generation,
        })
    }
}
/// Dedicated listener buffer within the registered workspace.
#[derive(Debug, Clone, Copy)]
pub struct Server {
    pub(super) id: u32,
    pub(super) bytes: u32,
    pub(super) registered: bool,
    pub(super) offset: u32,
}
impl Server {
    /// Authorize one nonzero listener number and an aligned kernel buffer.
    pub const fn new(id: u32, bytes: u32) -> Self {
        Self {
            id,
            bytes,
            registered: false,
            offset: 0,
        }
    }
    /// Approved listener number.
    pub const fn id(&self) -> u32 {
        self.id
    }
    /// Buffer capacity in bytes.
    pub const fn capacity(&self) -> u32 {
        self.bytes
    }
    /// Whether firmware holds a live registration.
    pub const fn registered(&self) -> bool {
        self.registered
    }
}
/// Form of the listener registration and resume commands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ListenerMode {
    /// Query the monitor for the session registration service.
    Detect,
    /// Continue a suspended application by its confirmed ID.
    Application,
    /// Continue by session ID, including SMCINVOKE clients.
    Session,
}
/// Timeout for pre-acceptance busy replies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Maximum duration and minimum retry interval.
    pub busy: Bound,
}
impl Timeouts {
    /// Linux retry budget.
    pub const LINUX: Self = Self {
        busy: scm::qtee::BUSY,
    };
}
/// Firmware integration policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Listener registration and resume ABI.
    pub listeners: ListenerMode,
    /// Maximum listener handoffs including blocked requests.
    pub rounds: u16,
    /// Require support for the extended grant-table ABI.
    pub require_tables: bool,
    /// Explicit busy retry policy.
    pub timeouts: Timeouts,
}
impl Config {
    /// Detect firmware capabilities. The caller supplies the continuation
    /// bound because the Linux wait loop has no finite limit.
    pub const fn kernel(rounds: u16) -> Self {
        Self {
            listeners: ListenerMode::Detect,
            rounds,
            require_tables: false,
            timeouts: Timeouts::LINUX,
        }
    }
    pub(super) fn validate(
        self,
        apps: &[Application<'_>],
        servers: &mut [Server],
        workspace: Region,
    ) -> Result<u32> {
        if apps.len() > usize::from(u16::MAX)
            || servers.len() > usize::from(u16::MAX)
            || self.timeouts.busy.poll.is_zero() && !self.timeouts.busy.limit.is_zero()
        {
            return Err(CONFIG);
        }
        let total = u32::try_from(workspace.size).map_err(|_| REGION)?;
        if !total.is_multiple_of(ALIGN)
            || !workspace.base.is_multiple_of(u64::from(ALIGN))
            || workspace.base == 0
            || workspace.end().is_none()
        {
            return Err(REGION);
        }
        let mut pos = total;
        for (i, svc) in servers.iter().enumerate() {
            if svc.id == 0
                || svc.bytes == 0
                || !svc.bytes.is_multiple_of(ALIGN)
                || svc.registered
                || servers[..i].iter().any(|s| s.id == svc.id)
            {
                return Err(CONFIG);
            }
            pos = pos.checked_sub(svc.bytes).ok_or(REGION)?;
        }
        let capacity = pos
            .checked_sub(2 * ALIGN)
            .filter(|n| *n >= ALIGN)
            .ok_or(REGION)?;
        for (i, slot) in apps.iter().enumerate() {
            let p = slot.profile;
            name(p.name).map_err(wire)?;
            if slot.id != 0 || slot.refs != 0 || apps[..i].iter().any(|s| s.profile.name == p.name)
            {
                return Err(CONFIG);
            }
            if let Ownership::Authenticate(image) = p.ownership
                && (!image.valid(workspace)
                    || apps[..i].iter().any(|s| match s.profile.ownership {
                        Ownership::Authenticate(prev) => image.region.intersects(prev.region),
                        _ => false,
                    }))
            {
                return Err(REGION);
            }
            for (j, m) in p.methods.iter().enumerate() {
                if p.methods[..j].iter().any(|prev| prev.opcode == m.opcode) {
                    return Err(CONFIG);
                }
                let n = m.layout()?.used();
                if n > capacity || !p.width.contains(workspace.base, u64::from(n)) {
                    return Err(REGION);
                }
            }
        }
        for svc in servers {
            svc.offset = pos;
            pos += svc.bytes;
        }
        Ok(capacity)
    }
    pub(super) fn compatible(
        self,
        features: Features,
        apps: &[Application<'_>],
        workspace: Region,
    ) -> Result<()> {
        if self.require_tables && !features.tables() {
            return Err(POLICY);
        }
        let width = features.width();
        if !width.contains(workspace.base, workspace.size)
            || apps.iter().any(|s| match s.profile.ownership {
                Ownership::Authenticate(image) => {
                    !width.contains(image.region.base, image.region.size)
                }
                _ => false,
            })
        {
            return Err(REGION);
        }
        Ok(())
    }
}

#[cfg(kani)]
mod proofs {
    use super::{Application, Handle, Ownership, Profile};
    use qtee::app::Width;
    const PROFILE: Profile<'static> = Profile {
        name: b"x",
        width: Width::Bits32,
        ownership: Ownership::Resident,
        methods: &[],
    };
    #[kani::proof]
    #[kani::unwind(3)]
    fn generations_never_revive_a_stale_reference() {
        let previous: u32 = kani::any();
        let mut entries = [Application::new(PROFILE)];
        entries[0].generation = previous;
        let stale = Handle {
            index: 0,
            generation: previous,
        };
        let result = Application::opened(&mut entries, 0, 1, false);
        assert_eq!(result.is_ok(), previous != u32::MAX);
        assert!(Application::lookup(&entries, stale).is_err());
        if let Ok(live) = result {
            assert_eq!(Application::lookup(&entries, live).unwrap().refs, 1);
            entries[0].reset();
            assert!(Application::lookup(&entries, live).is_err());
        }
    }
    #[kani::proof]
    fn acquisitions_cannot_wrap_or_silently_release() {
        let mut entry = Application::new(PROFILE);
        let before: u32 = kani::any();
        kani::assume(before > 0);
        entry.id = 1;
        entry.generation = 1;
        entry.refs = before;
        let r = entry.reserve(0);
        assert_eq!(r.is_ok(), before != u32::MAX);
        assert_eq!(entry.refs, before.saturating_add(1));
        assert_ne!(entry.refs, 0);
    }
    #[kani::proof]
    #[kani::unwind(4)]
    fn application_ids_cannot_alias() {
        let mut slots = [Application::new(PROFILE); 2];
        let existing: u32 = kani::any();
        let next: u32 = kani::any();
        kani::assume(existing > 0);
        let h = Application::opened(&mut slots, 0, existing, false).unwrap();
        let r = Application::opened(&mut slots, 1, next, true);
        assert_eq!(r.is_ok(), next != 0 && next != existing);
        assert_eq!(Application::lookup(&slots, h).unwrap().id, existing);
        if let Ok(issued) = r {
            let active = Application::lookup(&slots, issued).unwrap();
            assert!(active.managed && active.id == next);
        }
    }
}
