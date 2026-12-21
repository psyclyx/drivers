//! Live kernel capabilities and firmware references. The caller never
//! chooses a trusted-world handle. linux: qcomtee_object_id_get,
//! qcomtee_object_qtee_init, smcinvoke_map_mem_region.
use crate::{
    Error, Invalid, Received, Result,
    error::{HANDLE, REFERENCE, TABLE, input, message},
};
use core::num::NonZeroU32;
use qtee::{Class, MAX_PER_KIND, Mapping, Message, Object, Role};
use scm::memory::{RW, Region};

/// Controller-local object capability. A recycled slot gets a new
/// generation. Copying a handle does not retain the object remotely.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Handle {
    index: u16,
    generation: NonZeroU32,
}
/// Kernel-side class assigned to a handle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Binding {
    /// Remote object restricted to a configured service class.
    Remote(u32),
    /// Local object implementing a configured callback server.
    Callback(u16),
    /// Caller-registered physical region.
    Region(Mapping),
}
/// Last acknowledged references, including any lent to a prepared call.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct References {
    /// Retained remote references or secure holds on a local reference.
    pub object: u32,
    /// Secure holds on an exported mapping of a local region.
    pub maps: u32,
}
#[derive(Clone, Copy, Debug)]
struct Entry {
    handle: Handle,
    id: Object,
    kind: Binding,
    refs: References,
}
/// Caller-owned storage for one live object and generation.
#[derive(Clone, Copy, Debug)]
pub struct Slot {
    generation: u32,
    entry: Option<Entry>,
}
impl Slot {
    /// Empty slot. Retain the table across controller replacement when
    /// stale copies of old handles might exist.
    pub const EMPTY: Self = Self {
        generation: 0,
        entry: None,
    };
    fn free(&self) -> bool {
        self.entry.is_none() && self.generation < u32::MAX
    }
}
pub(super) type Objects = [Option<Handle>; MAX_PER_KIND];
pub(super) struct Table<'a>(&'a mut [Slot]);
impl<'a> Table<'a> {
    pub(super) fn new(slots: &'a mut [Slot]) -> Result<Self> {
        if slots.len() > 0x7fff || slots.iter().any(|s| s.entry.is_some()) {
            return Err(TABLE);
        }
        Ok(Self(slots))
    }
    pub(super) fn clear(&mut self) {
        for slot in &mut *self.0 {
            slot.entry = None;
        }
    }
    pub(super) fn available(&self) -> usize {
        self.0.iter().filter(|s| s.free()).count()
    }
    fn entries(&self) -> impl Iterator<Item = Entry> + '_ {
        self.0.iter().filter_map(|s| s.entry)
    }
    pub(super) fn bindings(&self) -> impl Iterator<Item = (Handle, Binding, References)> + '_ {
        self.entries().map(|e| (e.handle, e.kind, e.refs))
    }
    fn lookup(&self, h: Handle) -> Result<Entry> {
        self.0
            .get(usize::from(h.index))
            .and_then(|s| s.entry)
            .filter(|e| e.handle == h)
            .ok_or(HANDLE)
    }
    fn edit(&mut self, h: Handle) -> Result<&mut Entry> {
        self.0
            .get_mut(usize::from(h.index))
            .and_then(|s| s.entry.as_mut())
            .filter(|e| e.handle == h)
            .ok_or(HANDLE)
    }
    fn allocate(&mut self, kind: Binding, remote: Object) -> Result<Handle> {
        let (index, slot) = self
            .0
            .iter_mut()
            .enumerate()
            .find(|(_, s)| s.free())
            .ok_or(TABLE)?;
        let index = index as u16;
        let generation = NonZeroU32::new(slot.generation + 1).ok_or(TABLE)?;
        let handle = Handle { index, generation };
        let id = match kind {
            Binding::Region(_) => Object::host(Object::REGION, index + 1).map_err(input)?,
            Binding::Callback(server) => Object::host(server, index + 1).map_err(input)?,
            Binding::Remote(_) => remote,
        };
        let refs = References {
            object: u32::from(!id.local()),
            maps: 0,
        };
        slot.generation = generation.get();
        slot.entry = Some(Entry {
            handle,
            id,
            kind,
            refs,
        });
        Ok(handle)
    }
    pub(super) fn bind(&mut self, server: u16) -> Result<Handle> {
        self.allocate(Binding::Callback(server), Object::NULL)
    }
    pub(super) fn region(&mut self, m: Mapping, workspace: Region) -> Result<Handle> {
        let region = Region {
            base: m.base,
            size: m.size,
        };
        if m.encode().is_err()
            || m.permissions & !u32::from(RW) != 0
            || !m.base.is_multiple_of(4096)
            || !m.size.is_multiple_of(4096)
            || region.intersects(workspace)
            || self.entries().any(|e| match e.kind {
                Binding::Region(v) => region.intersects(Region {
                    base: v.base,
                    size: v.size,
                }),
                _ => false,
            })
        {
            return Err(Error::Invalid(Invalid::Region));
        }
        self.allocate(Binding::Region(m), Object::NULL)
    }
    pub(super) fn unbind(&mut self, h: Handle) -> Result<()> {
        let e = self.lookup(h)?;
        if !e.id.local() {
            return Err(HANDLE);
        }
        if e.refs != References::default() {
            return Err(Error::Invalid(Invalid::Active));
        }
        self.0[usize::from(h.index)].entry = None;
        Ok(())
    }
    pub(super) fn remote(&self, h: Handle) -> Result<(Object, u32, References)> {
        let e = self.lookup(h)?;
        match e.kind {
            Binding::Remote(uid) => Ok((e.id, uid, e.refs)),
            _ => Err(HANDLE),
        }
    }
    pub(super) fn service(&self, id: Object, uid: u32) -> bool {
        self.entries()
            .any(|entry| entry.id == id && entry.kind == Binding::Remote(uid))
    }
    pub(super) fn returned(&mut self, id: Object, uid: u32) -> Result<Handle> {
        if id.role() != Role::Remote {
            return Err(REFERENCE);
        }
        let existing = self.entries().find(|e| e.id == id);
        if let Some(e) = existing {
            if e.kind != Binding::Remote(uid) {
                return Err(REFERENCE);
            }
            self.adjust(e.handle, true)?;
            return Ok(e.handle);
        }
        self.allocate(Binding::Remote(uid), id)
            .map_err(|_| REFERENCE)
    }
    pub(super) fn adjust(&mut self, h: Handle, add: bool) -> Result<()> {
        let e = self.edit(h)?;
        let refs = e.refs.object;
        e.refs.object = if add {
            refs.checked_add(1)
        } else {
            refs.checked_sub(1)
        }
        .ok_or(REFERENCE)?;
        if e.refs.object == 0 && !e.id.local() {
            self.0[usize::from(h.index)].entry = None;
        }
        Ok(())
    }
    /// Preflight every exported reference, including repeated arguments.
    pub(super) fn outgoing(&self, handles: &[Option<Handle>]) -> Result<[Object; MAX_PER_KIND]> {
        if handles.len() > MAX_PER_KIND {
            return Err(input(qtee::Error::Count));
        }
        let mut ids = [Object::NULL; MAX_PER_KIND];
        for (i, &h) in handles.iter().enumerate() {
            let Some(h) = h else { continue };
            let e = self.lookup(h)?;
            if e.id.local() {
                let n = handles[..=i].iter().filter(|&&x| x == Some(h)).count() as u32;
                e.refs.object.checked_add(n).ok_or(HANDLE)?;
            }
            ids[i] = e.id;
        }
        Ok(ids)
    }
    pub(super) fn lend(&mut self, handles: &[Option<Handle>]) -> Result<()> {
        for &h in handles.iter().flatten() {
            if self.lookup(h)?.id.local() {
                self.adjust(h, true)?;
            }
        }
        Ok(())
    }
    fn local(&self, id: Object) -> Result<Entry> {
        self.entries()
            .find(|e| e.id == id && e.id.local() && e.refs.object != 0)
            .ok_or(REFERENCE)
    }
    pub(super) fn callback(&self, id: Object) -> Result<(Handle, u16)> {
        let e = self.local(id)?;
        if let Binding::Callback(server) = e.kind {
            Ok((e.handle, server))
        } else {
            Err(REFERENCE)
        }
    }
    pub(super) fn receive(
        &mut self,
        env: Object,
        msg: &Message,
        class: Class,
        received: &[Received],
    ) -> Result<Objects> {
        let mut handles = [None; MAX_PER_KIND];
        if msg.header().counts.count(class) != received.len() {
            return Err(REFERENCE);
        }
        for (i, &role) in received.iter().enumerate() {
            let id = msg.object(class, i).map_err(message)?;
            if id == Object::NULL {
                continue;
            }
            if id == env {
                return Err(REFERENCE);
            }
            handles[i] = Some(match role {
                Received::Local => self.local(id)?.handle,
                Received::Remote(uid) => self.returned(id, uid)?,
            });
        }
        Ok(handles)
    }
    pub(super) fn map(&mut self, id: Object) -> Result<(Object, Mapping)> {
        let e = self.local(id)?;
        let Binding::Region(region) = e.kind else {
            return Err(REFERENCE);
        };
        let mapped = Object::host(Object::MAP, e.handle.index + 1).map_err(message)?;
        self.edit(e.handle)?.refs.maps = e.refs.maps.checked_add(1).ok_or(REFERENCE)?;
        Ok((mapped, region))
    }
    pub(super) fn release(&mut self, id: Object) -> Result<()> {
        if let Role::Host {
            server: Object::MAP,
            index,
        } = id.role()
        {
            let index = usize::from(index.checked_sub(1).ok_or(REFERENCE)?);
            let entry = self
                .0
                .get_mut(index)
                .and_then(|s| s.entry.as_mut())
                .ok_or(REFERENCE)?;
            if !matches!(entry.kind, Binding::Region(_)) {
                return Err(REFERENCE);
            }
            entry.refs.maps = entry.refs.maps.checked_sub(1).ok_or(REFERENCE)?;
        } else {
            let h = self.local(id)?.handle;
            self.adjust(h, false)?;
        }
        Ok(())
    }
    pub(super) fn retain(&mut self, id: Object) -> Result<()> {
        let h = self.local(id)?.handle;
        self.adjust(h, true)
    }
}

#[cfg(kani)]
mod proofs {
    use super::{Slot, Table};
    use qtee::Object;

    #[kani::proof]
    #[kani::unwind(3)]
    fn recycled_slot_rejects_stale_handles() {
        let previous: u32 = kani::any();
        let mut slots = [Slot {
            generation: previous,
            entry: None,
        }];
        let mut table = Table::new(&mut slots).unwrap();
        if let Ok(h) = table.bind(Object::CALLBACK) {
            table.unbind(h).unwrap();
            if let Ok(next) = table.bind(Object::CALLBACK) {
                assert_ne!(h, next);
                assert!(table.lookup(h).is_err());
                assert!(table.lookup(next).is_ok());
            } else {
                assert_eq!(previous, u32::MAX - 1);
            }
        } else {
            assert_eq!(previous, u32::MAX);
        }
    }
    #[kani::proof]
    #[kani::unwind(3)]
    fn local_references_only_change_by_one() {
        let refs: u32 = kani::any();
        let add: bool = kani::any();
        let mut slots = [Slot::EMPTY];
        let mut table = Table::new(&mut slots).unwrap();
        let h = table.bind(Object::CALLBACK).unwrap();
        table.edit(h).unwrap().refs.object = refs;
        let result = table.adjust(h, add);
        let after = table.lookup(h).unwrap().refs.object;
        let expected = if add {
            refs.checked_add(1)
        } else {
            refs.checked_sub(1)
        };
        assert_eq!(result.is_ok(), expected.is_some());
        assert_eq!(after, expected.unwrap_or(refs));
        assert_eq!(table.unbind(h).is_ok(), after == 0);
    }
}
