//! Separate command, allowlist and registered listener ownership.
use crate::{Method, Result, Server, error::LENGTH, monitor};
use hw::{Barrier, BusAddr, DmaBuffer, Fence};
use qtee::app::{ALIGN, Layout, NAME_BYTES};
use scm::{Request, memory::Region};
pub(super) struct Workspace<D> {
    pub(super) mem: D,
    pub(super) capacity: u32,
}
pub(super) fn region(mem: &impl DmaBuffer) -> Region {
    Region {
        base: mem.bus_addr().0,
        size: mem.len() as u64,
    }
}
impl<D: DmaBuffer> Workspace<D> {
    fn prepare(&mut self, offset: usize, n: usize) {
        self.mem.sync_for_cpu(offset, n);
        self.mem.zero(offset, n);
    }
    fn publish(&self, h: &(impl Barrier + ?Sized), offset: usize, n: usize) {
        self.mem.sync_for_device(offset, n);
        h.fence(Fence::DmaWrite);
    }
    pub(super) fn clear(&mut self, h: &(impl Barrier + ?Sized)) {
        let n = self.mem.len();
        self.prepare(0, n);
        self.publish(h, 0, n);
    }
    pub(super) fn clear_commands(&mut self, h: &(impl Barrier + ?Sized)) {
        let n = (self.capacity + 2 * ALIGN) as usize;
        self.prepare(0, n);
        self.publish(h, 0, n);
    }
    pub(super) fn clear_listener(&mut self, h: &(impl Barrier + ?Sized), svc: Server) {
        let pos = svc.offset as usize;
        let n = svc.bytes as usize;
        self.prepare(pos, n);
        self.publish(h, pos, n);
    }
    fn table(&mut self, h: &(impl Barrier + ?Sized), listener: bool) -> BusAddr {
        let offset = (self.capacity + u32::from(listener) * ALIGN) as usize;
        self.prepare(offset, ALIGN as usize);
        self.publish(h, offset, ALIGN as usize);
        self.mem.bus_addr_at(offset)
    }
    pub(super) fn lookup(&mut self, h: &(impl Barrier + ?Sized), name: &[u8]) -> Request {
        self.prepare(0, NAME_BYTES);
        self.mem.write_bytes(0, name);
        self.publish(h, 0, NAME_BYTES);
        monitor::lookup(self.mem.bus_addr(), name.len() as u32)
    }
    pub(super) fn send(
        &mut self,
        h: &(impl Barrier + ?Sized),
        id: u32,
        m: Method,
        payload: &[u8],
        tables: bool,
    ) -> Result<(Request, Layout)> {
        let layout = m.layout()?;
        if payload.len() != m.request as usize - 4 || layout.used() > self.capacity {
            return Err(LENGTH);
        }
        self.prepare(0, layout.used() as usize);
        self.mem.write_u32_le(0, m.opcode);
        self.mem.write_bytes(4, payload);
        self.publish(h, 0, layout.used() as usize);
        let table = tables.then(|| self.table(h, false));
        let output = self.mem.bus_addr_at(layout.response().offset as usize);
        Ok((
            monitor::send(id, self.mem.bus_addr(), output, layout, table),
            layout,
        ))
    }
    pub(super) fn register(
        &mut self,
        h: &(impl Barrier + ?Sized),
        svc: Server,
        session: bool,
    ) -> Request {
        self.clear_listener(h, svc);
        monitor::register(
            session,
            svc.id,
            self.mem.bus_addr_at(svc.offset as usize),
            svc.bytes,
        )
    }
    pub(super) fn answer(
        &mut self,
        h: &(impl Barrier + ?Sized),
        id: u32,
        svc: Option<Server>,
        payload: Option<&[u8]>,
        tables: bool,
    ) -> Result<Request> {
        let bytes = payload.unwrap_or_default();
        let table = if let Some(svc) = svc {
            if bytes.len() > svc.bytes as usize {
                return Err(LENGTH);
            }
            let pos = svc.offset as usize;
            self.prepare(pos, svc.bytes as usize);
            self.mem.write_bytes(pos, bytes);
            self.publish(h, pos, svc.bytes as usize);
            tables.then(|| self.table(h, true))
        } else {
            if payload.is_some() {
                return Err(crate::error::POLICY);
            }
            None
        };
        Ok(monitor::answer(id, payload.is_some(), table))
    }
    pub(super) fn read(&self, base: u32, len: u32, dst: &mut [u8]) -> Result<usize> {
        let n = len as usize;
        let out = dst.get_mut(..n).ok_or(LENGTH)?;
        self.mem.read_bytes(base as usize, out);
        Ok(n)
    }
}
