//! Shared memory regions. linux: __q6apm_map_memory_fixed_region,
//! __q6apm_unmap_memory_fixed_region.
use crate::{
    Client, Controller, Error, Invalid, Result, State,
    error::{BUSY, MEMORY, PEER, RANGE, STATE},
};
use audioreach::{
    apm::{Handle, Map, Region, Unmap},
    remote::Place,
};
use hw::{Barrier, DmaBuffer, Fence, Hal};
use ipc::Packet;
fn region(d: &impl DmaBuffer) -> Result<Region> {
    let r = Region {
        address: d.bus_addr().0,
        bytes: u32::try_from(d.len()).map_err(|_| MEMORY)?,
    };
    r.check().map_err(|_| MEMORY)?;
    Ok(r)
}
/// One contiguous mapping. The buffer must stay pinned while mapped, also
/// when the link fails with a command in flight. `DmaBuffer::bus_addr`
/// must be the address that the DSP uses.
#[must_use]
pub struct Mapping<D> {
    pub(crate) buffer: D,
    region: Region,
    property: u32,
    generation: u64,
    handle: Option<Handle>,
}
impl<D: DmaBuffer> Mapping<D> {
    /// Take ownership of a page-aligned, whole-page buffer. Linux passes
    /// property 0 for data and [`audioreach::apm::POSITION`] for the
    /// position record of a ring.
    pub fn new(buffer: D, property: u32) -> Result<Self> {
        Ok(Self {
            region: region(&buffer)?,
            buffer,
            property,
            generation: 0,
            handle: None,
        })
    }
    /// Address range.
    pub const fn region(&self) -> Region {
        self.region
    }
    /// Confirmed mapping handle.
    pub const fn handle(&self) -> Option<Handle> {
        self.handle
    }
    /// Is this buffer still assigned to a remote generation? This
    /// includes a possibly successful but unacknowledged map.
    pub const fn assigned(&self) -> bool {
        self.generation != 0
    }
    /// Access the memory while it is not mapped.
    pub fn local(&mut self) -> Result<&mut D> {
        if self.assigned() {
            return Err(Error::Invalid(Invalid::Ownership));
        }
        Ok(&mut self.buffer)
    }
    /// Return the caller's allocation only after release.
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.assigned() {
            Err(self)
        } else {
            Ok(self.buffer)
        }
    }
    pub(crate) fn checked<P: Packet + ?Sized>(&self, c: &Client<'_, '_, P>) -> Result<Handle> {
        let handle = self.handle.ok_or(STATE)?;
        c.belongs(self.generation)?;
        Ok(handle)
    }
    pub(crate) fn current(&self, c: &Controller<'_>) -> Result<Handle> {
        let handle = self.handle.ok_or(STATE)?;
        if self.generation != c.generation() {
            return Err(PEER);
        }
        if c.state() != State::Running {
            return Err(STATE);
        }
        Ok(handle)
    }
    /// Publish all CPU writes and register the region with the DSP.
    pub async fn map<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<Handle> {
        if self.assigned() {
            return Err(BUSY);
        }
        c.checked(h)?;
        c.available()?;
        if region(&self.buffer)? != self.region {
            return Err(MEMORY);
        }
        let regions = [self.region];
        let map = Map {
            property: self.property,
            regions: &regions,
        };
        c.validate(&map)?;
        self.buffer.sync_for_device(0, self.buffer.len());
        h.fence(Fence::DmaWrite);
        self.generation = c.generation();
        let reply = match c.command(h, &map).await {
            Ok(reply) => Handle::parse(reply),
            Err(e) => {
                if c.channel().state() == State::Running {
                    self.generation = 0;
                }
                return Err(e);
            }
        };
        let handle = c.resource(h, reply)?;
        self.handle = Some(handle);
        self.generation = c.claim();
        Ok(handle)
    }
    /// Write parameters into the mapped region for a command of
    /// [`audioreach::remote`]. The DSP must not read this range any more
    /// for an earlier one.
    pub fn place<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
        at: usize,
        parameters: &[u8],
    ) -> Result<Place> {
        let map = self.current(c)?;
        let end = at.checked_add(parameters.len()).ok_or(RANGE)?;
        if parameters.is_empty() || !at.is_multiple_of(8) || end > self.buffer.len() {
            return Err(RANGE);
        }
        self.buffer.write_bytes(at, parameters);
        self.buffer.sync_for_device(at, parameters.len());
        h.fence(Fence::DmaWrite);
        Ok(Place {
            address: self.region.address + at as u64,
            map,
            bytes: parameters.len() as u32,
        })
    }
    /// Unregister the region after all uses have completed. The handle is
    /// retained on rejection for an explicit retry.
    pub async fn unmap<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        let handle = self.checked(c)?;
        c.command(h, &Unmap(handle)).await?;
        c.release()?;
        self.reclaim(h);
        Ok(())
    }
    fn reclaim<B: Barrier + ?Sized>(&mut self, h: &B) {
        h.fence(Fence::DmaRead);
        self.buffer.sync_for_cpu(0, self.buffer.len());
        self.generation = 0;
        self.handle = None;
    }
    /// Recover storage after a confirmed DSP reset, or after cancellation
    /// before publication while a healthy channel has no pending command.
    pub fn recover<B: Barrier + ?Sized>(&mut self, h: &B, c: &Controller<'_>) -> Result<()> {
        if self.generation == c.generation()
            && (self.handle.is_some() || c.state() != State::Running || c.pending().is_some())
        {
            return Err(PEER);
        }
        self.reclaim(h);
        Ok(())
    }
    /// Map unless a previous attempt succeeded.
    pub(crate) async fn ensure<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<Handle> {
        if self.assigned() && self.handle.is_none() {
            self.recover(h, c.channel())?;
        }
        if !self.assigned() {
            self.map(h, c).await?;
        }
        self.checked(c)
    }
    /// Unmap whatever a previous operation left mapped.
    pub(crate) async fn clear<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.handle.is_some() {
            self.unmap(h, c).await
        } else if self.assigned() {
            self.recover(h, c.channel())
        } else {
            Ok(())
        }
    }
}
