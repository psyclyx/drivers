//! DMA memory lifetime and out-of-band AVS commands.
//! linux: q6asm_memory_map_regions, adm_memory_map_regions,
//! afe_memory_map and q6core_map_memory_regions.
use crate::{
    Client, Controller, Error, Invalid, Result, State,
    error::{BUSY, PEER, STATE, request},
};
use hw::{Barrier, DmaBuffer, Fence, Hal};
use ipc::Packet;
use q6::{
    Service, Target, Values,
    avcs::Topologies,
    memory::{External, Handle, Map, Pool, Region, Unmap},
};
pub(crate) const MEMORY: Error = Error::Invalid(Invalid::Memory);
pub(crate) const RANGE: Error = Error::Invalid(Invalid::Range);
pub(crate) fn region(d: &impl DmaBuffer) -> Result<Region> {
    let r = Region {
        address: d.bus_addr().0,
        bytes: u32::try_from(d.len()).map_err(|_| MEMORY)?,
    };
    r.check().map_err(|_| MEMORY)?;
    Ok(r)
}
/// One contiguous service mapping. The buffer must remain pinned while
/// mapped, including when the link fails with a command in flight.
/// `DmaBuffer::bus_addr` must be the complete address visible to AVS.
#[must_use]
pub struct Mapping<D> {
    pub(crate) buffer: D,
    service: Service,
    region: Region,
    generation: u64,
    handle: Option<Handle>,
}
impl<D: DmaBuffer> Mapping<D> {
    /// Take ownership of a page-aligned, whole-page buffer.
    pub fn new(buffer: D, service: Service) -> Result<Self> {
        let region = region(&buffer)?;
        Ok(Self {
            buffer,
            service,
            region,
            generation: 0,
            handle: None,
        })
    }
    /// Service-local page range.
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
    /// Upload to an active mapping after checking both the controller
    /// and transport generation. A mismatch leaves DMA untouched.
    pub fn upload_checked<P: Packet + ?Sized, H: Barrier + hw::Diag + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        offset: u32,
        src: &[u8],
    ) -> Result<External> {
        client.checked(h)?;
        self.checked(client)?;
        self.upload(h, offset, src)
    }
    pub(crate) fn checked<P: Packet + ?Sized>(&self, client: &Client<'_, '_, P>) -> Result<Handle> {
        let handle = self.handle.ok_or(STATE)?;
        client.belongs(self.generation)?;
        Ok(handle)
    }
    /// Publish all CPU writes and register the mapping in AVS pool 3.
    pub async fn map<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
    ) -> Result<Handle> {
        if self.assigned() {
            return Err(BUSY);
        }
        client.checked(h)?;
        client.available()?;
        if region(&self.buffer)? != self.region {
            return Err(MEMORY);
        }
        let regions = [self.region];
        let map = Map {
            service: self.service,
            pool: Pool::Shared,
            virtual_address: false,
            regions: &regions,
        };
        client.validate(&map)?;
        self.buffer.sync_for_device(0, self.buffer.len());
        h.fence(Fence::DmaWrite);
        self.generation = client.generation();
        let reply = match client.command(h, &map).await {
            Ok(reply) => Handle::parse(self.service, reply),
            Err(e) => {
                if client.channel().state() == State::Running {
                    self.generation = 0;
                }
                return Err(e);
            }
        };
        let handle = client.resource(h, reply)?;
        self.handle = Some(handle);
        self.generation = client.claim();
        Ok(handle)
    }
    /// Unregister the region after all uses have completed. The remote
    /// handle is retained on rejection for an explicit retry.
    pub async fn unmap<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        client: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        let handle = self.checked(client)?;
        client.command(h, &Unmap { handle }).await?;
        client.release()?;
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
    pub fn recover<B: Barrier + ?Sized>(&mut self, h: &B, channel: &Controller<'_>) -> Result<()> {
        if self.generation == channel.generation()
            && (self.handle.is_some()
                || channel.state() != State::Running
                || channel.pending().is_some())
        {
            return Err(PEER);
        }
        self.reclaim(h);
        Ok(())
    }
    /// Construct a within-mapping reference for an out-of-band command.
    pub fn external(&self, offset: u32, bytes: u32) -> Result<External> {
        let handle = self.handle.ok_or(STATE)?;
        let data = self.region.subrange(offset, bytes).ok_or(RANGE)?;
        if !data.address.is_multiple_of(32) {
            return Err(RANGE);
        }
        Ok(External { handle, data })
    }
    /// Update a range after the last command referring to it completes.
    /// Use only where the peer will defer access until another command.
    /// The caller must hold a live mapping on the same DSP. Prefer
    /// [Self::upload_checked] when an APR lease is available.
    pub fn upload<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        offset: u32,
        src: &[u8],
    ) -> Result<External> {
        let external = self.external(offset, u32::try_from(src.len()).map_err(|_| RANGE)?)?;
        self.buffer.write_bytes(offset as usize, src);
        self.buffer.sync_for_device(offset as usize, src.len());
        h.fence(Fence::DmaWrite);
        Ok(external)
    }
    /// Apply a packed calibration batch to the matching service.
    pub async fn set<P: Packet + ?Sized, H: Hal + ?Sized>(
        &self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        target: Target,
        offset: u32,
        bytes: u32,
    ) -> Result<()> {
        self.checked(client)?;
        let value = self.external(offset, bytes)?;
        if target.service() != self.service {
            return Err(request(q6::Error::Handle));
        }
        client.set(h, target, Values::External(value)).await
    }
    /// Add or remove a caller-provided custom topology batch.
    pub async fn topology<P: Packet + ?Sized, H: Hal + ?Sized>(
        &self,
        h: &H,
        client: &mut Client<'_, '_, P>,
        offset: u32,
        bytes: u32,
        add: bool,
    ) -> Result<()> {
        self.checked(client)?;
        let range = self.external(offset, bytes)?;
        let command = if add {
            Topologies::Add(range)
        } else {
            Topologies::Remove(range)
        };
        client.command(h, &command).await?;
        Ok(())
    }
}
