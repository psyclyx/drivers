//! WCN3990 Copy Engines. A pipe owns the descriptor ring followed by
//! staging space for every slot. Coherent DDR read indices are separate.
//!
//! linux: ath10k/ce.c, ath10k/snoc.c, ath10k/ce.h.
//! All bus addresses must remain valid until remote stop or isolation.

mod descriptor;
mod irq;
mod pipe;
use crate::{
    Depths, Engine, Error, Invalid, Profile, Result,
    error::MEMORY,
    regs as r,
    target::{HOST, INDEX_BYTES},
};
pub(crate) use descriptor::Classifier;
pub use descriptor::{Descriptor, MAX_ADDRESS, valid_range};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio, Reg, Register, mmio::Access};
pub use irq::{Irq, IrqHandle};
pub use pipe::{Pipe, PipeState};

/// Host memory. Supply eight pairwise disjoint CE mappings ordered
/// according to [`Engine::ALL`] and a separate coherent index table.
pub struct Buffers<D> {
    /// Descriptors and staging for each host-owned engine.
    pub pipes: [D; HOST],
    /// DDR read indices, [`INDEX_BYTES`] bytes aligned to four bytes.
    pub indices: D,
}

pub(crate) fn check(buffer: &impl DmaBuffer, len: usize, align: u64) -> Result<BusAddr> {
    let base = buffer.bus_addr();
    if buffer.len() < len || !base.is_aligned(align) || !valid_range(base, len) {
        return Err(MEMORY);
    }
    Ok(base)
}

#[inline]
pub(crate) fn read<T: Access + Register>(m: &impl Mmio, reg: Reg<T>) -> Result<T> {
    let raw = m.read(reg);
    if raw.is_all_ones() {
        Err(Error::Gone)
    } else {
        Ok(raw)
    }
}

// linux: ath10k_ce_init_src_ring and ath10k_ce_init_dest_ring.
// CE5 uses the ordinary source layout with a GSI-owned producer.
pub(crate) fn program(
    m: &impl Mmio,
    i: usize,
    addr: u64,
    entries: u32,
    source: Option<u32>,
) -> Result<()> {
    let ctrl = r::CTRL1.at(i, r::STRIDE);
    let mut value = read(m, ctrl)?.with(r::Control::RRI, 1);
    let (lo, hi, size, watermark) = if let Some(limit) = source {
        value = value
            .with(r::Control::DMAX, limit)
            .with(r::Control::SRC_RING_BYTE_SWAP, 0);
        (
            r::SR_BASE_ADDR_LO,
            r::SR_BASE_ADDR_HI,
            r::SR_SIZE,
            r::SR_WATERMARK,
        )
    } else {
        value = value.with(r::Control::DST_RING_BYTE_SWAP, 0);
        (
            r::DR_BASE_ADDR_LO,
            r::DR_BASE_ADDR_HI,
            r::DR_SIZE,
            r::DR_WATERMARK,
        )
    };
    let hi = hi.at(i, r::STRIDE);
    // Destination high address shares a word with target firmware.
    let old = if source.is_some() {
        0
    } else {
        read(m, hi)? & !0x1f
    };
    m.write(lo.at(i, r::STRIDE), addr as u32);
    m.write(hi, old | (addr >> 32) as u32);
    m.write(size.at(i, r::STRIDE), entries);
    m.write(ctrl, value);
    m.write(watermark.at(i, r::STRIDE), entries);
    Ok(())
}

impl<D: DmaBuffer> Buffers<D> {
    /// Check the complete arrangement without touching memory or hardware.
    pub fn validate(&self, depths: Depths) -> Result<()> {
        if !depths.valid() {
            return Err(Invalid::Ring.into());
        }
        let mut spans = [(0u64, 0u64); HOST + 1];
        let addr = check(&self.indices, INDEX_BYTES, 4)?.0;
        spans[0] = (addr, addr + INDEX_BYTES as u64);
        for id in Engine::ALL {
            let i = id.index();
            let n = depths.bytes(id);
            let base = check(&self.pipes[i], n, 8)?.0;
            let end = base + n as u64;
            if spans[..=i].iter().any(|&(a, b)| base < b && a < end) {
                return Err(MEMORY);
            }
            spans[i + 1] = (base, end);
        }
        Ok(())
    }
}

/// The host-owned engine set and its shared read-index page.
pub(crate) struct Engines<D> {
    pub(crate) profile: Profile,
    pipes: [Pipe<D>; HOST],
    indices: D,
    wmi: Option<(u32, usize)>,
}
impl<D: DmaBuffer> Engines<D> {
    pub(crate) fn new(buffers: Buffers<D>, depths: Depths, profile: Profile) -> Result<Self> {
        buffers.validate(depths)?;
        let Buffers {
            pipes: [control, data, event, command, tx, data2, data3, log],
            indices,
        } = buffers;
        let pipe = |id, b| Pipe::new(b, id, depths.entries(id));
        Ok(Self {
            profile,
            pipes: [
                pipe(Engine::Control, control)?,
                pipe(Engine::Data, data)?,
                pipe(Engine::Event, event)?,
                pipe(Engine::Command, command)?,
                pipe(Engine::Transmit, tx)?,
                pipe(Engine::Data2, data2)?,
                pipe(Engine::Data3, data3)?,
                pipe(Engine::Log, log)?,
            ],
            indices,
            wmi: None,
        })
    }
    pub(crate) fn index_table(&self) -> BusAddr {
        self.indices.bus_addr()
    }
    pub(crate) fn owns(&self, segment: hw::Segment) -> bool {
        let hit = |other| super::ctrl::overlap(segment, other);
        hit(hw::Segment::new(
            self.indices.bus_addr(),
            INDEX_BYTES as u32,
        )) || self.pipes.iter().any(|p| hit(p.mapping()))
    }
    pub(crate) fn into_buffers(self) -> Buffers<D> {
        Buffers {
            pipes: self.pipes.map(Pipe::into_buffer),
            indices: self.indices,
        }
    }
    // linux: ath10k_htc_notify_tx_completion delays unmapping CE3 on
    // WCN3990 because its read index can advance early. Our staging
    // memory stays mapped. Wait for the target's sole WMI credit or
    // confirmed isolation before clearing any transient key material.
    pub(crate) fn release_wmi(&mut self) {
        if let Some((index, bytes)) = self.wmi.take() {
            self.pipes[Engine::Command.index()].scrub(index, bytes);
        }
    }
    pub(crate) fn ready(&self) -> bool {
        Engine::TX
            .iter()
            .all(|&id| self.pipes[id.index()].outstanding() == 0)
    }

    // linux: ath10k_ce_alloc_rri and ath10k_snoc_init_pipes.
    pub(crate) fn configure(&mut self, m: &impl Mmio, h: &(impl Barrier + ?Sized)) -> Result<()> {
        read(m, r::CE_WRAP_INTR_SUM)?;
        self.interrupts(m, false)?;
        self.indices.zero(0, INDEX_BYTES);
        for pipe in &mut self.pipes {
            pipe.adopt(m)?;
            let id = pipe.engine();
            let index = pipe.state().head;
            let word = if id.source() { index } else { index << 16 };
            self.indices.write_u32_le(id as usize * 4, word);
        }
        self.indices.sync_for_device(0, INDEX_BYTES);
        h.fence(Fence::DmaWrite);
        let addr = self.indices.bus_addr().0;
        m.write(r::CE_RRI_LOW, addr as u32);
        m.write(r::CE_RRI_HIGH, (addr >> 32) as u32);
        for pipe in &self.pipes {
            pipe.program(m)?;
        }
        for id in Engine::RX {
            self.pipes[id.index()].refill(m, h, self.profile)?;
        }
        self.interrupts(m, true)
    }

    pub(crate) fn interrupts(&self, m: &impl Mmio, enable: bool) -> Result<()> {
        for pipe in &self.pipes {
            let id = pipe.engine();
            irq::mask(m, id, enable && id != Engine::Transmit)?;
        }
        read(m, r::CE_WRAP_INTR_SUM)?;
        Ok(())
    }
    pub(crate) fn event_ready(&self, h: &(impl Barrier + ?Sized)) -> Result<bool> {
        Ok(self.pipes[Engine::Event.index()].completed(h)?.is_some())
    }
    #[inline]
    pub(crate) fn receive(
        &mut self,
        m: &impl Mmio,
        h: &(impl Barrier + ?Sized),
        id: Engine,
        dst: &mut [u8],
    ) -> Result<Option<usize>> {
        self.pipes[id.index()].receive_for(m, h, dst, self.profile)
    }
    #[inline]
    pub(crate) fn submit(
        &mut self,
        m: &impl Mmio,
        h: &(impl Barrier + ?Sized),
        id: Engine,
        tx: Transfer<'_>,
        class: Option<Classifier>,
    ) -> Result<()> {
        let pipe = &mut self.pipes[id.index()];
        if pipe.free() < tx.descriptors() {
            pipe.reclaim(m, h, &self.indices)?;
        }
        let slot = pipe.state().tail;
        pipe.submit_for(m, h, tx, self.profile, class)?;
        if id == Engine::Command {
            self.wmi = Some((slot, tx.header.len() + tx.body.len()));
        }
        Ok(())
    }
    #[inline]
    pub(crate) fn reclaim(
        &mut self,
        m: &impl Mmio,
        h: &(impl Barrier + ?Sized),
        id: Engine,
    ) -> Result<u32> {
        self.pipes[id.index()].reclaim(m, h, &self.indices)
    }
}

/// One host-to-target CE transaction. The driver stages `header` and
/// `body` contiguously. An optional prefetch segment forms the second
/// descriptor of a gathered HTT transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Transfer<'a> {
    /// Endpoint or descriptor metadata (12 bits).
    pub metadata: u16,
    /// Optional HTC framing bytes.
    pub header: &'a [u8],
    /// HTC payload or HTT command prefix.
    pub body: &'a [u8],
    /// First bytes of a mapped transmit packet, valid until completion.
    pub prefetch: Option<hw::Segment>,
}
impl Transfer<'_> {
    /// Space needed on the source ring.
    #[must_use]
    pub const fn descriptors(self) -> u32 {
        if self.prefetch.is_some() { 2 } else { 1 }
    }
}
