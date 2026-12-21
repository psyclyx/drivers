//! WDI2 memory layout and mapping between the two I/O address spaces.
//! linux: qcacld-3.0/core/dp/htt/{htt.c,htt_tx.c,htt_rx.c} and
//! txrx/ol_txrx_ipa.c. The host establishes all IOMMU translations.

use crate::{Invalid, Result, ce, error::MEMORY, htt, regs as r};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Segment};
use qcom_gsi::offload::{Wdi2, WifiRx};

/// SNOC source engine reserved for IPA.
pub const ENGINE: usize = 5;
/// Native CE5 source producer register relative to the WMAC window.
/// Map this word writable in the IPA domain.
pub const CE_DOORBELL: usize = r::SR_WR_INDEX.offset + ENGINE * r::STRIDE;
/// One preconstructed HTT transmit buffer.
pub const SLOT: usize = 2048;
/// Three coherent index words, each on its own cache line.
pub const INDICES: usize = 3 * 64;

/// Host allocation and accelerator limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Power-of-two completion depth. One entry stays empty.
    pub tx_entries: u16,
    /// CE5 source entries.
    pub ce_entries: u16,
    /// First MSDU ID outside the normal host descriptor bank.
    pub partition: u16,
    /// GSI writeback threshold.
    pub moderation: u8,
}
impl Config {
    /// linux: cfg_ipa.h, cfg_dp.h and ce_assignment.h for WCN3990.
    pub const LINUX: Self = Self {
        tx_entries: 512,
        ce_entries: 2048,
        partition: 3000,
        moderation: 8,
    };
    /// Check the host and offload tag spaces and derive both RX ring
    /// depths from the actual HTT receive-pool fill level.
    pub fn layout(self, data: htt::Config) -> Result<Layout> {
        if !data.rx.valid()
            || data.rx.fill < 2
            || data.rx.reorder != htt::Reorder::Firmware
            || data.tx == 0
            || data.tx > self.partition
            || !(2..=2048).contains(&self.tx_entries)
            || !self.tx_entries.is_power_of_two()
            || !(2..=2048).contains(&self.ce_entries)
            || !self.ce_entries.is_power_of_two()
            || self.partition.checked_add(self.tx_entries - 1).is_none()
            || self.moderation >= 32
        {
            return Err(Invalid::Ring.into());
        }
        let rx = usize::from(data.rx.fill.next_power_of_two());
        Ok(Layout {
            tx: usize::from(self.tx_entries) * 8,
            ce: usize::from(self.ce_entries) * 16,
            rx: rx * 16,
            returns: rx * 8,
            pool: usize::from(self.tx_entries - 1) * SLOT,
        })
    }
}

/// Allocation sizes in bytes. Align each ring to its full byte size
/// when using the same mappings in both devices.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// TX completion addresses.
    pub tx: usize,
    /// CE5 source descriptors.
    pub ce: usize,
    /// RX ready descriptors.
    pub rx: usize,
    /// RX2 completed addresses.
    pub returns: usize,
    /// Contiguous TX slots, aligned to [`SLOT`].
    pub pool: usize,
}

/// Caller mappings in the WLAN domain. The caller keeps them disjoint
/// from CE, firmware and user payloads. Offload allocations are checked
/// against one another and the shared HTT pool during construction.
pub struct Buffers<D> {
    /// TX completion addresses.
    pub tx: D,
    /// CE5 source descriptors.
    pub ce: D,
    /// RX indication ring.
    pub rx: D,
    /// RX2 pool return ring.
    pub returns: D,
    /// Three coherent index words, [`INDICES`] bytes.
    pub indices: D,
    /// Shared TX storage.
    pub pool: D,
}

/// Mappings to pin from reservation until teardown. All addresses
/// below are in the WLAN domain. Both payload pools must have the
/// same addresses in the IPA domain because their pointers travel in
/// descriptors. Ring and index addresses may be translated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Resources {
    /// Transfer ring for the IPA TX consumer.
    pub tx: Segment,
    /// Event ring for the IPA TX consumer.
    pub ce: Segment,
    /// Transfer ring for the IPA RX producer.
    pub rx: Segment,
    /// Event ring for the IPA RX producer.
    pub returns: Segment,
    /// Coherent writebacks, TX CE, RX read and RX2 done in that order.
    pub indices: Segment,
    /// Shared TX slots.
    pub pool: Segment,
    /// Receive slots borrowed from HTT.
    pub receive: Segment,
    moderation: u8,
}

/// Bases in IPA's address space. Each describes the corresponding
/// region of [`Resources`] without changing its length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Aliases {
    /// TX completion pointers.
    pub tx: BusAddr,
    /// CE source ring.
    pub ce: BusAddr,
    /// RX ready entries.
    pub rx: BusAddr,
    /// RX2 return entries.
    pub returns: BusAddr,
    /// Base of the three coherent index words.
    pub indices: BusAddr,
    /// Mapped native CE5 producer register, [`CE_DOORBELL`].
    pub ce_doorbell: BusAddr,
}

/// The two GSI transfer doorbells as mapped in WLAN's domain. Map
/// the TX consumer and RX producer transfer words, in that order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Doorbells {
    /// TX buffer completions reported by firmware.
    pub tx: BusAddr,
    /// RX ready descriptors reported by firmware.
    pub rx: BusAddr,
}

/// Two peer configurations for the host's IPA/GSI owners.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Peers {
    /// IPA to Wi-Fi consumer.
    pub tx: Wdi2,
    /// Wi-Fi to IPA producer.
    pub rx: Wdi2,
}

fn disjoint(all: &[Segment]) -> Result<()> {
    for (i, s) in all.iter().enumerate() {
        if s.addr.0 == 0
            || s.len == 0
            || s.addr.0.checked_add(u64::from(s.len)).is_none()
            || all[..i].iter().any(|&t| crate::ctrl::overlap(*s, t))
        {
            return Err(MEMORY);
        }
    }
    Ok(())
}

impl Resources {
    pub(super) const fn exclusive(self) -> [Segment; 6] {
        [
            self.tx,
            self.ce,
            self.rx,
            self.returns,
            self.indices,
            self.pool,
        ]
    }
    pub(super) const fn mappings(self, bells: Doorbells) -> [Segment; 8] {
        [
            self.tx,
            self.ce,
            self.rx,
            self.returns,
            self.indices,
            self.pool,
            Segment::new(bells.tx, 4),
            Segment::new(bells.rx, 4),
        ]
    }
    pub(super) fn rx_read(self) -> BusAddr {
        self.indices.addr.offset(64)
    }
    pub(super) fn rx_done(self) -> BusAddr {
        self.indices.addr.offset(128)
    }
    pub(super) fn check_bells(self, bells: Doorbells) -> Result<()> {
        for a in [bells.tx, bells.rx] {
            if !a.is_aligned(4) || !ce::valid_range(a, 4) {
                return Err(MEMORY);
            }
        }
        disjoint(&[
            self.tx,
            self.ce,
            self.rx,
            self.returns,
            self.indices,
            self.pool,
            self.receive,
            Segment::new(bells.tx, 4),
            Segment::new(bells.rx, 4),
        ])
    }
    /// Use one I/O address space for DRAM. Supply the separate
    /// mapping of the CE5 producer register in IPA's address space.
    #[must_use]
    pub const fn shared(self, ce_doorbell: BusAddr) -> Aliases {
        Aliases {
            tx: self.tx.addr,
            ce: self.ce.addr,
            rx: self.rx.addr,
            returns: self.returns.addr,
            indices: self.indices.addr,
            ce_doorbell,
        }
    }
    /// Validate IPA-side ring alignment and all aliases before starting
    /// either channel. IPA derives its RX metadata register from the
    /// selected endpoint. Supply the corresponding QMAP multiplex ID.
    pub fn peers(self, a: Aliases, mux: u8) -> Result<Peers> {
        let tx = Segment::new(a.tx, self.tx.len);
        let ce = Segment::new(a.ce, self.ce.len);
        let rx = Segment::new(a.rx, self.rx.len);
        let returns = Segment::new(a.returns, self.returns.len);
        let indices = Segment::new(a.indices, self.indices.len);
        disjoint(&[
            tx,
            ce,
            rx,
            returns,
            indices,
            self.pool,
            self.receive,
            Segment::new(a.ce_doorbell, 4),
        ])?;
        let tx = Wdi2 {
            transfers: tx,
            events: ce,
            write_index: a.ce_doorbell,
            rx: None,
            moderation: self.moderation,
        };
        let rx = Wdi2 {
            transfers: rx,
            events: returns,
            write_index: a.indices.offset(128),
            rx: Some(WifiRx {
                read_index: a.indices.offset(64),
                metadata: 0,
                mux,
            }),
            moderation: self.moderation,
        };
        if tx.scratch().is_none() || rx.scratch().is_none() {
            return Err(MEMORY);
        }
        Ok(Peers { tx, rx })
    }
}

impl<D: DmaBuffer> Buffers<D> {
    /// Validate both directions and obtain all regions before publishing
    /// any descriptor to either device.
    pub fn validate<const N: usize>(
        &self,
        cfg: Config,
        data: &htt::Data<D, N>,
    ) -> Result<Resources> {
        let l = cfg.layout(data.config())?;
        let region =
            |d: &D, n: usize, a: u64| ce::check(d, n, a).map(|b| Segment::new(b, n as u32));
        let r = Resources {
            tx: region(&self.tx, l.tx, 8)?,
            ce: region(&self.ce, l.ce, 16)?,
            rx: region(&self.rx, l.rx, 16)?,
            returns: region(&self.returns, l.returns, 8)?,
            indices: region(&self.indices, INDICES, 64)?,
            pool: region(&self.pool, l.pool, SLOT as u64)?,
            receive: data.receive_slots(),
            moderation: cfg.moderation,
        };
        let [bank, pool, index] = data.mappings();
        disjoint(&[
            r.tx, r.ce, r.rx, r.returns, r.indices, r.pool, bank, pool, index,
        ])?;
        Ok(r)
    }

    // linux: htt_tx_ipa_uc_wdi_tx_buf_alloc and ce_service.c
    // CE_IPA_RING_INIT. Prebuild both HTT pointers, leaving TSO fields,
    // CE addresses and one completion entry clear.
    pub(super) fn prepare(&mut self, cfg: Config, r: Resources, h: &(impl Barrier + ?Sized)) {
        self.tx.zero(0, r.tx.len as usize);
        self.ce.zero(0, r.ce.len as usize);
        self.pool.zero(0, r.pool.len as usize);
        self.rx.zero(0, r.rx.len as usize);
        self.returns.zero(0, r.returns.len as usize);
        self.indices.zero(0, INDICES);
        for slot in 0..cfg.tx_entries - 1 {
            let off = usize::from(slot) * SLOT;
            let addr = r.pool.addr.offset(off as u64).0;
            self.tx.write_u64_le(usize::from(slot) * 8, addr);
            self.pool.write_u32_le(off, 0x07c0_4001);
            self.pool
                .write_u32_le(off + 4, u32::from(cfg.partition + slot) << 16);
            self.pool.write_u32_le(off + 8, (addr + 20) as u32);
            self.pool.write_u32_le(off + 12, (addr >> 32) as u32);
            self.pool.write_u32_le(off + 16, u32::MAX);
            self.pool.write_u32_le(off + 44, (addr + 64) as u32);
        }
        for i in 0..usize::from(cfg.ce_entries) {
            self.ce.write_u32_le(i * 16 + 4, 0x0040_00a0);
            self.ce.write_u32_le(i * 16 + 8, 128);
        }
        for (buffer, area) in self.regions(r) {
            buffer.sync_for_device(0, area.len as usize);
        }
        h.fence(Fence::DmaWrite);
    }
    fn regions(&self, r: Resources) -> [(&D, Segment); 6] {
        [
            (&self.tx, r.tx),
            (&self.ce, r.ce),
            (&self.rx, r.rx),
            (&self.returns, r.returns),
            (&self.indices, r.indices),
            (&self.pool, r.pool),
        ]
    }
    pub(super) fn reclaim(&self, r: Resources, h: &(impl Barrier + ?Sized)) {
        for (buffer, area) in self.regions(r) {
            buffer.sync_for_cpu(0, area.len as usize);
        }
        h.fence(Fence::DmaRead);
    }
}
