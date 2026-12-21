//! Trusty secure memory endpoint. Decodes the grant tag and retains the
//! physical ranges in the order supplied by the FF-A lender.
#![forbid(unsafe_code)]
use hw::{Barrier, BusAddr, Fence, Hal, Kind, Segment};
use sim::Presence;
use trusty::{Id, Request, Transfer, Trusty};

/// Service capabilities.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Negotiated Trusty API.
    pub api: u32,
    /// Maximum outstanding grants.
    pub capacity: usize,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            api: trusty::CURRENT,
            capacity: 64,
        }
    }
}

/// One-shot faults applied to the next memory operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Reject before changing ownership.
    Reject,
    /// Reply lost after accepting a transfer.
    Lost,
    /// Report the first live grant handle for the next loan.
    Duplicate,
}

/// Effective borrower mapping.
#[derive(Debug)]
pub struct Grant {
    /// Firmware handle.
    pub id: Id,
    /// Secure heap class.
    pub protection_id: u32,
    /// Device-visible range.
    pub window: Segment,
    /// Constituent physical extents.
    pub pages: Vec<Segment>,
}

/// Software service. The transport's MMIO and FF-A descriptors are
/// independently exercised through trusty-smc-model.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    fault: Option<Injection>,
    uncertain: bool,
    last: u64,
    grants: Vec<Grant>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Start an empty service.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0),
            fault: None,
            uncertain: false,
            last: 0,
            grants: Vec::new(),
        }
    }
    /// Capabilities at construction time.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject one reply anomaly.
    pub fn inject(&mut self, fault: Injection) {
        self.fault = Some(fault);
    }
    /// Remove the endpoint while retaining the grant ledger.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// All mappings installed by the borrower.
    pub fn grants(&self) -> &[Grant] {
        &self.grants
    }
    /// Resolve a byte of a protected IOVA in the authorized class.
    pub fn translate(&self, protection_id: u32, iova: BusAddr) -> Option<BusAddr> {
        let g = self.grants.iter().find(|g| {
            g.protection_id == protection_id && (g.window.addr.0..g.window.end()).contains(&iova.0)
        })?;
        let mut n = iova.0 - g.window.addr.0;
        for s in &g.pages {
            if n < u64::from(s.len) {
                return Some(s.addr.offset(n));
            }
            n -= u64::from(s.len);
        }
        None
    }
    fn begin(&mut self) -> Result<Option<Injection>, Kind> {
        if !self.presence.is_present() || self.uncertain {
            return Err(Kind::Gone);
        }
        match self.fault.take() {
            Some(Injection::Reject) => Err(Kind::Device),
            other => Ok(other),
        }
    }
}
impl Trusty for Model {
    type Error = Kind;
    fn api(&self) -> u32 {
        self.cfg.api
    }
    fn share<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        segments: &[Segment],
        x: Transfer,
    ) -> Result<Id, Kind> {
        let fault = self.begin()?;
        let protection_id = x.tag as u32;
        let addr = BusAddr(x.tag >> 32);
        if !x.lend
            || x.read_only
            || !x.inner
            || x.cache != trusty::Cache::Cached
            || protection_id == 0
            || !addr.is_aligned(4096)
            || addr.0 < gs_secure_buffer::wire::BASE
            || segments.is_empty()
        {
            return Err(Kind::Invalid);
        }
        let mut bytes = 0u32;
        for (i, &seg) in segments.iter().enumerate() {
            if seg.len == 0
                || !seg.addr.is_aligned(4096)
                || !seg.len.is_multiple_of(4096)
                || seg.addr.0.checked_add(u64::from(seg.len)).is_none()
                || segments[..i]
                    .iter()
                    .chain(self.grants.iter().flat_map(|g| g.pages.iter()))
                    .any(|p| p.addr.0 < seg.end() && seg.addr.0 < p.end())
            {
                return Err(Kind::Invalid);
            }
            bytes = bytes.checked_add(seg.len).ok_or(Kind::Invalid)?;
        }
        let window = Segment::new(addr, bytes);
        if self.grants.len() >= self.cfg.capacity
            || window.end() > gs_secure_buffer::wire::END
            || self
                .grants
                .iter()
                .any(|g| g.window.addr.0 < window.end() && window.addr.0 < g.window.end())
        {
            return Err(Kind::Device);
        }
        h.fence(Fence::DmaWrite);
        self.last += 1;
        let id = Id(self.last);
        self.grants.push(Grant {
            id,
            protection_id,
            window,
            pages: segments.to_vec(),
        });
        match fault {
            Some(Injection::Lost) => {
                self.uncertain = true;
                Err(Kind::Gone)
            }
            Some(Injection::Duplicate) => Ok(self.grants[0].id),
            _ => Ok(id),
        }
    }
    fn grant_uncertain(&self) -> bool {
        self.uncertain
    }
    fn reclaim<H: Barrier + ?Sized>(&mut self, h: &H, id: Id) -> Result<(), Kind> {
        let fault = self.begin()?;
        let i = self
            .grants
            .iter()
            .position(|g| g.id == id)
            .ok_or(Kind::Invalid)?;
        self.grants.swap_remove(i);
        if fault == Some(Injection::Lost) {
            self.uncertain = true;
            return Err(Kind::Gone);
        }
        h.fence(Fence::DmaRead);
        Ok(())
    }
    fn pending(&self) -> Option<Request> {
        None
    }
    fn try_notify<H: Barrier + hw::Diag + ?Sized>(
        &mut self,
        _: &H,
        _: u32,
        _: u32,
    ) -> Result<Option<i32>, Kind> {
        Err(Kind::Unsupported)
    }
    fn call<H: Hal + ?Sized>(
        &mut self,
        _: &H,
        _: Request,
    ) -> impl Future<Output = Result<i32, Kind>> {
        core::future::ready(Err(Kind::Unsupported))
    }
}
