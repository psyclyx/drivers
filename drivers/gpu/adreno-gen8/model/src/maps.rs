//! The SMMU as two context banks see it: which page is where, and who may do
//! what. Page tables as such belong to the SMMU's driver.
use hw::BusAddr;
use iommu::prot::Prot;
use std::collections::BTreeMap;

const PAGE: u64 = 4096;

/// Who asked.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Client {
    /// The command processor.
    CommandProcessor,
    /// What stands for the shader core, through the shared cache.
    Shader,
}

/// A refused access of a stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fault {
    /// The address.
    pub va: u64,
    /// Whether it was a write.
    pub write: bool,
    /// Who asked.
    pub client: Client,
    /// The table then in use.
    pub ttbr0: u64,
    /// What `CONTEXTIDR` held.
    pub tag: u32,
}

#[derive(Debug, Clone, Copy)]
struct Page {
    pa: u64,
    prot: Prot,
}

/// Both banks.
#[derive(Debug, Default)]
pub struct Maps {
    tables: BTreeMap<u64, BTreeMap<u64, Page>>,
    gmu: BTreeMap<u32, u64>,
    /// The live table.
    pub(crate) ttbr0: u64,
    pub(crate) tag: u32,
    on: bool,
    stall: bool,
    /// A fault holds its transaction.
    pub(crate) stalled: bool,
    /// Refused accesses of streams, in order.
    pub faults: Vec<Fault>,
}

impl Maps {
    pub(crate) fn new(stall: bool) -> Self {
        Self {
            stall,
            ..Self::default()
        }
    }
    pub(crate) fn start(&mut self, ttbr0: u64) {
        (self.on, self.ttbr0, self.tag, self.stalled) = (true, ttbr0, 0, false);
    }
    pub(crate) fn power_lost(&mut self) {
        (self.on, self.stalled) = (false, false);
    }
    /// Map pages in the space `ttbr0` names.
    pub fn map(&mut self, ttbr0: u64, va: u64, pa: BusAddr, len: u64, prot: Prot) {
        let table = self.tables.entry(ttbr0).or_default();
        for at in (0..len).step_by(PAGE as usize) {
            let pa = pa.0 + at;
            table.insert((va + at) / PAGE, Page { pa, prot });
        }
    }
    /// Map pages in every space there is.
    pub fn map_everywhere(&mut self, va: u64, pa: BusAddr, len: u64, prot: Prot) {
        for ttbr0 in self.tables.keys().copied().collect::<Vec<_>>() {
            self.map(ttbr0, va, pa, len, prot);
        }
    }
    /// Forget a space. Using it from now on is refused everywhere.
    pub fn retire(&mut self, ttbr0: u64) {
        self.tables.remove(&ttbr0);
    }
    /// Map a page range for the GMU.
    pub fn map_gmu(&mut self, va: u32, pa: BusAddr, len: usize) {
        for at in (0..len as u64).step_by(PAGE as usize) {
            self.gmu
                .insert(va / PAGE as u32 + (at / PAGE) as u32, pa.0 + at);
        }
    }
    /// Where the GMU finds `va`.
    pub(crate) fn gmu(&self, va: u32) -> Option<BusAddr> {
        let page = self.gmu.get(&(va / PAGE as u32))?;
        self.on.then(|| BusAddr(page + u64::from(va) % PAGE))
    }
    fn find(&self, ttbr0: u64, va: u64) -> Option<Page> {
        let page = self.tables.get(&ttbr0)?.get(&(va / PAGE))?;
        self.on.then_some(*page)
    }
    /// Where a privileged packet finds `va`.
    pub(crate) fn kernel(&self, ttbr0: u64, va: u64) -> Option<BusAddr> {
        self.find(ttbr0, va).map(|p| BusAddr(p.pa + va % PAGE))
    }
    /// An access of the GPU's. `None` if it is refused; one of a stream is
    /// then recorded, and holds everything up if the bank is set so.
    pub(crate) fn access(
        &mut self,
        va: u64,
        write: bool,
        privileged: bool,
        client: Client,
    ) -> Option<BusAddr> {
        let need = if write { Prot::WRITE } else { Prot::READ };
        let page = self
            .find(self.ttbr0, va)
            .filter(|p| p.prot.contains(need) && (privileged || !p.prot.contains(Prot::PRIV)));
        if page.is_none() && !privileged {
            self.faults.push(Fault {
                va,
                write,
                client,
                ttbr0: self.ttbr0,
                tag: self.tag,
            });
            self.stalled |= self.stall;
        }
        page.map(|p| BusAddr(p.pa + va % PAGE))
    }
}
