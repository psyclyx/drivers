//! Firmware-mediated Booker CI discovery, error reporting and restoration.
//! linux: bookerci.c bci_init_dt, bci_init_irq and process_errgsr.
use crate::{
    Domain, Domains, Fault, Interrupt, Invalid, Kind, Node, Record, Result, Slot, Unsupported,
    regs, wire,
};
use hw::{BusAddr, Diag, Reg, lifecycle::enter};
use smccc::Monitor;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Resources supplied.
    Attached,
    /// Node identities read.
    Discovered,
    /// Error reporting configured.
    Running,
    /// Original reporting controls restored.
    Stopped,
    /// Check for outstanding restoration.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Discovered => Configured,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// One node supplied by the resource owner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Resource {
    /// Physical routing ID, independent of the logical ID.
    pub id: u16,
    /// Offset from the configuration node.
    pub offset: u32,
}

/// Firmware and routing policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Physical address of the configuration node.
    pub base: BusAddr,
    /// Security banks available to the caller.
    pub domains: Domains,
}

const BANKS: [Domain; 2] = [Domain::Secure, Domain::NonSecure];
/// Register in one of two records per node.
const fn bank(r: Reg<u64>, domain: Domain) -> Reg<u64> {
    r.at(domain as usize, 0x100)
}
fn inspectable(kind: Kind, domains: Domains, r: Reg<u64>) -> bool {
    let off = r.offset;
    if off >= 0x4000 || !off.is_multiple_of(8) {
        return false;
    }
    if off == 0 {
        return true;
    }
    if (0x3000..0x3200).contains(&off) {
        let domain = if off < 0x3100 {
            Domain::Secure
        } else {
            Domain::NonSecure
        };
        if !domains.contains(domain) {
            return false;
        }
        if kind != Kind::Config {
            if kind.bank().is_none() {
                return false;
            }
            return match off & 255 {
                0 | 8 | 16 => true,
                24 | 32 => kind != Kind::Xp,
                40 => kind == Kind::Xp,
                _ => false,
            };
        }
    }
    let map = match kind {
        Kind::Config => {
            if off == regs::MPAM_S_ERR_INT_STATUS.offset && !domains.contains(Domain::Secure)
                || off == regs::MPAM_NS_ERR_INT_STATUS.offset
                    && !domains.contains(Domain::NonSecure)
            {
                return false;
            }
            regs::CONFIG
        }
        Kind::Hnf => regs::HOME,
        Kind::Hni => regs::IO,
        Kind::Mtsx => regs::MEMORY,
        Kind::Rnf | Kind::Rnd | Kind::Rni => regs::REQUEST,
        Kind::Xp => regs::CROSSPOINT,
        _ => return false,
    };
    hw::regmap::lookup(map, off).is_some_and(|h| h.byte == 0)
}
/// Bounded global summary, including reserved and undiscovered IDs.
#[derive(Debug)]
pub struct Pending {
    base: u32,
    interrupt: Interrupt,
    bits: [u64; regs::COUNT],
}
impl Pending {
    /// Hardware line being serviced.
    #[must_use]
    pub const fn interrupt(&self) -> Interrupt {
        self.interrupt
    }
    /// Unconsumed summary words.
    #[must_use]
    pub const fn words(&self) -> &[u64; regs::COUNT] {
        &self.bits
    }
    /// Number of remaining node records.
    #[must_use]
    pub fn remaining(&self) -> u32 {
        self.bits.iter().map(|v| v.count_ones()).sum()
    }
    /// First pending node, in Linux group and logical-ID order.
    #[inline]
    pub fn first(&self) -> Option<Slot> {
        self.bits
            .iter()
            .enumerate()
            .find(|&(_, &v)| v != 0)
            .map(|(bank, v)| Slot {
                bank: bank as u8,
                id: v.trailing_zeros() as u8,
            })
    }
}
/// One consumed summary bit. A failed clear is returned together with
/// the record because the low-half write may already have cleared it.
/// Mask the source and take a fresh snapshot after a failed clear.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Irq {
    /// Known node and outcome of the paired acknowledgement.
    Captured(Record, Result<()>),
    /// No resource for the reporting bit. Hardware remains untouched.
    Unmapped(Slot),
}
/// Stable routing view borrowed from a running controller.
#[derive(Clone, Copy)]
pub struct IrqHandle<'a> {
    base: u32,
    domains: Domains,
    nodes: &'a [Node],
}
impl IrqHandle<'_> {
    /// Read six 64-bit summaries, including the reserved word.
    #[inline]
    pub fn pending(
        &self,
        m: &mut (impl Monitor + ?Sized),
        interrupt: Interrupt,
    ) -> Result<Pending> {
        if !self.domains.contains(interrupt.domain) {
            return Err(Unsupported::Domain.into());
        }
        let mut bits = [0; regs::COUNT];
        for (i, out) in bits.iter_mut().enumerate() {
            *out = wire::status(m, self.base, interrupt.summary().at(i, 8))?;
        }
        Ok(Pending {
            base: self.base,
            interrupt,
            bits,
        })
    }
    /// Copy the first outstanding record, acknowledge its status and
    /// return both outcomes. A transport error before the first write
    /// leaves the bit available for another attempt.
    #[inline]
    pub fn take_irq(
        &self,
        m: &mut (impl Monitor + ?Sized),
        pending: &mut Pending,
    ) -> Result<Option<Irq>> {
        let interrupt = pending.interrupt;
        if pending.base != self.base || !self.domains.contains(interrupt.domain) {
            return Err(Invalid::Pending.into());
        }
        let Some(slot) = pending.first() else {
            return Ok(None);
        };
        let result = if let Some(&node) = self.nodes.iter().find(|n| n.slot() == Some(slot)) {
            let status_reg = bank(regs::ERRSTATUS, interrupt.domain);
            let status = wire::status(m, node.address, status_reg)?;
            let valid = status & (1 << 30) != 0;
            let xp = node.kind() == Kind::Xp;
            let address = if valid && status & (1 << 31) != 0 && !xp {
                Some(wire::payload(
                    m,
                    node.address,
                    bank(regs::ERRADDR, interrupt.domain),
                )?)
            } else {
                None
            };
            let misc = if valid && status & (1 << 26) != 0 {
                let reg = if xp { regs::XP_ERRMISC } else { regs::ERRMISC };
                Some(wire::payload(m, node.address, bank(reg, interrupt.domain))?)
            } else {
                None
            };
            let data = Record {
                interrupt,
                node,
                status,
                address,
                misc,
            };
            Irq::Captured(data, wire::store(m, node.address, status_reg, regs::CLEAR))
        } else {
            Irq::Unmapped(slot)
        };
        let bits = &mut pending.bits[usize::from(slot.bank)];
        *bits &= *bits - 1;
        Ok(Some(result))
    }
}
/// Owns the node inventory and a journal of changed error controls.
pub struct Controller<const N: usize> {
    cfg: Config,
    nodes: [Node; N],
    saved: [[Option<u64>; 2]; N],
    state: State,
}
impl<const N: usize> Controller<N> {
    /// Validate disjoint register apertures without calling firmware.
    /// Include the configuration node at offset zero.
    pub fn new(resources: [Resource; N], cfg: Config) -> Result<Self> {
        let mut nodes = [Node {
            id: 0,
            info: 0,
            address: 0,
        }; N];
        let mut root = false;
        for (i, r) in resources.into_iter().enumerate() {
            let address = wire::address(cfg.base.0, r.offset).ok_or(Invalid::Window)?;
            if nodes[..i].iter().any(|n| n.address == address) {
                return Err(Invalid::Duplicate.into());
            }
            root |= r.offset == 0;
            nodes[i] = Node {
                id: r.id,
                info: 0,
                address,
            };
        }
        if !root {
            return Err(Unsupported::Configuration.into());
        }
        Ok(Self {
            cfg,
            nodes,
            saved: [[None; 2]; N],
            state: State::Attached,
        })
    }
    /// Last lifecycle boundary.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Firmware resources and permitted security domains.
    #[must_use]
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Inventory in resource order, after successful discovery.
    pub fn nodes(&self) -> Option<&[Node; N]> {
        matches!(self.state, State::Discovered | State::Running).then_some(&self.nodes)
    }
    /// A partially committed register write may still need rollback.
    #[must_use]
    pub fn needs_restore(&self) -> bool {
        self.saved.iter().flatten().any(Option::is_some)
    }
    /// Read NODE_INFO from the supplied resources. Hardware determines
    /// the logical ID and mesh class of each node.
    pub fn discover(
        &mut self,
        h: &(impl Diag + ?Sized),
        m: &mut (impl Monitor + ?Sized),
    ) -> Result<()> {
        if self.state == State::Running || self.needs_restore() {
            return Err(Invalid::State.into());
        }
        let result = self.identify(m);
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Discovered
            } else {
                State::Failed
            },
        );
        result
    }
    fn identify(&mut self, m: &mut (impl Monitor + ?Sized)) -> Result<()> {
        for i in 0..N {
            let mut node = self.nodes[i];
            node.info = wire::status(m, node.address, regs::NODE_INFO)?;
            if (u64::from(node.address) == self.cfg.base.0) != (node.kind() == Kind::Config) {
                return Err(Unsupported::Configuration.into());
            }
            if node.kind().bank().is_some() {
                let slot = node.slot().ok_or(Unsupported::Logical(node.logical()))?;
                if self.nodes[..i].iter().any(|n| n.slot() == Some(slot)) {
                    return Err(Fault::Duplicate.into());
                }
            }
            self.nodes[i] = node;
        }
        Ok(())
    }
    /// Inspect one declared register on a discovered node. Addresses
    /// outside its register map or granted domain are rejected locally.
    pub fn inspect(
        &self,
        m: &mut (impl Monitor + ?Sized),
        index: usize,
        reg: Reg<u64>,
    ) -> Result<u64> {
        let nodes = self.nodes().ok_or(Invalid::State)?;
        let n = nodes.get(index).ok_or(Invalid::Index)?;
        if !inspectable(n.kind(), self.cfg.domains, reg) {
            return Err(Unsupported::Register.into());
        }
        wire::payload(m, n.address, reg)
    }
    /// Acquire the interconnect reporting controls. On a partial failure
    /// use [Self::restore] before reacquiring the node inventory.
    pub fn start(
        &mut self,
        h: &(impl Diag + ?Sized),
        m: &mut (impl Monitor + ?Sized),
    ) -> Result<()> {
        if self.state != State::Discovered {
            self.discover(h, m)?;
        }
        let result = self.enable(m);
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    fn enable(&mut self, m: &mut (impl Monitor + ?Sized)) -> Result<()> {
        for (n, prior) in self.nodes.iter().zip(self.saved.iter_mut()) {
            if !n.kind().managed() {
                continue;
            }
            for domain in BANKS {
                if !self.cfg.domains.contains(domain) {
                    continue;
                }
                let reg = bank(regs::ERRCTRL, domain);
                let old = wire::status(m, n.address, reg)?;
                if old & regs::ENABLE == regs::ENABLE {
                    continue;
                }
                prior[domain as usize] = Some(old);
                write_control(m, *n, reg, old | regs::ENABLE)?;
            }
        }
        Ok(())
    }
    /// Borrow a stable view. The borrow prevents power changes while
    /// an IRQ handler is installed.
    pub fn irq_handle(&self) -> Result<IrqHandle<'_>> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(IrqHandle {
            base: self.cfg.base.0 as u32,
            domains: self.cfg.domains,
            nodes: &self.nodes,
        })
    }
    /// Restore controls in reverse order, retaining any entries that
    /// still require restoration if the monitor reports a fault.
    pub fn restore(
        &mut self,
        h: &(impl Diag + ?Sized),
        m: &mut (impl Monitor + ?Sized),
    ) -> Result<()> {
        for (node, prior) in self.nodes.iter().zip(self.saved.iter_mut()).rev() {
            for domain in BANKS.into_iter().rev() {
                let saved = &mut prior[domain as usize];
                if let Some(value) = *saved {
                    if let Err(e) = write_control(m, *node, bank(regs::ERRCTRL, domain), value) {
                        enter(h, &mut self.state, State::Failed);
                        return Err(e);
                    }
                    *saved = None;
                }
            }
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Mask the parent interrupt first. Stop before powering down.
    /// Call [Self::start] to reprobe and restore error reporting.
    pub fn stop(
        &mut self,
        h: &(impl Diag + ?Sized),
        m: &mut (impl Monitor + ?Sized),
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.restore(h, m)
    }
}

fn write_control(
    m: &mut (impl Monitor + ?Sized),
    n: Node,
    reg: Reg<u64>,
    value: u64,
) -> Result<()> {
    wire::store(m, n.address, reg, value)?;
    if wire::status(m, n.address, reg)? != value {
        return Err(Fault::Control(n.id).into());
    }
    Ok(())
}
