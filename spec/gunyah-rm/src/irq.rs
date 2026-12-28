//! Lend interrupts.
use crate::{Vmid, Writer};

/// `VM_IRQ_ACCEPT`.
pub const ACCEPT: u32 = 0x5600_0050;
/// `VM_IRQ_LEND`.
pub const LEND: u32 = 0x5600_0051;
/// `VM_IRQ_RELEASE`.
pub const RELEASE: u32 = 0x5600_0052;
/// `VM_IRQ_RECLAIM`.
pub const RECLAIM: u32 = 0x5600_0053;
/// `VM_IRQ_NOTIFY`.
pub const NOTIFY: u32 = 0x5600_0054;

/// The request of [`LEND`]. The reply is a handle.
pub fn lend(w: &mut Writer<'_>, to: Vmid, virq: u32, label: u32) {
    w.half(to).half(0).word(virq).word(label);
}
/// The request of [`ACCEPT`]. Without a number the resource manager picks
/// one and returns it.
pub fn accept(w: &mut Writer<'_>, handle: u32, virq: Option<u32>) {
    w.word(handle).word(virq.unwrap_or(u32::MAX));
}
/// Who hears about an interrupt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tell<'a> {
    /// Tell these machines that they can accept it.
    Lent(&'a [Vmid]),
    /// Tell the owner that it is released.
    Released,
    /// Tell the owner that it is accepted.
    Accepted,
}
/// The request of [`NOTIFY`]. linux: `gh_rm_vm_irq_notify()`.
pub fn notify(w: &mut Writer<'_>, handle: u32, tell: Tell<'_>) {
    let flags = match tell {
        Tell::Lent(_) => 1,
        Tell::Released => 2,
        Tell::Accepted => 4,
    };
    w.word(handle).word(flags);
    if let Tell::Lent(to) = tell {
        w.half(to.len() as u16).half(0);
        for vmid in to {
            w.half(*vmid).half(0);
        }
    }
}
