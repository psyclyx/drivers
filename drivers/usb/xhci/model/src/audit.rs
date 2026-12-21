//! Shared fence and DMA cache checks for xHCI controller scenarios.
use crate::XhciModel;
use sim::Sim;

use crate::layout::{
    DB_BASE, DB_STRIDE, MMIO_LEN, OP_BASE, PORT_BASE, PORT_STRIDE, RT_BASE, XECP_BASE,
};
use hw::regmap::{RegInfo, Shape};
use xhci::regs::{IR_SET_BASE, IR_SET_STRIDE, XHCI_CAP, XHCI_DB, XHCI_OP, XHCI_RT};
const PORTS: usize = (XECP_BASE - PORT_BASE) / PORT_STRIDE;
const INTRS: usize = (DB_BASE - RT_BASE - IR_SET_BASE) / IR_SET_STRIDE;
const DBS: usize = (MMIO_LEN - DB_BASE) / DB_STRIDE;
const N: usize = XHCI_CAP.len() + XHCI_OP.len() + XHCI_RT.len() + XHCI_DB.len();
const ROWS: [RegInfo; N] = {
    let maps = [
        (XHCI_CAP, 0, 0),
        (XHCI_OP, OP_BASE, PORTS),
        (XHCI_RT, RT_BASE, INTRS),
        (XHCI_DB, DB_BASE, DBS),
    ];
    let mut rows = [XHCI_CAP[0]; N];
    let (mut region, mut n) = (0, 0);
    while region < maps.len() {
        let (map, base, count) = maps[region];
        let mut index = 0;
        while index < map.len() {
            let mut row = map[index];
            row.offset += base;
            if let Shape::Array { stride, .. } = row.shape {
                row.shape = Shape::Array { count, stride };
            }
            rows[n] = row;
            n += 1;
            index += 1;
        }
        region += 1;
    }
    rows
};

/// Place the four `regs!` maps into the model BAR at compile time.
/// Bound array rows by the next region so extended capabilities never
/// alias a port and a doorbell never decodes as an interrupter. The
/// individual test instance must fit inside these synthetic regions.
/// For a live instance, also verify the geometry using [`bar_map`].
pub const BAR: hw::regmap::RegMap = &ROWS;

/// Check model capabilities against [`BAR`] and return its register map.
#[must_use]
pub fn bar_map(caps: &xhci::regs::Capabilities) -> hw::regmap::RegMap {
    assert_eq!(
        (caps.op_base(), caps.rt_base(), caps.db_base()),
        (OP_BASE, RT_BASE, DB_BASE)
    );
    assert!(usize::from(caps.max_ports()) <= PORTS);
    assert!(usize::from(caps.max_interrupters()) <= INTRS);
    assert!(usize::from(caps.max_slots()) < DBS);
    BAR
}

/// `probe`'s fence and sync auditors over everything `sim` recorded,
/// printing each finding with the decoded records it spans.
pub fn assert_audit_clean(sim: &Sim<XhciModel>, caps: &xhci::regs::Capabilities) {
    use probe::{audit, decode};
    let t = sim.records();
    let map = bar_map(caps);
    let unfenced: Vec<_> = audit::fences(&t, map).collect();
    for f in &unfenced {
        eprintln!(
            "{f}\n{}",
            decode::with(map).span(&t, f.dma.saturating_sub(2), f.write)
        );
    }
    let unsynced: Vec<_> = audit::sync(&t, map).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read.saturating_sub(4), read),
        };
        eprintln!("{u}\n{}", decode::with(map).span(&t, from, to));
    }
    assert_eq!(
        unfenced,
        [],
        "xhci: register writes not ordered after DMA writes"
    );
    assert_eq!(unsynced, [], "xhci: DMA accesses without cache maintenance");
}
