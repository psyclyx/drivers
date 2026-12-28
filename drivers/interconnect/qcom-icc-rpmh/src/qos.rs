//! Static arbitration. linux: qnoc-qos.c qcom_icc_set_qos.
use crate::{Error, Fault, Noc, Result, canoe::NODES, topology::Qos};
use hw::{Mmio, Reg};

hw::bitfield! {
    /// Main control of a QoS generator.
    pub struct Main(u32) {
        /// Do not take the priority from the request.
        FIXED: [24],
        /// Priority of requests that carry none.
        PRIORITY: [4..7],
        /// Forward urgent messages.
        URGENT: [3],
    }
}
hw::regs! {
    /// Generators of any window. linux: ICC_QNOC_QOSGEN_TYPE_RPMH.
    pub map QOS {
        /// Main control.
        QOSGEN_MAINCTL_LO: Main = 0x8, array(339, 0x1000), unordered;
    }
}
const MASK: u32 = 1 << 24 | 7 << 4 | 1 << 3;

/// Register of the port at `port`.
#[must_use]
pub const fn register(port: usize) -> Reg<Main> {
    Reg::new(port + QOSGEN_MAINCTL_LO.offset)
}
/// Value for one node.
#[must_use]
pub fn value(q: &Qos) -> u32 {
    u32::from(q.fixed) << 24 | u32::from(q.priority & 7) << 4 | u32::from(q.urgent) << 3
}
/// Program every node of one provider through its register window. The
/// interconnect must be held with [`crate::Direct::hold`] and the QoS clocks
/// of the provider must run. Returns the number of ports.
/// linux: qcom_icc_rpmh_configure_qos.
pub fn apply(m: &impl Mmio, noc: Noc) -> Result<usize> {
    let mut n = 0;
    for q in NODES
        .iter()
        .filter(|n| n.noc == noc)
        .filter_map(|n| n.qos.as_ref())
    {
        for &p in q.ports {
            let r = register(p);
            let old = read(m, r)?;
            m.write(r, Main(old & !MASK | value(q)));
            // Drains the write before the clocks go off.
            if read(m, r)? & MASK != value(q) {
                return Err(Fault::Readback(r.offset).into());
            }
            n += 1;
        }
    }
    Ok(n)
}
fn read(m: &impl Mmio, r: Reg<Main>) -> Result<u32> {
    match m.read(r).0 {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
