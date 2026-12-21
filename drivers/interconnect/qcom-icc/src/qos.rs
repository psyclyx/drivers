//! Static arbitration policy. Requires the QoS clocks during programming.
use crate::{
    Error, Fault, Result,
    holi::NODES,
    regs::{BIMC_STRIDE, HEALTH, M_BKE_EN, QNOC_STRIDE, QOSGEN_MAINCTL_LO},
};
use hw::{Mmio, Reg};
/// Hardware arbitration control block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Port {
    /// BIMC priority and bandwidth keeper.
    Bimc {
        /// Master number.
        port: u8,
        /// Three-bit priority.
        priority: u8,
        /// Use fixed priority, or leave the port in bypass.
        enable: bool,
    },
    /// System NoC priority and request forwarding.
    Qnoc {
        /// QoS generator number.
        port: u8,
        /// Three-bit priority.
        priority: u8,
        /// Forward urgent messages.
        urgent: bool,
    },
}
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
#[inline]
fn update(m: &impl Mmio, r: Reg<u32>, mask: u32, bits: u32) -> Result<()> {
    let old = read(m, r)?;
    m.write(r, (old & !mask) | (bits & mask));
    // Validate each health level before enabling fixed arbitration,
    // and drain the last port before releasing the QoS clocks.
    if read(m, r)? & mask != bits & mask {
        return Err(Fault::Readback(r.offset).into());
    }
    Ok(())
}
/// Program BIMC fixed priorities and bypass controls. Set the health
/// levels before enabling the engine. Holi has three priority bits
/// (the TCU uses 6), with the request field shifted up by eight.
pub fn bimc(m: &impl Mmio) -> Result<()> {
    for node in &NODES {
        if let Some(Port::Bimc {
            port,
            priority,
            enable,
        }) = node.qos
        {
            let bank = usize::from(port);
            if enable {
                let bits = u32::from(priority) * 0x101;
                for r in HEALTH.into_iter().rev() {
                    update(m, r.at(bank, BIMC_STRIDE), 0x707, bits)?;
                }
            }
            update(m, M_BKE_EN.at(bank, BIMC_STRIDE), 1, u32::from(enable))?;
        }
    }
    Ok(())
}
/// Program System NoC priority and urgent forwarding.
pub fn system(m: &impl Mmio) -> Result<()> {
    for node in &NODES {
        if let Some(Port::Qnoc {
            port,
            priority,
            urgent,
        }) = node.qos
        {
            let bits = u32::from(priority) << 4 | u32::from(urgent) << 3;
            update(
                m,
                QOSGEN_MAINCTL_LO.at(usize::from(port), QNOC_STRIDE),
                0x78,
                bits,
            )?;
        }
    }
    Ok(())
}
