//! The xHCI window inside Synopsys DWC3. The embedded host is still
//! quiescent while the parent reads its capabilities and removes VBUS.
//! linux: core.c dwc3_get_num_ports, host.c dwc3_host_init,
//! dwc3_power_off_all_roothub_ports, xhci-hub.c xhci_port_state_to_neutral.
use super::{
    Controller, Error, GUCTL3, Guctl3, Ip, Quirks, Result, XhciHandoff, XhciProps,
    regs::{self, xhci as x},
    rev,
};
use crate::Fault;
use hw::Mmio;

fn read(m: &impl Mmio, off: usize) -> Result<u32> {
    if off > regs::XHCI_REGS_END - 3 || !off.is_multiple_of(4) {
        return Err(Fault::Protocol.into());
    }
    match m.read32(off) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

/// Count host-only USB 2 and USB 3 root ports in the Supported Protocol
/// capabilities. Returns `None` for an inaccessible window, a capability
/// extending outside the DWC3 host region or an excessive chain.
#[must_use]
pub fn count_ports<M: Mmio>(xhci: &M) -> Option<(u32, u32)> {
    protocols(xhci).ok()
}

pub(super) fn protocols(xhci: &impl Mmio) -> Result<(u32, u32)> {
    const PROTOCOL: u32 = 2;
    let mut off = ((read(xhci, x::HCCPARAMS1)? >> 16) as usize) << 2;
    let (mut usb2, mut usb3) = (0, 0);
    for _ in 0..256 {
        if off == 0 {
            return Ok((usb2, usb3));
        }
        if off < x::MIN_CAPLENGTH {
            return Err(Fault::Protocol.into());
        }
        let v = read(xhci, off)?;
        if v & 0xff == PROTOCOL {
            let count = (read(xhci, off + 8)? >> 8) & 0xff;
            match v >> 24 {
                3 => usb3 += count,
                0..=2 => usb2 += count,
                _ => {}
            }
        }
        let next = ((v >> 8) & 0xff) as usize;
        if next == 0 {
            return Ok((usb2, usb3));
        }
        off += next << 2;
    }
    Err(Fault::Protocol.into())
}

impl<M: Mmio> Controller<M> {
    fn operational(&self) -> Result<usize> {
        let op = x::caplength(read(&self.xhci_window(), x::CAPLENGTH)?);
        if op < x::MIN_CAPLENGTH || !op.is_multiple_of(4) {
            return Err(Fault::Protocol.into());
        }
        Ok(op)
    }

    pub(super) fn host_idle(&self) -> Result<bool> {
        let op = self.operational()?;
        let host = self.xhci_window();
        let command = read(&host, op)?;
        let status = read(&host, op + x::STATUS)?;
        Ok(command & x::BUSY == 0 && status & (x::HALTED | x::NOT_READY) == x::HALTED)
    }

    fn power_off_root_ports(&self) -> Result<u32> {
        let host = self.xhci_window();
        let op = self.operational()?;
        let ports = x::max_ports(read(&host, x::HCSPARAMS1)?);
        if ports == 0 {
            return Err(Fault::Protocol.into());
        }
        let switchable = read(&host, x::HCCPARAMS1)? & x::PPC != 0;
        let mut off = 0;
        for i in 0..ports as usize {
            let addr = op + x::PORTSC_BASE + i * x::PORTSC_STRIDE;
            let status = read(&host, addr)?;
            host.write32(addr, x::power_off(status));
            if read(&host, addr)? & x::PORT_POWER == 0 {
                off += 1;
            } else if switchable {
                return Err(Fault::Protocol.into());
            }
        }
        Ok(off)
    }

    pub(super) fn host_init(&self) -> Result<XhciHandoff> {
        let ports = self.power_off_root_ports()?;
        let mut props = XhciProps::SG_TRB_CACHE_SIZE | XhciProps::WRITE_64_HI_LO;
        if self.has(Quirks::USB3_LPM_CAPABLE) {
            props |= XhciProps::USB3_LPM_CAPABLE;
        }
        if self.has(Quirks::USB2_LPM_DISABLE) {
            props |= XhciProps::USB2_LPM_DISABLE;
        }
        if self
            .detected
            .version
            .is_within(Ip::Dwc3, rev::ANY, rev::DWC3_300A)
        {
            props |= XhciProps::BROKEN_PORT_PED;
        }
        if self.has(Quirks::DIS_SPLIT) {
            let g = self.regs.read(GUCTL3);
            if g.is_all_ones() {
                return Err(Error::Gone);
            }
            self.regs.write(GUCTL3, g.with(Guctl3::SPLITDISABLE, 1));
            let back = self.regs.read(GUCTL3);
            if back.is_all_ones() {
                return Err(Error::Gone);
            }
            if !back.is_set(Guctl3::SPLITDISABLE) {
                return Err(Fault::Protocol.into());
            }
        }
        Ok(XhciHandoff {
            base: regs::XHCI_REGS_START,
            len: regs::XHCI_REGS_END + 1,
            props,
            num_hc_interrupters: self.cfg.props.num_hc_interrupters.min(8),
            ports_powered_off: ports,
        })
    }
}
