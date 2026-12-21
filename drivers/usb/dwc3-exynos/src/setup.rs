//! Integration controls that must survive the generic core setup.
//! linux: `dwc3-exynos.c` dwc3_exynos_core_init, dwc3_core_config,
//! dwc3_exynos_phy_setup and dwc3_core_susphy_set.
use crate::{Config, Error, Fault, Flags as F, Result, Role, Unsupported, Usb, Version, regs as r};
use hw::{Mmio, Reg, bits::Register, mmio::Access};
use usb::wire::ch9::Speed;

fn read<T: Access + Register<Raw = u32>>(m: &impl Mmio, r: Reg<T>) -> Result<T> {
    let v = m.read(r);
    if v.is_all_ones() {
        Err(Error::Gone)
    } else {
        Ok(v)
    }
}

// Posted write drain and check of the bits changed by software. DCTL in
// particular has dynamic fields unrelated to the two exit requests.
fn set<T: Access + Register<Raw = u32>>(
    m: &impl Mmio,
    r: Reg<T>,
    f: impl FnOnce(T) -> T,
) -> Result<()> {
    let before = read(m, r)?;
    let v = f(before);
    m.write(r, v);
    let got = read(m, r)?.raw();
    let wanted = v.raw();
    if (got ^ wanted) & (before.raw() ^ wanted) != 0 {
        return Err(Fault::Readback {
            offset: r.offset,
            wanted,
            got,
        }
        .into());
    }
    Ok(())
}

pub(crate) fn identify(m: &impl Mmio, role: Role) -> Result<Version> {
    let id = read(m, r::GSNPSID)?;
    let number = if id >> 16 == 0x3331 {
        read(m, r::VER_NUMBER)?
    } else {
        0
    };
    let ver = Version::parse(id, number).ok_or(Unsupported::Core { id })?;
    let mode = read(m, r::GHWPARAMS0)?.get(r::Parameters::MODE);
    if !role.supported(mode) {
        return Err(Unsupported::Role { mode }.into());
    }
    Ok(ver)
}

fn bus(m: &impl Mmio, c: Config, v: Version, role: Role) -> Result<()> {
    use r::{Burst, Threshold, User};
    set(m, r::GSBUSCFG0, |mut x| {
        // linux: dwc3-exynos-otg.c dwc3_otg_set_host_mode clears INCR.
        x = x
            .with(Burst::INCR, u32::from(role == Role::Device))
            .with(Burst::INCR16, 1);
        if !v.legacy() {
            for field in [
                Burst::DESWRREQINFO,
                Burst::DATWRREQINFO,
                Burst::DESRDREQINFO,
                Burst::DATRDREQINFO,
            ] {
                x = x.with(field, x.get(field) | 2);
            }
        }
        if v.v180_190() {
            x = x.with(Burst::INCR4, 1).with(Burst::INCR8, 1);
        }
        x
    })?;
    if v.v170() {
        set(m, r::GSBUSCFG1, |x| x.with(r::Requests::BREQLIMIT, 8))?;
    }
    set(m, r::GUCTL, |mut x| {
        x = x.with(User::USBHSTINAUTORETRYEN, 1);
        if v.v170() {
            x = x.with(User::REFCLKPER, 0xf);
        }
        if v.v180_190() {
            x = x.with(User::REFCLKPER, 0x34);
        }
        if c.flags.contains(F::SPARSE) {
            x = x.with(User::SPRSCTRLTRANSEN, 1);
        }
        if c.flags.contains(F::NO_EXTRA_DELAY) {
            x = x.with(User::NOEXTRDL, 1);
        }
        if c.host_timeout != 0 {
            x = x.with(User::DTOUT, u32::from(c.host_timeout));
        }
        x
    })?;
    if v.rx_threshold() {
        set(m, r::GRXTHRCFG, |x| {
            x.with(Threshold::RXPKTCNTSEL, 1)
                .with(Threshold::RXPKTCNT, 3)
                .with(Threshold::MAXRXBURSTSIZE, 3)
        })?;
    }
    Ok(())
}

fn phy(m: &impl Mmio, c: Config, v: Version) -> Result<()> {
    use r::{Pipe, Utmi};
    set(m, r::GUSB3PIPECTL, |mut x| {
        if v.legacy() {
            x = x.with(Pipe::DEP1P2P3, 1);
        }
        if v.disable_rx_detect() {
            x = x.with(Pipe::DISRXDETINP3, 1);
        }
        if v.v180_190() {
            x = x.without(Pipe::DISRXDETINP3).without(Pipe::RX_DETOPOLL);
        }
        if c.flags.contains(F::UX_EXIT_PX) {
            x = x.with(Pipe::UX_EXIT_PX, 1);
        }
        if c.flags.contains(F::ELASTIC) {
            x = x.with(Pipe::ELASTIC, 1);
        }
        if c.flags.contains(F::EXIT_RECOVERY) {
            x = x.with(Pipe::U1U2EXITFAIL_TO_RECOV, 1);
        }
        x
    })?;
    set(m, r::GUSB2PHYCFG, |mut x| {
        if v.legacy() {
            x = x.with(Utmi::PHYIF, 1);
        }
        if c.flags.contains(F::ADJUST_SOF) || c.flags.contains(F::NO_FREECLK) {
            x = x.without(Utmi::U2_FREECLK_EXISTS);
        }
        x.with(
            Utmi::ENBLSLPM,
            u32::from(!c.flags.contains(F::DISABLE_SLPM)),
        )
    })
}

fn timers(m: &impl Mmio, c: Config, v: Version, usb: Usb) -> Result<()> {
    use r::{Frame, Link, Skip};
    if v.v170() || v.v180_190() {
        set(m, r::PDWC3_LLUCTL, |mut x| {
            x = x
                .with(Link::PENDING_HP_TIMER_US, 11)
                .with(Link::EN_US_HP_TIMER, 1);
            if v.v180_190() {
                x = x
                    .without(Link::TX_TS1_CNT)
                    .with(Link::PIPE_RESET, 1)
                    .with(Link::LTSSM_TIMER_OVRRD, 1);
            }
            // Re-evaluate on each new role and speed request, including
            // restoring Gen2 after a Gen1-only session.
            let gen1 =
                v.v170() || (c.flags.contains(F::FORCE_GEN1) && usb.maximum != Speed::SuperPlus);
            x.with(Link::FORCE_GEN1, u32::from(gen1))
        })?;
        set(m, r::LSKIPFREQ, |x| {
            x.with(Skip::PM_ENTRY_TIMER_US, 9)
                .with(Skip::PM_LC_TIMER_US, 5)
                .with(Skip::EN_PM_TIMER_US, 1)
        })?;
    }
    if v.v180_190() {
        set(m, r::BU31RHBDBG, |x| x.with(r::RootHub::TOUTCTL, 1))?;
        set(m, r::GUCTL1, |x| x.with(r::Gap::IP_GAP_ADD_ON, 1))?;
        // linux: dwc3_exynos_core_init. 19.2 MHz reference.
        set(m, r::GFLADJ, |x| {
            x.with(Frame::FLADJ_30MHZ, u32::from(c.fladj))
                .with(Frame::REFCLK_DECR, 12)
                .with(Frame::REFCLK_DECR_PLS1, 1)
                .with(Frame::REFCLK_LPM_SEL, 1)
                .without(Frame::REFCLK_FLADJ)
                .with(Frame::SDBND_SEL, 1)
        })?;
    }
    Ok(())
}

/// Set both suspend bits around host use and live PIPE changes.
pub(crate) fn suspend_phy(m: &impl Mmio, enable: bool) -> Result<()> {
    let bit = u32::from(enable);
    set(m, r::GUSB3PIPECTL, |x| x.with(r::Pipe::SUSPHY, bit))?;
    set(m, r::GUSB2PHYCFG, |x| x.with(r::Utmi::SUSPHY, bit))
}

pub(crate) fn configure(m: &impl Mmio, c: Config, v: Version, usb: Usb) -> Result<()> {
    phy(m, c, v)?;
    bus(m, c, v, usb.role)?;
    timers(m, c, v, usb)?;
    if usb.role == Role::Host {
        suspend_phy(m, true)?;
    }
    let sync = c.flags.contains(F::NO_FREECLK) && !c.flags.contains(F::ADJUST_SOF);
    set(m, r::GCTL, |x| {
        x.with(r::Control::SOFITPSYNC, u32::from(sync))
            .with(r::Control::PRTCAPDIR, usb.role.capability())
    })
}

// linux: dwc3_exynos_gadget_disconnect_proc. Preserve the two separate writes.
pub(crate) fn disconnect(m: &impl Mmio) -> Result<()> {
    set(m, r::DCTL, |x| x.without(r::Device::INITU1ENA))?;
    set(m, r::DCTL, |x| x.without(r::Device::INITU2ENA))
}
