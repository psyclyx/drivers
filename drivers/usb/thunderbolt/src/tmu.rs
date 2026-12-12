//! Time management unit (Linux `tmu.c`): the time synchronisation each
//! router's TMU runs with its parent, which DisplayPort needs and which
//! low-power link states constrain.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Mode`], [`Tmu`] | `enum tb_switch_tmu_mode`, `struct tb_switch_tmu` |
//! | [`init`] | `tb_switch_tmu_init()`, `tmu_mode_init()` |
//! | [`configure`] | `tb_switch_tmu_configure()` |
//! | [`enable`] | `tb_switch_tmu_enable()` (off to bi-directional HiFi, uni-directional or enhanced uni-directional; the host router's rate) |
//! | [`disable`] | `tb_switch_tmu_disable()` |
//! | [`post_time`] | `tb_switch_tmu_post_time()` |
//!
//! Thunderbolt 3 routers signal time disruption through their
//! `TB_VSE_CAP_TIME2` capability (`TB_TIME_VSEC_3_CS_26.TD`); USB4 routers
//! through `TMU_RTR_CS_0.TD`. Mode changes between enabled modes
//! (`tb_switch_tmu_change_mode()`) only happen when CLx is enabled, which
//! this crate does not do: [`enable`] refuses them (`Invalid::State`).

use hw::{DmaBuffer, Hal, Mmio};

use crate::ctl::Ctl;
use crate::error::{Error, Invalid, Result, Wait};
use crate::topology::{RouterId, Topology};
use crate::wire::config::{
    TB_TIME_VSEC_3_CS_9, TB_TIME_VSEC_3_CS_9_TMU_OBJ, TB_TIME_VSEC_3_CS_26,
    TB_TIME_VSEC_3_CS_26_TD, TMU_ADP_CS_3, TMU_ADP_CS_6, TMU_ADP_CS_8, TMU_ADP_CS_9, TMU_RTR_CS_0,
    TMU_RTR_CS_1, TMU_RTR_CS_3, TMU_RTR_CS_15, TMU_RTR_CS_18, TMU_RTR_CS_22, TMU_RTR_CS_24,
    TMU_RTR_CS_25, TmuAdpCs3, TmuAdpCs6, TmuAdpCs8, TmuAdpCs9, TmuRtrCs0, TmuRtrCs3, TmuRtrCs15,
    TmuRtrCs18,
};
use crate::wire::ctl::Space;
use crate::wire::lc::{Family, family};
use crate::wire::route::Route;

/// `enum tb_switch_tmu_mode`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Mode {
    /// `TB_SWITCH_TMU_MODE_OFF`.
    #[default]
    Off,
    /// `TB_SWITCH_TMU_MODE_LOWRES`: uni-directional, normal rate.
    LowRes,
    /// `TB_SWITCH_TMU_MODE_HIFI_UNI`: uni-directional, HiFi.
    HiFiUni,
    /// `TB_SWITCH_TMU_MODE_HIFI_BI`: bi-directional, HiFi.
    HiFiBi,
    /// `TB_SWITCH_TMU_MODE_MEDRES_ENHANCED_UNI` (USB4 v2).
    MedResEnhancedUni,
}

/// `tmu_params[]` of a mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Params {
    /// `freq_meas_window`.
    pub freq_meas_window: u32,
    /// `avg_const`.
    pub avg_const: u32,
    /// `delta_avg_const`.
    pub delta_avg_const: u32,
    /// `repl_timeout`.
    pub repl_timeout: u32,
    /// `repl_threshold`.
    pub repl_threshold: u32,
    /// `repl_n`.
    pub repl_n: u32,
    /// `dirswitch_n`.
    pub dirswitch_n: u32,
}

impl Mode {
    /// The time stamp packet interval (`tmu_rates[]`).
    #[must_use]
    pub const fn rate(self) -> u32 {
        match self {
            Self::Off => 0,
            Self::LowRes => 1000,
            Self::HiFiUni | Self::HiFiBi | Self::MedResEnhancedUni => 16,
        }
    }

    /// `tmu_params[]`.
    #[must_use]
    pub const fn params(self) -> Params {
        let (freq_meas_window, avg_const) = match self {
            Self::Off => (0, 0),
            Self::LowRes => (30, 4),
            Self::HiFiUni | Self::HiFiBi => (800, 8),
            Self::MedResEnhancedUni => (800, 4),
        };
        let enhanced = matches!(self, Self::MedResEnhancedUni);
        Params {
            freq_meas_window,
            avg_const,
            delta_avg_const: 0,
            repl_timeout: if enhanced { 3125 } else { 0 },
            repl_threshold: if enhanced { 25 } else { 0 },
            repl_n: if enhanced { 128 } else { 0 },
            dirswitch_n: if enhanced { 255 } else { 0 },
        }
    }

    const fn is_uni(self) -> bool {
        matches!(self, Self::LowRes | Self::HiFiUni)
    }
}

/// A router's TMU (`struct tb_switch_tmu`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Tmu {
    /// Offset of `TB_SWITCH_CAP_TMU`, or 0.
    pub cap: u16,
    /// Uni-directional mode supported (`TMU_RTR_CS_0.UCAP`).
    pub has_ucap: bool,
    /// The mode the hardware runs.
    pub mode: Mode,
    /// The mode [`configure`] asked for (`mode_request`).
    pub request: Mode,
}

impl Tmu {
    /// Not read yet.
    pub const OFF: Self = Self {
        cap: 0,
        has_ucap: false,
        mode: Mode::Off,
        request: Mode::Off,
    };

    /// `tb_switch_tmu_is_enabled()`: on, in the requested mode.
    #[must_use]
    pub const fn is_enabled(&self) -> bool {
        !matches!(self.mode, Mode::Off) && same(self.mode, self.request)
    }
}

const fn same(a: Mode, b: Mode) -> bool {
    a as u8 == b as u8
}

/// What the TMU operations need to know about one router and its link.
#[derive(Debug, Clone, Copy)]
struct Site {
    route: Route,
    usb4_version: u8,
    tmu: Tmu,
    vsec_tmu: u16,
    titan_ridge: bool,
    /// The router's upstream lane adapter and its TIME1 capability.
    up: Option<(u8, u16)>,
    /// The parent's downstream lane adapter, the parent's route, its TIME1
    /// capability, the parent's TMU capability and USB4 version.
    down: Option<(Route, u8, u16, RouterId)>,
}

fn site<const R: usize, const P: usize>(topo: &Topology<R, P>, id: RouterId) -> Result<Site> {
    let r = topo.get(id).ok_or(Invalid::Router(id))?;
    let up = (!r.route.is_root())
        .then(|| r.port(r.upstream()).map(|p| (p.number, p.cap_tmu)))
        .flatten();
    let down = topo.downstream_port(id).and_then(|d| {
        let pr = topo.get(d.router)?;
        let p = pr.port(d.port)?;
        Some((pr.route, d.port, p.cap_tmu, d.router))
    });
    Ok(Site {
        route: r.route,
        usb4_version: r.header.usb4_version(),
        tmu: r.tmu,
        vsec_tmu: r.caps.vsec_tmu,
        titan_ridge: matches!(
            family(r.header.vendor_id, r.header.device_id),
            Family::TitanRidge
        ),
        up,
        down,
    })
}

async fn rtr_read<H, M, D>(hal: &H, ctl: &mut Ctl<M, D>, route: Route, offset: u16) -> Result<u32>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let mut v = [0u32];
    ctl.read(hal, route, Space::Switch, 0, offset, &mut v)
        .await?;
    Ok(v[0])
}

async fn rtr_write<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    route: Route,
    offset: u16,
    v: u32,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    ctl.write(hal, route, Space::Switch, 0, offset, &[v]).await
}

/// `tb_port_tmu_write()`: read-modify-write of `mask` in an adapter TMU register.
#[allow(clippy::too_many_arguments)]
async fn port_tmu_write<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    route: Route,
    port: u8,
    cap: u16,
    offset: u16,
    mask: u32,
    value: u32,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    if cap == 0 {
        return Err(Invalid::Port { route, port }.into());
    }
    let mut v = [0u32];
    ctl.read(hal, route, Space::Port, port, cap + offset, &mut v)
        .await?;
    let w = (v[0] & !mask) | value;
    ctl.write(hal, route, Space::Port, port, cap + offset, &[w])
        .await
}

async fn port_tmu_read<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    route: Route,
    port: u8,
    cap: u16,
    offset: u16,
) -> Result<u32>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    if cap == 0 {
        return Err(Invalid::Port { route, port }.into());
    }
    let mut v = [0u32];
    ctl.read(hal, route, Space::Port, port, cap + offset, &mut v)
        .await?;
    Ok(v[0])
}

/// `tb_switch_tmu_init()` + `tmu_mode_init()`: the router's TMU
/// capability (found by the capability walk) and what mode it runs:
/// uni-directional support, the rate, and for a device router what its
/// upstream adapter is set to. A router without a TMU capability stays
/// off (Linux would read through offset 0).
pub async fn init<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &mut Topology<R, P>,
    id: RouterId,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let cap = topo.get(id).ok_or(Invalid::Router(id))?.caps.tmu;
    let s = site(topo, id)?;
    let mut tmu = Tmu { cap, ..Tmu::OFF };
    if cap != 0 {
        let cs0 = TmuRtrCs0(rtr_read(hal, ctl, s.route, cap + TMU_RTR_CS_0).await?);
        let ucap = cs0.is_set(TmuRtrCs0::UCAP);
        let enhanced = s.usb4_version > 1;
        let rate = TmuRtrCs3(rtr_read(hal, ctl, s.route, cap + TMU_RTR_CS_3).await?)
            .get(TmuRtrCs3::TS_PACKET_INTERVAL);
        tmu.has_ucap = ucap;
        tmu.mode = if let Some((port, pcap)) = s.up {
            let eudm = if enhanced {
                TmuAdpCs8(port_tmu_read(hal, ctl, s.route, port, pcap, TMU_ADP_CS_8).await?)
                    .is_set(TmuAdpCs8::EUDM)
            } else {
                false
            };
            let udm = if !eudm && ucap {
                TmuAdpCs3(port_tmu_read(hal, ctl, s.route, port, pcap, TMU_ADP_CS_3).await?)
                    .is_set(TmuAdpCs3::UDM)
            } else {
                false
            };
            if eudm {
                Mode::MedResEnhancedUni
            } else if udm {
                if rate == Mode::LowRes.rate() {
                    Mode::LowRes
                } else if rate == Mode::HiFiUni.rate() {
                    Mode::HiFiUni
                } else {
                    Mode::Off
                }
            } else if rate != 0 {
                Mode::HiFiBi
            } else {
                Mode::Off
            }
        } else if rate != 0 {
            Mode::HiFiBi
        } else {
            Mode::Off
        };
        tmu.request = tmu.mode;
    }
    topo.get_mut(id).ok_or(Invalid::Router(id))?.tmu = tmu;
    Ok(())
}

/// `tb_switch_tmu_configure()`: record the mode to enable next. `false`
/// (Linux `-EOPNOTSUPP`) if the router (or, for enhanced mode, its
/// parent) cannot run it.
pub fn configure<const R: usize, const P: usize>(
    topo: &mut Topology<R, P>,
    id: RouterId,
    mode: Mode,
) -> Result<bool> {
    let parent_v2 = topo
        .get(id)
        .and_then(|r| r.parent)
        .and_then(|p| topo.get(p))
        .is_some_and(|p| p.header.usb4_version() > 1);
    let r = topo.get_mut(id).ok_or(Invalid::Router(id))?;
    let ok = match mode {
        Mode::Off | Mode::HiFiBi => true,
        Mode::LowRes | Mode::HiFiUni => r.tmu.has_ucap,
        Mode::MedResEnhancedUni => parent_v2 && r.header.usb4_version() > 1,
    };
    if ok {
        r.tmu.request = mode;
    }
    Ok(ok)
}

/// `tb_switch_tmu_set_time_disruption()`.
async fn time_disruption<H, M, D>(hal: &H, ctl: &mut Ctl<M, D>, s: &Site, set: bool) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let (offset, bit) = if s.usb4_version > 0 {
        (s.tmu.cap + TMU_RTR_CS_0, TmuRtrCs0::TD.mask())
    } else {
        (s.vsec_tmu + TB_TIME_VSEC_3_CS_26, TB_TIME_VSEC_3_CS_26_TD)
    };
    let v = rtr_read(hal, ctl, s.route, offset).await?;
    let v = if set { v | bit } else { v & !bit };
    rtr_write(hal, ctl, s.route, offset, v).await
}

/// `tb_switch_tmu_rate_write()`.
async fn rate_write<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    route: Route,
    cap: u16,
    rate: u32,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let v = TmuRtrCs3(rtr_read(hal, ctl, route, cap + TMU_RTR_CS_3).await?)
        .with(TmuRtrCs3::TS_PACKET_INTERVAL, rate);
    rtr_write(hal, ctl, route, cap + TMU_RTR_CS_3, v.raw()).await
}

/// `tb_switch_set_tmu_mode_params()`.
async fn set_mode_params<H, M, D>(hal: &H, ctl: &mut Ctl<M, D>, s: &Site, mode: Mode) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let p = mode.params();
    let cap = s.tmu.cap;
    let v = TmuRtrCs0(rtr_read(hal, ctl, s.route, cap + TMU_RTR_CS_0).await?)
        .with(TmuRtrCs0::FREQ_WIND, p.freq_meas_window);
    rtr_write(hal, ctl, s.route, cap + TMU_RTR_CS_0, v.raw()).await?;
    let v = TmuRtrCs15(rtr_read(hal, ctl, s.route, cap + TMU_RTR_CS_15).await?)
        .with(TmuRtrCs15::FREQ_AVG, p.avg_const)
        .with(TmuRtrCs15::DELAY_AVG, p.avg_const)
        .with(TmuRtrCs15::OFFSET_AVG, p.avg_const)
        .with(TmuRtrCs15::ERROR_AVG, p.avg_const);
    rtr_write(hal, ctl, s.route, cap + TMU_RTR_CS_15, v.raw()).await?;
    if s.usb4_version > 1 {
        let v = TmuRtrCs18(rtr_read(hal, ctl, s.route, cap + TMU_RTR_CS_18).await?)
            .with(TmuRtrCs18::DELTA_AVG_CONST, p.delta_avg_const);
        rtr_write(hal, ctl, s.route, cap + TMU_RTR_CS_18, v.raw()).await?;
    }
    Ok(())
}

/// `tb_port_tmu_set_unidirectional()` on one end.
async fn set_uni<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    has_ucap: bool,
    (route, port, cap): (Route, u8, u16),
    uni: bool,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    if !has_ucap {
        return Ok(());
    }
    let v = if uni { TmuAdpCs3::UDM.mask() } else { 0 };
    port_tmu_write(
        hal,
        ctl,
        route,
        port,
        cap,
        TMU_ADP_CS_3,
        TmuAdpCs3::UDM.mask(),
        v,
    )
    .await
}

/// `tb_port_tmu_time_sync()`: `DTS` clear enables time sync.
async fn time_sync<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    (route, port, cap): (Route, u8, u16),
    enable: bool,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let v = if enable { 0 } else { TmuAdpCs6::DTS.mask() };
    port_tmu_write(
        hal,
        ctl,
        route,
        port,
        cap,
        TMU_ADP_CS_6,
        TmuAdpCs6::DTS.mask(),
        v,
    )
    .await
}

/// `tb_port_tmu_rate_write()` (USB4 v2 lane adapters only).
async fn port_rate_write<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    enhanced: bool,
    (route, port, cap): (Route, u8, u16),
    rate: u32,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    if !enhanced {
        return Ok(());
    }
    let m = TmuAdpCs9::ADP_TS_INTERVAL.mask();
    let v = TmuAdpCs9(0).with(TmuAdpCs9::ADP_TS_INTERVAL, rate).raw();
    port_tmu_write(hal, ctl, route, port, cap, TMU_ADP_CS_9, m, v).await
}

/// `tb_port_tmu_enhanced_enable()`.
async fn port_enhanced<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    enhanced: bool,
    (route, port, cap): (Route, u8, u16),
    enable: bool,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    if !enhanced {
        return Ok(());
    }
    let m = TmuAdpCs8::EUDM.mask();
    port_tmu_write(
        hal,
        ctl,
        route,
        port,
        cap,
        TMU_ADP_CS_8,
        m,
        if enable { m } else { 0 },
    )
    .await
}

/// `tb_port_set_tmu_mode_params()`.
async fn port_mode_params<H, M, D>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    end: (Route, u8, u16),
    mode: Mode,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let p = mode.params();
    let m8 = TmuAdpCs8::REPL_TIMEOUT.mask() | TmuAdpCs8::REPL_THRESHOLD.mask();
    let v8 = TmuAdpCs8(0)
        .with(TmuAdpCs8::REPL_TIMEOUT, p.repl_timeout)
        .with(TmuAdpCs8::REPL_THRESHOLD, p.repl_threshold)
        .raw();
    let (route, port, cap) = end;
    port_tmu_write(hal, ctl, route, port, cap, TMU_ADP_CS_8, m8, v8).await?;
    let m9 = TmuAdpCs9::REPL_N.mask() | TmuAdpCs9::DIRSWITCH_N.mask();
    let v9 = TmuAdpCs9(0)
        .with(TmuAdpCs9::REPL_N, p.repl_n)
        .with(TmuAdpCs9::DIRSWITCH_N, p.dirswitch_n)
        .raw();
    port_tmu_write(hal, ctl, route, port, cap, TMU_ADP_CS_9, m9, v9).await
}

/// One end of a link: the router, its lane adapter, the adapter's TIME1 capability.
type End = (Route, u8, u16);

fn ends(s: &Site) -> Result<(End, End, RouterId)> {
    let (up_port, up_cap) = s.up.ok_or(Invalid::Router(0))?;
    let (droute, dport, dcap, parent) = s.down.ok_or(Invalid::Router(0))?;
    Ok(((s.route, up_port, up_cap), (droute, dport, dcap), parent))
}

/// `tb_switch_tmu_off()`: back to off after a failed enable, every
/// failure ignored (the caller reports the first).
async fn off<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &Topology<R, P>,
    s: &Site,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let (up, down, parent) = ends(s)?;
    let enhanced = s.usb4_version > 1;
    let mut gone = false;
    let mut note = |r: Result<()>| gone |= matches!(r, Err(Error::Gone));
    note(time_sync(hal, ctl, down, false).await);
    note(time_sync(hal, ctl, up, false).await);
    match s.tmu.request {
        Mode::LowRes | Mode::HiFiUni => {
            if let Some(p) = topo.get(parent) {
                note(rate_write(hal, ctl, p.route, p.tmu.cap, 0).await);
            }
        }
        Mode::MedResEnhancedUni => {
            note(port_rate_write(hal, ctl, enhanced, up, 0).await);
            note(port_enhanced(hal, ctl, enhanced, up, false).await);
            note(port_rate_write(hal, ctl, enhanced, down, 0).await);
            note(port_enhanced(hal, ctl, enhanced, down, false).await);
        }
        _ => {}
    }
    note(rate_write(hal, ctl, s.route, s.tmu.cap, 0).await);
    note(set_mode_params(hal, ctl, s, s.tmu.mode).await);
    note(set_uni(hal, ctl, s.tmu.has_ucap, down, false).await);
    note(set_uni(hal, ctl, s.tmu.has_ucap, up, false).await);
    if gone { Err(Error::Gone) } else { Ok(()) }
}

/// `tb_switch_tmu_enable_bidirectional()`.
async fn enable_bidirectional<H, M, D>(hal: &H, ctl: &mut Ctl<M, D>, s: &Site) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let (up, down, _) = ends(s)?;
    set_uni(hal, ctl, s.tmu.has_ucap, up, false).await?;
    set_uni(hal, ctl, s.tmu.has_ucap, down, false).await?;
    rate_write(hal, ctl, s.route, s.tmu.cap, Mode::HiFiBi.rate()).await?;
    time_sync(hal, ctl, up, true).await?;
    time_sync(hal, ctl, down, true).await
}

/// `tb_switch_tmu_enable_unidirectional()`.
async fn enable_unidirectional<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &Topology<R, P>,
    s: &Site,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let (up, down, parent) = ends(s)?;
    let p = topo.get(parent).ok_or(Invalid::Router(parent))?;
    rate_write(hal, ctl, p.route, p.tmu.cap, s.tmu.request.rate()).await?;
    set_mode_params(hal, ctl, s, s.tmu.request).await?;
    set_uni(hal, ctl, s.tmu.has_ucap, up, true).await?;
    time_sync(hal, ctl, up, true).await?;
    set_uni(hal, ctl, s.tmu.has_ucap, down, true).await?;
    time_sync(hal, ctl, down, true).await
}

/// `tb_switch_tmu_enable_enhanced()`.
async fn enable_enhanced<H, M, D>(hal: &H, ctl: &mut Ctl<M, D>, s: &Site) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let (up, down, _) = ends(s)?;
    let rate = s.tmu.request.rate();
    let mode = s.tmu.request;
    set_mode_params(hal, ctl, s, mode).await?;
    for end in [up, down] {
        port_mode_params(hal, ctl, end, mode).await?;
        port_rate_write(hal, ctl, true, end, rate).await?;
        port_enhanced(hal, ctl, true, end, true).await?;
    }
    Ok(())
}

/// `tb_switch_tmu_disable_objections()` (Titan Ridge, uni-directional).
async fn disable_objections<H, M, D>(hal: &H, ctl: &mut Ctl<M, D>, s: &Site) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let off = s.vsec_tmu + TB_TIME_VSEC_3_CS_9;
    let v = rtr_read(hal, ctl, s.route, off).await? & !TB_TIME_VSEC_3_CS_9_TMU_OBJ;
    rtr_write(hal, ctl, s.route, off, v).await?;
    let (up, _, _) = ends(s)?;
    let m = TmuAdpCs6::DISABLE_TMU_OBJ.mask();
    port_tmu_write(hal, ctl, up.0, up.1, up.2, TMU_ADP_CS_6, m, m).await
}

/// `tb_switch_tmu_enable()`: if not already in the requested mode, mark
/// time disrupted, program the link (a device router: from off to the
/// requested mode; the host router: its rate), and clear the disruption.
/// A failure to program the mode is what Linux only warns about (the
/// mode stays as it was, an ignored [`Wait::Tmu`]); the disruption
/// writes are returned.
pub async fn enable<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &mut Topology<R, P>,
    id: RouterId,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let s = site(topo, id)?;
    if s.tmu.is_enabled() || s.tmu.cap == 0 {
        return Ok(());
    }
    if s.titan_ridge && s.tmu.request.is_uni() {
        disable_objections(hal, ctl, &s).await?;
    }
    time_disruption(hal, ctl, &s, true).await?;
    let r = if s.route.is_root() {
        rate_write(hal, ctl, s.route, s.tmu.cap, s.tmu.request.rate()).await
    } else if s.tmu.mode == Mode::Off {
        let r = match s.tmu.request {
            Mode::LowRes | Mode::HiFiUni => enable_unidirectional(hal, ctl, topo, &s).await,
            Mode::HiFiBi => enable_bidirectional(hal, ctl, &s).await,
            Mode::MedResEnhancedUni => enable_enhanced(hal, ctl, &s).await,
            Mode::Off => Err(Invalid::State.into()),
        };
        if let Err(e) = r {
            let o = off(hal, ctl, topo, &s).await;
            Err(if matches!(o, Err(Error::Gone)) {
                Error::Gone
            } else {
                e
            })
        } else {
            Ok(())
        }
    } else {
        // tb_switch_tmu_change_mode(): only with CLx, not here.
        Err(Invalid::State.into())
    };
    match r {
        Ok(()) => {
            let t = &mut topo.get_mut(id).ok_or(Invalid::Router(id))?.tmu;
            t.mode = t.request;
        }
        Err(Error::Gone) => return Err(Error::Gone),
        Err(e) => hw::ignore(hal, Wait::Tmu { route: s.route }, Err::<(), _>(e)),
    }
    time_disruption(hal, ctl, &s, false).await
}

/// `tb_switch_tmu_disable()`: a device router's rate to 0, time sync off
/// at both ends of its link (the upstream end may be gone: ignored) and
/// the uni-directional or enhanced settings undone; the host router's
/// rate to 0.
pub async fn disable<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &mut Topology<R, P>,
    id: RouterId,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let s = site(topo, id)?;
    if s.tmu.mode == Mode::Off {
        return Ok(());
    }
    if s.route.is_root() {
        let r = rate_write(hal, ctl, s.route, s.tmu.cap, 0).await;
        if matches!(r, Err(Error::Gone)) {
            return r;
        }
    } else {
        let (up, down, _) = ends(&s)?;
        let enhanced = s.usb4_version > 1;
        rate_write(hal, ctl, s.route, s.tmu.cap, 0).await?;
        let r = time_sync(hal, ctl, up, false).await;
        if matches!(r, Err(Error::Gone)) {
            return r;
        }
        time_sync(hal, ctl, down, false).await?;
        match s.tmu.mode {
            Mode::LowRes | Mode::HiFiUni => {
                let r = set_uni(hal, ctl, s.tmu.has_ucap, up, false).await;
                if matches!(r, Err(Error::Gone)) {
                    return r;
                }
                set_uni(hal, ctl, s.tmu.has_ucap, down, false).await?;
            }
            Mode::MedResEnhancedUni => {
                for r in [
                    port_rate_write(hal, ctl, enhanced, up, 0).await,
                    port_enhanced(hal, ctl, enhanced, up, false).await,
                ] {
                    if matches!(r, Err(Error::Gone)) {
                        return r;
                    }
                }
                port_rate_write(hal, ctl, enhanced, down, 0).await?;
                port_enhanced(hal, ctl, enhanced, down, false).await?;
            }
            _ => {}
        }
    }
    topo.get_mut(id).ok_or(Invalid::Router(id))?.tmu.mode = Mode::Off;
    Ok(())
}

/// `tb_switch_tmu_post_time()` for a USB4 device router: the host
/// router's (grandmaster) local time in nanoseconds written to the
/// router's post local time, then the post time handshake (low dword 1,
/// high dword all ones, then high 0) until the router clears it, with
/// time disruption set around it.
pub async fn post_time<H, M, D, const R: usize, const P: usize>(
    hal: &H,
    ctl: &mut Ctl<M, D>,
    topo: &Topology<R, P>,
    id: RouterId,
    timeouts: &crate::ctrl::Timeouts,
) -> Result<()>
where
    H: Hal + ?Sized,
    M: Mmio,
    D: DmaBuffer,
{
    let s = site(topo, id)?;
    if s.route.is_root() || s.usb4_version == 0 {
        return Ok(());
    }
    // The grandmaster: the host router.
    let Some(root) = topo.iter().find(|(_, r)| r.route.is_root()) else {
        return Ok(());
    };
    let (groute, gcap) = (root.1.route, root.1.tmu.cap);
    if gcap == 0 || s.tmu.cap == 0 {
        return Ok(());
    }
    let mut gm = [0u32; 3];
    ctl.read(hal, groute, Space::Switch, 0, gcap + TMU_RTR_CS_1, &mut gm)
        .await?;
    let local = local_time_ns(gm);
    time_disruption(hal, ctl, &s, true).await?;
    let r = async {
        let cap = s.tmu.cap;
        ctl.write(
            hal,
            s.route,
            Space::Switch,
            0,
            cap + TMU_RTR_CS_22,
            &[local as u32, (local >> 32) as u32],
        )
        .await?;
        ctl.write(
            hal,
            s.route,
            Space::Switch,
            0,
            cap + TMU_RTR_CS_24,
            &[1, 0xffff_ffff],
        )
        .await?;
        ctl.write(hal, s.route, Space::Switch, 0, cap + TMU_RTR_CS_25, &[0])
            .await?;
        let mut w =
            hw::wait::Paced::start(hal, Wait::PostTime { route: s.route }, timeouts.post_time);
        loop {
            let mut v = [0u32; 2];
            ctl.read(hal, s.route, Space::Switch, 0, cap + TMU_RTR_CS_24, &mut v)
                .await?;
            if v == [0, 0] {
                w.ready(());
                return Ok(());
            }
            w.not_yet(v[0]).await?;
        }
    }
    .await;
    let c = time_disruption(hal, ctl, &s, false).await;
    match (r, c) {
        (Err(e), _) | (Ok(()), Err(e)) => Err(e),
        (Ok(()), Ok(())) => Ok(()),
    }
}

/// The grandmaster's local time in nanoseconds from `TMU_RTR_CS_1..3`
/// (`tb_switch_tmu_post_time()`: the fractional part dropped).
#[must_use]
pub const fn local_time_ns(w: [u32; 3]) -> u64 {
    let hi = (w[2] & 0xffff) as u64;
    let mid = w[1] as u64;
    let lo = (w[0] >> 16) as u64;
    hi << 48 | mid << 16 | lo
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rates_and_params_follow_linux() {
        assert_eq!(Mode::LowRes.rate(), 1000);
        assert_eq!(Mode::HiFiBi.rate(), 16);
        assert_eq!(Mode::MedResEnhancedUni.params().repl_n, 128);
        assert_eq!(Mode::LowRes.params().freq_meas_window, 30);
        assert!(!Tmu::OFF.is_enabled());
        let t = Tmu {
            mode: Mode::HiFiBi,
            request: Mode::HiFiBi,
            ..Tmu::OFF
        };
        assert!(t.is_enabled());
        assert_eq!(local_time_ns([0x0001_0000, 2, 3]), 3 << 48 | 2 << 16 | 1);
    }
}
