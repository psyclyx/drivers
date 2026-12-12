//! The links between routers and the routers' housekeeping
//! (Linux `switch.c`, `tb.c`, `lc.c`, `tmu.c`, `usb4.c`): lane bonding
//! (`tb_switch_lane_bonding_enable()`), setting a link configured or not
//! (`tb_switch_configure_link()`, `tb_switch_unconfigure_link()`), plug
//! events on Thunderbolt 1-3 routers (`tb_plug_events_active()`), TMU
//! bring-up (`tb_enable_tmu()`), the Thunderbolt 3 internal xHCI and
//! PCIe L1 after a PCIe tunnel, and putting the domain to sleep
//! (`tb_suspend_noirq()`).

use hw::{DmaBuffer, Hal, Mmio, log};

use super::{Changes, Domain, State, is_gone};
use crate::ctl::Ctl;
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::lc::{Lc, wake};
use crate::path::tolerate;
use crate::tmu::{self, Mode};
use crate::topology::{PortRef, RouterId};
use crate::wire::config::{
    ADP_CS_4, AdpCs4, LANE_ADP_CS_0, LANE_ADP_CS_1, LaneAdpCs0, LaneAdpCs1, PORT_CS_18, PORT_CS_19,
    PlugEventsPcieCmd, PortCs18, PortCs19, ROUTER_CS_5, ROUTER_CS_6, RouterCs5, RouterCs6,
    TARGET_WIDTH_DUAL, TARGET_WIDTH_SINGLE, TB_PLUG_EVENTS_CS_1_DISABLES, TB_PLUG_EVENTS_PCIE_CMD,
    TB_PLUG_EVENTS_PCIE_CMD_COMMAND_VAL, TB_PLUG_EVENTS_PCIE_WR_DATA, TB_PLUG_EVENTS_USB_DISABLE,
    link_generation, link_speed, link_width,
};
use crate::wire::ctl::{CfgError, Space};
use crate::wire::lc::{Family, family, keeps_usb_plug_events};

impl<const R: usize, const P: usize, const T: usize> Domain<R, P, T> {
    /// `LANE_ADP_CS_0/1` of lane adapter `at` (`cap_phy` must exist).
    async fn lane_reg<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
        reg: u16,
    ) -> Result<(crate::wire::Route, u16, u32)>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(at.router)?;
        let route = r.route;
        let cap = r.port(at.port).map_or(0, |p| p.cap_phy);
        if cap == 0 {
            return Err(Invalid::Port {
                route,
                port: at.port,
            }
            .into());
        }
        let mut v = [0u32];
        ctl.read(hal, route, Space::Port, at.port, cap + reg, &mut v)
            .await?;
        Ok((route, cap, v[0]))
    }

    /// `tb_port_get_link_width()`: the `CURRENT_WIDTH` field.
    async fn link_width<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
    ) -> Result<u32>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let (_, _, v) = self.lane_reg(hal, ctl, at, LANE_ADP_CS_1).await?;
        Ok(LaneAdpCs1(v).get(LaneAdpCs1::CURRENT_WIDTH))
    }

    /// `tb_port_set_link_width()` for single or dual: the target width.
    /// A Gen 4 link is never single and goes dual through the asymmetric
    /// link operations, which are not implemented (`Unsupported`).
    async fn set_target_width<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
        dual: bool,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let (route, cap, v) = self.lane_reg(hal, ctl, at, LANE_ADP_CS_1).await?;
        let cs1 = LaneAdpCs1(v);
        if link_generation(link_speed(cs1)) >= 4 {
            return Err(Unsupported::LaneBonding { route }.into());
        }
        let w = cs1.with(
            LaneAdpCs1::TARGET_WIDTH,
            if dual {
                TARGET_WIDTH_DUAL
            } else {
                TARGET_WIDTH_SINGLE
            },
        );
        ctl.write(
            hal,
            route,
            Space::Port,
            at.port,
            cap + LANE_ADP_CS_1,
            &[w.raw()],
        )
        .await
    }

    /// `tb_port_set_lane_bonding()`: `LANE_ADP_CS_1.LB`.
    async fn set_lane_bonding<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
        on: bool,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let (route, cap, v) = self.lane_reg(hal, ctl, at, LANE_ADP_CS_1).await?;
        let w = LaneAdpCs1(v).with(LaneAdpCs1::LB, u32::from(on));
        ctl.write(
            hal,
            route,
            Space::Port,
            at.port,
            cap + LANE_ADP_CS_1,
            &[w.raw()],
        )
        .await
    }

    fn set_bonded(&mut self, at: PortRef, bonded: bool) {
        let dual = self.topo.port(at).and_then(|p| p.dual);
        for p in [Some(at.port), dual].into_iter().flatten() {
            if let Some(port) = self.topo.port_mut(PortRef::new(at.router, p)) {
                port.bonded = bonded;
            }
        }
    }

    /// `tb_port_lane_bonding_enable()`: both lanes' target width dual if
    /// they are single, `LB` on a downstream adapter whose link is not
    /// already bonded; both lanes marked bonded. On a failure the target
    /// widths go back to single.
    async fn port_bonding_enable<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let dual = self
            .topo
            .port(at)
            .and_then(|p| p.dual)
            .map(|d| PortRef::new(at.router, d))
            .ok_or(Invalid::Port {
                route: self.router(at.router)?.route,
                port: at.port,
            })?;
        if self.link_width(hal, ctl, at).await? == link_width::SINGLE {
            self.set_target_width(hal, ctl, at, true).await?;
        }
        let r = async {
            let width = self.link_width(hal, ctl, dual).await?;
            if width == link_width::SINGLE {
                self.set_target_width(hal, ctl, dual, true).await?;
            }
            let upstream = self.router(at.router)?.is_upstream(at.port);
            if width == link_width::SINGLE && !upstream {
                self.set_lane_bonding(hal, ctl, at, true).await?;
            }
            Ok::<_, Error>(())
        }
        .await;
        if let Err(e) = r {
            let a = self.set_target_width(hal, ctl, dual, false).await;
            let b = self.set_target_width(hal, ctl, at, false).await;
            if matches!(a, Err(Error::Gone)) || matches!(b, Err(Error::Gone)) {
                return Err(Error::Gone);
            }
            return Err(e);
        }
        self.set_bonded(at, true);
        Ok(())
    }

    /// `tb_port_lane_bonding_disable()`: `LB` off, both target widths
    /// single, neither lane bonded. Failures are ignored, as in Linux.
    async fn port_bonding_disable<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let route = self.router(at.router)?.route;
        let what = Wait::LinkWidth {
            route,
            port: at.port,
        };
        let r = self.set_lane_bonding(hal, ctl, at, false).await;
        tolerate(hal, what, r)?;
        if let Some(d) = self.topo.port(at).and_then(|p| p.dual) {
            let r = self
                .set_target_width(hal, ctl, PortRef::new(at.router, d), false)
                .await;
            tolerate(hal, what, r)?;
        }
        let r = self.set_target_width(hal, ctl, at, false).await;
        tolerate(hal, what, r)?;
        self.set_bonded(at, false);
        Ok(())
    }

    /// `tb_port_wait_for_link_width()`: poll `CURRENT_WIDTH` until it is
    /// one of `mask`; a locked adapter (`-EACCES`) is polled again.
    async fn wait_link_width<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
        mask: u32,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let route = self.router(at.router)?.route;
        let mut w = hw::wait::Paced::start(
            hal,
            Wait::LinkWidth {
                route,
                port: at.port,
            },
            self.timeouts.link_width,
        );
        loop {
            let last = match self.link_width(hal, ctl, at).await {
                Ok(width) if width & mask != 0 => {
                    w.ready(());
                    return Ok(());
                }
                Ok(width) => width,
                Err(Error::Device(Fault::Config {
                    error: CfgError::Lock,
                    ..
                })) => 0,
                Err(e) => return Err(e),
            };
            w.not_yet(last).await?;
        }
    }

    /// `tb_port_update_credits()`: `ADP_CS_4` of an adapter and its dual
    /// lane re-read (the total buffers change with bonding).
    async fn update_credits<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let route = self.router(at.router)?.route;
        let dual = self.topo.port(at).and_then(|p| p.dual);
        for p in [Some(at.port), dual].into_iter().flatten() {
            let mut c = [0u32];
            ctl.read(hal, route, Space::Port, p, ADP_CS_4, &mut c)
                .await?;
            if let Some(port) = self.topo.port_mut(PortRef::new(at.router, p)) {
                port.header.nfc_credits = c[0];
                port.total_credits = AdpCs4(c[0]).get(AdpCs4::TOTAL_BUFFERS) as u16;
            }
        }
        Ok(())
    }

    /// `tb_switch_update_link_attributes()`: the upstream link's speed and
    /// width from the router's upstream lane adapter.
    pub(super) async fn update_link_attributes<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let up = PortRef::new(id, self.router(id)?.upstream());
        let (_, _, v) = self.lane_reg(hal, ctl, up, LANE_ADP_CS_1).await?;
        let cs1 = LaneAdpCs1(v);
        let r = self.router_mut(id)?;
        r.link_speed = link_speed(cs1);
        r.link_width = cs1.get(LaneAdpCs1::CURRENT_WIDTH) as u8;
        Ok(())
    }

    /// Can the link above `id` be bonded (`tb_switch_lane_bonding_possible()`):
    /// a dual link on both ends, and `PORT_CS_18.BE` (USB4) or
    /// `TB_LC_PORT_ATTR.BE` (Thunderbolt 2/3) on the upstream adapter.
    async fn bonding_possible<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(id)?;
        let up = r.upstream();
        let Some(dual) = r.port(up).and_then(|p| p.dual) else {
            return Ok(false);
        };
        if r.port(dual).and_then(|p| p.remote).is_none() {
            return Ok(false);
        }
        if r.is_usb4() {
            let route = r.route;
            let cap = r.port(up).map_or(0, |p| p.cap_usb4);
            if cap == 0 {
                return Ok(false);
            }
            let mut v = [0u32];
            return match ctl
                .read(hal, route, Space::Port, up, cap + PORT_CS_18, &mut v)
                .await
            {
                Ok(_) => Ok(PortCs18(v[0]).is_set(PortCs18::BE)),
                Err(Error::Gone) => Err(Error::Gone),
                Err(_) => Ok(false),
            };
        }
        Lc::of(r).lane_bonding_possible(hal, ctl).await
    }

    /// `tb_port_width_supported(port, DUAL)`: `LANE_ADP_CS_0.SUPPORTED_WIDTH`.
    async fn dual_supported<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
    ) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        match self.lane_reg(hal, ctl, at, LANE_ADP_CS_0).await {
            Ok((_, _, v)) => {
                Ok(LaneAdpCs0(v).get(LaneAdpCs0::SUPPORTED_WIDTH) & link_width::DUAL != 0)
            }
            Err(Error::Gone) => Err(Error::Gone),
            Err(_) => Ok(false),
        }
    }

    /// Bond the two lanes of the link above `id`
    /// (`tb_switch_set_link_width(sw, TB_LINK_WIDTH_DUAL)` →
    /// `tb_switch_lane_bonding_enable()`): if possible and both ends support
    /// dual width, and the parent's second lane is up, bond the router's
    /// upstream adapter and then the parent's downstream adapter, wait for
    /// the link to report a bonded width, then re-read both ends' credits
    /// and the link attributes.
    pub(super) async fn lane_bonding_enable<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let route = self.router(id)?.route;
        if route.is_root() {
            return Ok(());
        }
        let unsupported = Error::from(Unsupported::LaneBonding { route });
        if !self.bonding_possible(hal, ctl, id).await? {
            return Err(unsupported);
        }
        let up = PortRef::new(id, self.router(id)?.upstream());
        let down = self.topo.downstream_port(id).ok_or(Invalid::Router(id))?;
        if !self.dual_supported(hal, ctl, up).await? || !self.dual_supported(hal, ctl, down).await?
        {
            return Err(unsupported);
        }
        // "Both lanes need to be in CL0": the parent's second lane.
        let proute = self.router(down.router)?.route;
        let down_dual = self
            .topo
            .port(down)
            .and_then(|p| p.dual)
            .and_then(|d| self.topo.port(PortRef::new(down.router, d)).copied())
            .ok_or(Invalid::Router(down.router))?;
        if !self.wait_for_port(hal, ctl, proute, &down_dual).await? {
            return Err(unsupported);
        }
        if let Err(e) = self.port_bonding_enable(hal, ctl, up).await {
            log!(
                hal,
                Warn,
                "{}:{} failed to enable lane bonding",
                route,
                up.port
            );
            return Err(e);
        }
        if let Err(e) = self.port_bonding_enable(hal, ctl, down).await {
            log!(
                hal,
                Warn,
                "{}:{} failed to enable lane bonding",
                proute,
                down.port
            );
            self.port_bonding_disable(hal, ctl, up).await?;
            return Err(e);
        }
        self.wait_link_width(hal, ctl, down, link_width::BONDED)
            .await?;
        self.update_credits(hal, ctl, down).await?;
        self.update_credits(hal, ctl, up).await?;
        self.update_link_attributes(hal, ctl, id).await
    }

    /// `tb_enable_tmu()` for a router just enumerated: enhanced
    /// uni-directional mode when both ends are USB4 v2, else (CLx is never
    /// enabled here) bi-directional HiFi; then, unless already running
    /// that mode, disable, post the grandmaster time and enable.
    pub(super) async fn enable_tmu<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if !tmu::configure(&mut self.topo, id, Mode::MedResEnhancedUni)? {
            tmu::configure(&mut self.topo, id, Mode::HiFiBi)?;
        }
        if self.router(id)?.tmu.is_enabled() {
            return Ok(());
        }
        tmu::disable(hal, ctl, &mut self.topo, id).await?;
        tmu::post_time(hal, ctl, &self.topo, id, &self.timeouts).await?;
        tmu::enable(hal, ctl, &mut self.topo, id).await
    }

    /// `tb_increase_tmu_accuracy()` after a DP tunnel came up: the host
    /// router's children whose TMU is configured LowRes go to HiFi
    /// (bi-directional, CLx being off). A no-op unless a router was left
    /// LowRes.
    pub(super) async fn increase_tmu_accuracy<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        for id in 0..R as RouterId {
            let Some(r) = self.topo.get(id) else { continue };
            if r.depth() != 1 || r.tmu.request != Mode::LowRes {
                continue;
            }
            let route = r.route;
            tmu::configure(&mut self.topo, id, Mode::HiFiBi)?;
            let e = tmu::enable(hal, ctl, &mut self.topo, id).await;
            tolerate(hal, Wait::Tmu { route }, e)?;
        }
        Ok(())
    }

    /// Set lane adapter `at` configured or not: `PORT_CS_19.PC` on a USB4
    /// router (`usb4_port_configure()`), the link controller otherwise
    /// (`tb_lc_configure_port()`).
    pub(super) async fn set_port_configured<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        at: PortRef,
        configured: bool,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(at.router)?;
        if !r.is_usb4() {
            let lc = Lc::of(r);
            return lc.set_port_configured(hal, ctl, at.port, configured).await;
        }
        let route = r.route;
        let cap = r.port(at.port).map_or(0, |x| x.cap_usb4);
        if cap == 0 {
            return Err(Invalid::AdapterType {
                route,
                port: at.port,
            }
            .into());
        }
        let mut v = [0u32];
        ctl.read(hal, route, Space::Port, at.port, cap + PORT_CS_19, &mut v)
            .await?;
        let w = PortCs19(v[0]).with(PortCs19::PC, u32::from(configured));
        ctl.write(
            hal,
            route,
            Space::Port,
            at.port,
            cap + PORT_CS_19,
            &[w.raw()],
        )
        .await
    }

    /// `tb_plug_events_active()` on a Thunderbolt 1-3 router: bits 2..6
    /// of `VSC_CS_1` cleared (USB, lane, DP OUT and DP IN events on), and
    /// `TB_PLUG_EVENTS_USB_DISABLE` set again except on Light, Eagle and
    /// Port Ridge and Alpine Ridge; or every disable set.
    pub(super) async fn plug_events_active<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
        active: bool,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(id)?;
        if r.is_usb4() {
            return Ok(());
        }
        let (route, cap) = (r.route, r.caps.plug_events);
        let (vendor, device) = (r.header.vendor_id, r.header.device_id);
        let mut v = [0u32];
        ctl.read(hal, route, Space::Switch, 0, cap + 1, &mut v)
            .await?;
        let data = if active {
            let d = v[0] & !TB_PLUG_EVENTS_CS_1_DISABLES;
            if keeps_usb_plug_events(vendor, device) {
                d
            } else {
                d | TB_PLUG_EVENTS_USB_DISABLE
            }
        } else {
            v[0] | TB_PLUG_EVENTS_CS_1_DISABLES
        };
        ctl.write(hal, route, Space::Switch, 0, cap + 1, &[data])
            .await
    }

    /// `tb_switch_unconfigure_link()` for a router that left: its parent's
    /// downstream adapter unconfigured (the router's own end is gone).
    pub(super) async fn unconfigure_link<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        down: PortRef,
        route: crate::wire::Route,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.set_port_configured(hal, ctl, down, false).await;
        tolerate(hal, Wait::UnconfigureLink { route }, r)
    }

    /// `tb_switch_xhci_connect()` (`connect`) or `tb_switch_xhci_disconnect()`
    /// on a Thunderbolt 3 router: Alpine Ridge connects its internal xHCI
    /// to each lane adapter (1, 3) with a USB device plugged and not yet
    /// connected; Titan Ridge to both; disconnect clears both.
    pub(super) async fn xhci_connect<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
        connect: bool,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(id)?;
        if r.generation != 3 {
            return Ok(());
        }
        let lc = Lc::of(r);
        let fam = family(r.header.vendor_id, r.header.device_id);
        if !connect {
            for p in [1, 3] {
                let e = lc.xhci_connect(hal, ctl, p, false).await;
                tolerate(hal, Wait::Xhci { route: lc.route }, e)?;
            }
            return Ok(());
        }
        match fam {
            Family::AlpineRidge => {
                for p in [1, 3] {
                    let plugged = lc.is_usb_plugged(hal, ctl, p).await.unwrap_or(false);
                    let connected = lc.is_xhci_connected(hal, ctl, p).await.unwrap_or(false);
                    if plugged && !connected {
                        lc.xhci_connect(hal, ctl, p, true).await?;
                    }
                }
                Ok(())
            }
            Family::TitanRidge => {
                lc.xhci_connect(hal, ctl, 1, true).await?;
                lc.xhci_connect(hal, ctl, 3, true).await
            }
            _ => Ok(()),
        }
    }

    /// `tb_switch_pcie_l1_enable()`: a Titan Ridge directly below the host
    /// router lets its PCIe downstream bridge 5 and upstream bridge 0
    /// enter L1 (two writes through the plug events capability).
    pub(super) async fn pcie_l1_enable<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(id)?;
        let tr = matches!(
            family(r.header.vendor_id, r.header.device_id),
            Family::TitanRidge
        );
        if r.route.is_root() || !tr || r.depth() != 1 {
            return Ok(());
        }
        self.pcie_bridge_write(hal, ctl, id, 5, 0x143, 0x0c78_06b1)
            .await?;
        self.pcie_bridge_write(hal, ctl, id, 0, 0x143, 0x0c58_06b1)
            .await
    }

    /// `tb_switch_pcie_bridge_write()`: the value, then the command (dword
    /// offset, bridge bit, write, command 2, request), wait for the router
    /// to clear the request, and its timeout bit.
    async fn pcie_bridge_write<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
        bridge: u32,
        offset: u32,
        value: u32,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(id)?;
        let (route, cap) = (r.route, r.caps.plug_events);
        if r.generation != 3 {
            return Err(Unsupported::LinkController { route }.into());
        }
        ctl.write(
            hal,
            route,
            Space::Switch,
            0,
            cap + TB_PLUG_EVENTS_PCIE_WR_DATA,
            &[value],
        )
        .await?;
        let cmd = PlugEventsPcieCmd(0)
            .with(PlugEventsPcieCmd::DW_OFFSET, offset)
            .with(PlugEventsPcieCmd::BR, 1 << bridge)
            .with(PlugEventsPcieCmd::RD_WR, 1)
            .with(
                PlugEventsPcieCmd::COMMAND,
                TB_PLUG_EVENTS_PCIE_CMD_COMMAND_VAL,
            )
            .with(PlugEventsPcieCmd::REQ_ACK, 1);
        let off = cap + TB_PLUG_EVENTS_PCIE_CMD;
        ctl.write(hal, route, Space::Switch, 0, off, &[cmd.raw()])
            .await?;
        let mut w =
            hw::wait::Paced::start(hal, Wait::PcieBridge { route }, self.timeouts.pcie_bridge);
        let v = loop {
            let mut v = [0u32];
            ctl.read(hal, route, Space::Switch, 0, off, &mut v).await?;
            if !PlugEventsPcieCmd(v[0]).is_set(PlugEventsPcieCmd::REQ_ACK) {
                w.ready(());
                break v[0];
            }
            w.not_yet(v[0]).await?;
        };
        if PlugEventsPcieCmd(v).is_set(PlugEventsPcieCmd::TIMEOUT) {
            return Err(Fault::PcieBridge { route }.into());
        }
        Ok(())
    }

    /// `usb4_switch_set_wake()`: wake on USB4 from every configured USB4
    /// port and from a device router's upstream port (connect and
    /// disconnect wakes need the port's own wakeup, which is off for
    /// system sleep), and on a device router PCIe/USB3/DP wakes per `flags`.
    async fn usb4_set_wake<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
        flags: u8,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let r = self.router(id)?;
        let route = r.route;
        let max = r.header.max_port_number;
        for n in 1..=max {
            let r = self.router(id)?;
            let Some(port) = r.port(n).copied() else {
                continue;
            };
            let upstream = r.is_upstream(n);
            if !port.is_lane() || port.cap_usb4 == 0 || (route.is_root() && upstream) {
                continue;
            }
            let cap = port.cap_usb4 + PORT_CS_19;
            let mut v = [0u32];
            ctl.read(hal, route, Space::Port, n, cap, &mut v).await?;
            let cs19 = PortCs19(v[0])
                .without(PortCs19::WOC)
                .without(PortCs19::WOD)
                .without(PortCs19::WOU4);
            let configured = cs19.is_set(PortCs19::PC);
            let wou4 = upstream || (flags & wake::USB4 != 0 && configured);
            let w = cs19.with(PortCs19::WOU4, u32::from(wou4));
            ctl.write(hal, route, Space::Port, n, cap, &[w.raw()])
                .await?;
        }
        if !route.is_root() {
            let mut v = [0u32];
            ctl.read(hal, route, Space::Switch, 0, ROUTER_CS_5, &mut v)
                .await?;
            let cs5 = RouterCs5(v[0])
                .with(RouterCs5::WOU, u32::from(flags & wake::USB3 != 0))
                .with(RouterCs5::WOP, u32::from(flags & wake::PCIE != 0))
                .with(RouterCs5::WOD, u32::from(flags & wake::DP != 0));
            ctl.write(hal, route, Space::Switch, 0, ROUTER_CS_5, &[cs5.raw()])
                .await?;
        }
        Ok(())
    }

    /// `tb_switch_suspend(sw, false)`: plug events off (Thunderbolt 1-3),
    /// the routers below first, then the wakes (connect, disconnect, USB4,
    /// USB3, PCIe: routers may wake the system) and sleep: `ROUTER_CS_5.SLP`
    /// and `ROUTER_CS_6.SLPR` on USB4 (`usb4_switch_set_sleep()`), the
    /// link controllers otherwise (`tb_lc_set_sleep()`). Linux ignores
    /// what fails here.
    async fn suspend_router<H, M, D>(
        &mut self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        id: RouterId,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut order = [0 as RouterId; R];
        let n = self.topo.subtree(id, &mut order);
        // Deepest first: the subtree lists parents before children.
        for &rid in order[..n].iter().rev() {
            let route = self.router(rid)?.route;
            let r = async {
                self.plug_events_active(hal, ctl, rid, false).await?;
                let flags = wake::CONNECT | wake::DISCONNECT | wake::USB4 | wake::USB3 | wake::PCIE;
                let r = self.router(rid)?;
                if r.is_usb4() {
                    self.usb4_set_wake(hal, ctl, rid, flags).await?;
                    let mut v = [0u32];
                    ctl.read(hal, route, Space::Switch, 0, ROUTER_CS_5, &mut v)
                        .await?;
                    let cs5 = RouterCs5(v[0]).with(RouterCs5::SLP, 1);
                    ctl.write(hal, route, Space::Switch, 0, ROUTER_CS_5, &[cs5.raw()])
                        .await?;
                    self.router_bit(
                        hal,
                        ctl,
                        route,
                        ROUTER_CS_6,
                        RouterCs6::SLPR.mask(),
                        Wait::SleepReady { route },
                    )
                    .await
                } else {
                    let lc = Lc::of(r);
                    lc.set_wake(hal, ctl, flags).await?;
                    lc.set_sleep(hal, ctl).await
                }
            }
            .await;
            tolerate(hal, Wait::Sleep { route }, r)?;
        }
        Ok(())
    }

    /// Put the domain to sleep (`tb_suspend_noirq()`): every DisplayPort
    /// tunnel torn down and the DP resources forgotten (they come back
    /// from plug events), hot plug handling off, then every router from the
    /// deepest up told to sleep with its wakes armed. PCIe and USB3
    /// tunnels stay. Coming back is a new [`Domain`] and
    /// [`start`](Domain::start) (`tb_resume_noirq()`'s re-identification of
    /// routers by UID is not implemented).
    pub async fn suspend<H, M, D>(&mut self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<Changes>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let r = async {
            let changes = Changes {
                tunnels_down: self.disconnect_and_release_dp(hal, ctl).await?,
                ..Changes::default()
            };
            self.hotplug_active = false;
            if let Some(root) = self.root {
                self.suspend_router(hal, ctl, root).await?;
            }
            Ok(changes)
        }
        .await;
        match r {
            Ok(c) => {
                hw::lifecycle::enter(hal, &mut self.state, State::Suspended);
                Ok(c)
            }
            Err(e) if is_gone(&e) => Err(self.fail(hal, e)),
            Err(e) => Err(e),
        }
    }
}
