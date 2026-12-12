//! Thunderbolt 1-3 link controllers (Linux `lc.c`): what a USB4 router
//! does through its USB4 port registers, a Thunderbolt 2 or 3 router does
//! through the link controller registers in router configuration space
//! (`TB_VSE_CAP_LINK_CONTROLLER`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Lc::port_regs`] | `find_port_lc_cap()` |
//! | [`Lc::set_port_configured`] | `tb_lc_configure_port()`, `tb_lc_unconfigure_port()` |
//! | [`Lc::reset_port`] | `tb_lc_reset_port()` |
//! | [`Lc::start_lane_initialization`] | `tb_lc_start_lane_initialization()` |
//! | [`Lc::lane_bonding_possible`] | `tb_lc_lane_bonding_possible()` |
//! | [`Lc::set_wake`] / [`set_sleep`](Lc::set_sleep) | `tb_lc_set_wake()` / `tb_lc_set_sleep()` |
//! | [`Lc::dp_sink_query`] / [`dp_sink_alloc`](Lc::dp_sink_alloc) / [`dp_sink_dealloc`](Lc::dp_sink_dealloc) | `tb_lc_dp_sink_query()` / `_alloc()` / `_dealloc()` |
//! | [`Lc::xhci_connect`] / [`is_usb_plugged`](Lc::is_usb_plugged) / [`is_xhci_connected`](Lc::is_xhci_connected) | `tb_lc_xhci_connect()` / `tb_lc_xhci_disconnect()` / `tb_lc_is_usb_plugged()` / `tb_lc_is_xhci_connected()` |
//!
//! Each operation is gated on the router generation exactly as Linux
//! gates it: a Thunderbolt 1 router (or one with no link controller
//! capability) has nothing to configure.

use core::time::Duration;

use hw::{DmaBuffer, Hal, Mmio};

use crate::ctl::Ctl;
use crate::error::{Fault, Result, Unsupported};
use crate::topology::Router;
use crate::wire::config::{
    AdapterType, LcDesc, LcSxCtrl, TB_LC_CS_42, TB_LC_CS_42_USB_PLUGGED, TB_LC_DESC,
    TB_LC_LINK_REQ, TB_LC_LINK_REQ_XHCI_CONNECT, TB_LC_PORT_ATTR, TB_LC_PORT_ATTR_BE,
    TB_LC_PORT_MODE, TB_LC_PORT_MODE_DPR, TB_LC_SNK_ALLOCATION, TB_LC_SNK_ALLOCATION_CM,
    TB_LC_SNK_ALLOCATION_SNK0_MASK, TB_LC_SNK_ALLOCATION_SNK1_MASK,
    TB_LC_SNK_ALLOCATION_SNK1_SHIFT, TB_LC_SX_CTRL,
};
use crate::wire::ctl::Space;
use crate::wire::lc::{port_lc_offset, sx_ctrl_lane};
use crate::wire::route::Route;

/// `TB_WAKE_ON_*` flags (`tb_lc_set_wake()`, `usb4_switch_set_wake()`).
pub mod wake {
    /// `TB_WAKE_ON_CONNECT`.
    pub const CONNECT: u8 = 1 << 0;
    /// `TB_WAKE_ON_DISCONNECT`.
    pub const DISCONNECT: u8 = 1 << 1;
    /// `TB_WAKE_ON_USB4`.
    pub const USB4: u8 = 1 << 2;
    /// `TB_WAKE_ON_USB3`.
    pub const USB3: u8 = 1 << 3;
    /// `TB_WAKE_ON_PCIE`.
    pub const PCIE: u8 = 1 << 4;
    /// `TB_WAKE_ON_DP`.
    pub const DP: u8 = 1 << 5;
}

/// One router's link controller: where it is and what generation the
/// router is. Plain data copied out of the [`Router`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Lc {
    /// The router.
    pub route: Route,
    /// `sw->cap_lc`, or 0.
    pub cap: u16,
    /// `sw->generation`.
    pub generation: u8,
    /// The router's upstream adapter.
    pub upstream: u8,
}

impl Lc {
    /// The link controller of `r`.
    #[must_use]
    pub const fn of<const P: usize>(r: &Router<P>) -> Self {
        Self {
            route: r.route,
            cap: r.caps.lc,
            generation: r.generation,
            upstream: r.header.upstream_port_number,
        }
    }

    fn missing(&self) -> crate::error::Error {
        Unsupported::LinkController { route: self.route }.into()
    }

    async fn read<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>, offset: u16) -> Result<u32>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut v = [0u32];
        ctl.read(hal, self.route, Space::Switch, 0, offset, &mut v)
            .await?;
        Ok(v[0])
    }

    async fn write<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>, offset: u16, v: u32) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        ctl.write(hal, self.route, Space::Switch, 0, offset, &[v])
            .await
    }

    async fn desc<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<LcDesc>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.cap == 0 {
            return Err(self.missing());
        }
        Ok(LcDesc(self.read(hal, ctl, self.cap + TB_LC_DESC).await?))
    }

    /// Where adapter `port`'s link controller registers start
    /// (`find_port_lc_cap()`).
    pub async fn port_regs<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>, port: u8) -> Result<u16>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let desc = self.desc(hal, ctl).await?;
        port_lc_offset(self.cap, desc, port).ok_or_else(|| self.missing())
    }

    /// Set lane adapter `port` configured or not for power management
    /// (`tb_lc_set_port_configured()`): its lane's `L1C`/`L2C` bit in
    /// `TB_LC_SX_CTRL`, and `UPSTREAM` on the upstream adapter.
    /// Nothing below Thunderbolt 2.
    pub async fn set_port_configured<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        port: u8,
        configured: bool,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.generation < 2 {
            return Ok(());
        }
        let cap = self.port_regs(hal, ctl, port).await?;
        let ctrl = self.read(hal, ctl, cap + TB_LC_SX_CTRL).await?;
        let (lane, _) = sx_ctrl_lane(port);
        let upstream = if port == self.upstream && !self.route.is_root() {
            LcSxCtrl::UPSTREAM.mask()
        } else {
            0
        };
        let ctrl = if configured {
            ctrl | lane | upstream
        } else {
            ctrl & !(lane | upstream)
        };
        self.write(hal, ctl, cap + TB_LC_SX_CTRL, ctrl).await
    }

    /// Downstream port reset through the link controller
    /// (`tb_lc_reset_port()`): `TB_LC_PORT_MODE.DPR` for `pulse`, then
    /// cleared. Thunderbolt 2 and 3 only.
    pub async fn reset_port<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        port: u8,
        pulse: Duration,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.generation < 2 {
            return Err(self.missing());
        }
        let cap = self.port_regs(hal, ctl, port).await?;
        let mode = self.read(hal, ctl, cap + TB_LC_PORT_MODE).await?;
        self.write(hal, ctl, cap + TB_LC_PORT_MODE, mode | TB_LC_PORT_MODE_DPR)
            .await?;
        hal.sleep(pulse).await;
        let mode = self.read(hal, ctl, cap + TB_LC_PORT_MODE).await?;
        self.write(hal, ctl, cap + TB_LC_PORT_MODE, mode & !TB_LC_PORT_MODE_DPR)
            .await
    }

    /// Start lane initialization on a device router's lane adapter
    /// (`tb_lc_start_lane_initialization()`, used by Linux on resume for
    /// adapters that had nothing connected): `TB_LC_SX_CTRL.SLI`.
    pub async fn start_lane_initialization<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        port: u8,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.route.is_root() || self.generation < 2 {
            return Ok(());
        }
        let cap = self.port_regs(hal, ctl, port).await?;
        let ctrl = self.read(hal, ctl, cap + TB_LC_SX_CTRL).await?;
        self.write(hal, ctl, cap + TB_LC_SX_CTRL, ctrl | LcSxCtrl::SLI.mask())
            .await
    }

    /// Can the link to this router be bonded
    /// (`tb_lc_lane_bonding_possible()`: `TB_LC_PORT_ATTR.BE` of the
    /// upstream adapter)? Any failure is "no".
    pub async fn lane_bonding_possible<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.generation < 2 {
            return Ok(false);
        }
        let cap = match self.port_regs(hal, ctl, self.upstream).await {
            Ok(c) => c,
            Err(crate::error::Error::Gone) => return Err(crate::error::Error::Gone),
            Err(_) => return Ok(false),
        };
        match self.read(hal, ctl, cap + TB_LC_PORT_ATTR).await {
            Ok(v) => Ok(v & TB_LC_PORT_ATTR_BE != 0),
            Err(crate::error::Error::Gone) => Err(crate::error::Error::Gone),
            Err(_) => Ok(false),
        }
    }

    /// Every link controller's `TB_LC_SX_CTRL` in turn: `f` maps the
    /// old value to the new one.
    async fn each_sx_ctrl<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        f: impl Fn(u32) -> u32,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let desc = self.desc(hal, ctl).await?;
        let nlc = desc.get(LcDesc::NLC);
        let start = desc.get(LcDesc::SIZE);
        let size = desc.get(LcDesc::PORT_SIZE);
        for i in 0..nlc {
            let off = u32::from(self.cap) + start + i * size + u32::from(TB_LC_SX_CTRL);
            let off = u16::try_from(off).map_err(|_| self.missing())?;
            let v = self.read(hal, ctl, off).await?;
            self.write(hal, ctl, off, f(v)).await?;
        }
        Ok(())
    }

    /// Program every link controller's wake bits (`tb_lc_set_wake()`):
    /// device routers of Thunderbolt 2 and later only.
    pub async fn set_wake<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>, flags: u8) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.generation < 2 || self.route.is_root() {
            return Ok(());
        }
        let all = LcSxCtrl::WOC.mask()
            | LcSxCtrl::WOD.mask()
            | LcSxCtrl::WODPC.mask()
            | LcSxCtrl::WODPD.mask()
            | LcSxCtrl::WOP.mask()
            | LcSxCtrl::WOU4.mask();
        let mut set = 0;
        if flags & wake::CONNECT != 0 {
            set |= LcSxCtrl::WOC.mask() | LcSxCtrl::WOD.mask();
        }
        if flags & wake::USB4 != 0 {
            set |= LcSxCtrl::WOU4.mask();
        }
        if flags & wake::PCIE != 0 {
            set |= LcSxCtrl::WOP.mask();
        }
        if flags & wake::DP != 0 {
            set |= LcSxCtrl::WODPC.mask() | LcSxCtrl::WODPD.mask();
        }
        self.each_sx_ctrl(hal, ctl, |v| (v & !all) | set).await
    }

    /// Tell every link controller the router is going to sleep
    /// (`tb_lc_set_sleep()`: `TB_LC_SX_CTRL.SLP`). Thunderbolt 2 and later.
    pub async fn set_sleep<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.generation < 2 {
            return Ok(());
        }
        self.each_sx_ctrl(hal, ctl, |v| v | LcSxCtrl::SLP.mask())
            .await
    }

    /// Which DP sink a DP IN adapter uses (`tb_lc_dp_sink_from_port()`):
    /// the router's first DP IN is sink 0, any other sink 1.
    fn sink<const P: usize>(r: &Router<P>, input: u8) -> Option<u8> {
        r.find_port(AdapterType::DpIn)
            .map(|first| u8::from(first != input))
    }

    /// `tb_lc_dp_sink_available()`: the sink's allocation is free (0) or
    /// the CM's (1).
    async fn sink_available<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>, sink: u8) -> Result<u32>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let v = self.read(hal, ctl, self.cap + TB_LC_SNK_ALLOCATION).await?;
        let alloc = if sink == 0 {
            v & TB_LC_SNK_ALLOCATION_SNK0_MASK
        } else {
            (v & TB_LC_SNK_ALLOCATION_SNK1_MASK) >> TB_LC_SNK_ALLOCATION_SNK1_SHIFT
        };
        if alloc == 0 || alloc == TB_LC_SNK_ALLOCATION_CM {
            Ok(v)
        } else {
            Err(Fault::DpResourceBusy {
                route: self.route,
                port: sink,
            }
            .into())
        }
    }

    /// Is a DP sink available for DP IN `input` (`tb_lc_dp_sink_query()`)?
    /// Always below Thunderbolt 3, which has no allocation.
    pub async fn dp_sink_query<H, M, D, const P: usize>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        r: &Router<P>,
        input: u8,
    ) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.generation < 3 {
            return Ok(true);
        }
        let Some(sink) = Self::sink(r, input) else {
            return Ok(false);
        };
        match self.sink_available(hal, ctl, sink).await {
            Ok(_) => Ok(true),
            Err(crate::error::Error::Gone) => Err(crate::error::Error::Gone),
            Err(_) => Ok(false),
        }
    }

    /// Allocate (`alloc`) or release DP IN `input`'s sink for the CM
    /// (`tb_lc_dp_sink_alloc()`, `tb_lc_dp_sink_dealloc()`): it must be
    /// free or the CM's (`Fault::DpResourceBusy` otherwise).
    pub async fn dp_sink<H, M, D, const P: usize>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        r: &Router<P>,
        input: u8,
        alloc: bool,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.generation < 3 {
            return Ok(());
        }
        let sink = Self::sink(r, input).ok_or(Fault::DpResourceBusy {
            route: self.route,
            port: input,
        })?;
        self.sink_available(hal, ctl, sink).await?;
        let v = self.read(hal, ctl, self.cap + TB_LC_SNK_ALLOCATION).await?;
        let (mask, value) = if sink == 0 {
            (TB_LC_SNK_ALLOCATION_SNK0_MASK, TB_LC_SNK_ALLOCATION_CM)
        } else {
            (
                TB_LC_SNK_ALLOCATION_SNK1_MASK,
                TB_LC_SNK_ALLOCATION_CM << TB_LC_SNK_ALLOCATION_SNK1_SHIFT,
            )
        };
        let v = (v & !mask) | if alloc { value } else { 0 };
        self.write(hal, ctl, self.cap + TB_LC_SNK_ALLOCATION, v)
            .await
    }

    /// `tb_lc_dp_sink_alloc()`.
    pub async fn dp_sink_alloc<H, M, D, const P: usize>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        r: &Router<P>,
        input: u8,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        self.dp_sink(hal, ctl, r, input, true).await
    }

    /// `tb_lc_dp_sink_dealloc()`.
    pub async fn dp_sink_dealloc<H, M, D, const P: usize>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        r: &Router<P>,
        input: u8,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        self.dp_sink(hal, ctl, r, input, false).await
    }

    async fn port_flag<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        port: u8,
        reg: u16,
        bit: u32,
    ) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.generation != 3 {
            return Ok(false);
        }
        let cap = self.port_regs(hal, ctl, port).await?;
        Ok(self.read(hal, ctl, cap + reg).await? & bit != 0)
    }

    /// `tb_lc_is_usb_plugged()`: a USB Type-C device on lane adapter
    /// `port` (Thunderbolt 3).
    pub async fn is_usb_plugged<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        port: u8,
    ) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        self.port_flag(hal, ctl, port, TB_LC_CS_42, TB_LC_CS_42_USB_PLUGGED)
            .await
    }

    /// `tb_lc_is_xhci_connected()` (Thunderbolt 3).
    pub async fn is_xhci_connected<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        port: u8,
    ) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        self.port_flag(hal, ctl, port, TB_LC_LINK_REQ, TB_LC_LINK_REQ_XHCI_CONNECT)
            .await
    }

    /// Connect (or disconnect) the router's internal xHCI to lane adapter
    /// `port` (`__tb_lc_xhci_connect()`: `TB_LC_LINK_REQ.XHCI_CONNECT`).
    /// Thunderbolt 3 only.
    pub async fn xhci_connect<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        port: u8,
        connect: bool,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.generation != 3 {
            return Err(self.missing());
        }
        let cap = self.port_regs(hal, ctl, port).await?;
        let v = self.read(hal, ctl, cap + TB_LC_LINK_REQ).await?;
        let v = if connect {
            v | TB_LC_LINK_REQ_XHCI_CONNECT
        } else {
            v & !TB_LC_LINK_REQ_XHCI_CONNECT
        };
        self.write(hal, ctl, cap + TB_LC_LINK_REQ, v).await
    }
}
