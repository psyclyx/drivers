//! DisplayPort adapters (Linux `switch.c` `tb_dp_port_*()`, `usb4.c`
//! `usb4_dp_port_*()`, `tunnel.c` `tb_dp_cm_handshake()`): enables, HopIDs,
//! hot plug detect, capabilities, and the USB4 bandwidth allocation mode
//! registers of a DP IN adapter.
//!
//! A [`DpPort`] is plain data (route, adapter, capability offset, whether
//! the router is USB4); every operation is one or two configuration
//! accesses over the [`Ctl`] the caller lends.

use hw::{DmaBuffer, Hal, Mmio};

use crate::ctl::Ctl;
use crate::ctrl::Timeouts;
use crate::error::{Invalid, Result, Unsupported, Wait};
use crate::topology::{PortRef, Topology};
use crate::wire::config::{
    ADP_DP_CS_0, ADP_DP_CS_2, ADP_DP_CS_3, ADP_DP_CS_8, AdapterType, AdpDpCs0, AdpDpCs1, AdpDpCs2,
    AdpDpCs3, AdpDpCs8, DP_COMMON_CAP, DP_LOCAL_CAP, DP_REMOTE_CAP, DP_STATUS, DP_STATUS_CTRL,
    DpCap, DpStatus, DpStatusCtrl,
};
use crate::wire::ctl::Space;
use crate::wire::dp::{self as wdp, granularity, granularity_code, to_units};
use crate::wire::lc::{Family, family};
use crate::wire::route::Route;

/// One DP adapter, located.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DpPort {
    /// Its router.
    pub route: Route,
    /// The adapter number.
    pub port: u8,
    /// Its adapter capability (`cap_adap`).
    pub cap: u16,
    /// DP IN (else DP OUT).
    pub input: bool,
    /// The router is USB4.
    pub usb4: bool,
    /// The router is a Titan Ridge (whose DP adapters behave as USB4's).
    pub titan_ridge: bool,
    /// The router generation.
    pub generation: u8,
}

impl DpPort {
    /// Adapter `p` of `topo`, if it is a DP adapter with an adapter capability.
    pub fn at<const R: usize, const P: usize>(topo: &Topology<R, P>, p: PortRef) -> Result<Self> {
        let r = topo.get(p.router).ok_or(Invalid::Router(p.router))?;
        let port = r.port(p.port).ok_or(Invalid::Port {
            route: r.route,
            port: p.port,
        })?;
        if !port.is_dp() || port.cap_adap == 0 {
            return Err(Invalid::AdapterType {
                route: r.route,
                port: p.port,
            }
            .into());
        }
        Ok(Self {
            route: r.route,
            port: p.port,
            cap: port.cap_adap,
            input: port.kind == AdapterType::DpIn,
            usb4: r.is_usb4(),
            titan_ridge: matches!(
                family(r.header.vendor_id, r.header.device_id),
                Family::TitanRidge
            ),
            generation: r.generation,
        })
    }

    /// `tb_dp_is_usb4()`: USB4, or a Titan Ridge.
    #[must_use]
    pub const fn is_usb4_like(&self) -> bool {
        self.usb4 || self.titan_ridge
    }

    /// `is_usb4_dpin()`.
    #[must_use]
    pub const fn is_usb4_dpin(&self) -> bool {
        self.usb4 && self.input
    }

    fn need_usb4_dpin(&self) -> Result<()> {
        if self.is_usb4_dpin() {
            Ok(())
        } else {
            Err(Unsupported::NotUsb4DpIn {
                route: self.route,
                port: self.port,
            }
            .into())
        }
    }

    /// Read `n` dwords at `off` of the adapter capability.
    pub async fn read<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>, off: u16) -> Result<u32>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut v = [0u32];
        ctl.read(
            hal,
            self.route,
            Space::Port,
            self.port,
            self.cap + off,
            &mut v,
        )
        .await?;
        Ok(v[0])
    }

    /// Write one dword at `off` of the adapter capability.
    pub async fn write<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>, off: u16, v: u32) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        ctl.write(
            hal,
            self.route,
            Space::Port,
            self.port,
            self.cap + off,
            &[v],
        )
        .await
    }

    /// `tb_dp_port_hpd_is_active()`: `ADP_DP_CS_2.HPD`.
    pub async fn hpd_is_active<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        Ok(AdpDpCs2(self.read(hal, ctl, ADP_DP_CS_2).await?).is_set(AdpDpCs2::HPD))
    }

    /// `tb_dp_port_hpd_clear()`: `ADP_DP_CS_3.HPDC`.
    pub async fn hpd_clear<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let v = AdpDpCs3(self.read(hal, ctl, ADP_DP_CS_3).await?).with(AdpDpCs3::HPDC, 1);
        self.write(hal, ctl, ADP_DP_CS_3, v.raw()).await
    }

    /// `tb_dp_port_set_hops()`: the video, AUX TX and AUX RX HopIDs in
    /// `ADP_DP_CS_0/1` (read-only, so skipped, on USB4 routers).
    pub async fn set_hops<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        video: u16,
        aux_tx: u16,
        aux_rx: u16,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if self.usb4 {
            return Ok(());
        }
        let mut w = [0u32; 2];
        ctl.read(
            hal,
            self.route,
            Space::Port,
            self.port,
            self.cap + ADP_DP_CS_0,
            &mut w,
        )
        .await?;
        let cs0 = AdpDpCs0(w[0]).with(AdpDpCs0::VIDEO_HOPID, u32::from(video));
        let cs1 = AdpDpCs1(w[1])
            .with(AdpDpCs1::AUX_TX_HOPID, u32::from(aux_tx))
            .with(AdpDpCs1::AUX_RX_HOPID, u32::from(aux_rx));
        ctl.write(
            hal,
            self.route,
            Space::Port,
            self.port,
            self.cap + ADP_DP_CS_0,
            &[cs0.raw(), cs1.raw()],
        )
        .await
    }

    /// `tb_dp_port_is_enabled()`: `VE` or `AE`.
    pub async fn is_enabled<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let v = AdpDpCs0(self.read(hal, ctl, ADP_DP_CS_0).await?);
        Ok(v.is_set(AdpDpCs0::VE) || v.is_set(AdpDpCs0::AE))
    }

    /// `tb_dp_port_enable()`: `VE` and `AE` set or cleared (both dwords
    /// written back, as Linux does).
    pub async fn enable<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>, enable: bool) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let mut w = [0u32; 2];
        ctl.read(
            hal,
            self.route,
            Space::Port,
            self.port,
            self.cap + ADP_DP_CS_0,
            &mut w,
        )
        .await?;
        let e = u32::from(enable);
        w[0] = AdpDpCs0(w[0])
            .with(AdpDpCs0::VE, e)
            .with(AdpDpCs0::AE, e)
            .raw();
        ctl.write(
            hal,
            self.route,
            Space::Port,
            self.port,
            self.cap + ADP_DP_CS_0,
            &w,
        )
        .await
    }

    /// `DP_LOCAL_CAP`.
    pub async fn local_cap<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<DpCap>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        Ok(DpCap(self.read(hal, ctl, DP_LOCAL_CAP).await?))
    }

    /// `DP_REMOTE_CAP`.
    pub async fn remote_cap<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<DpCap>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        Ok(DpCap(self.read(hal, ctl, DP_REMOTE_CAP).await?))
    }

    /// Write `DP_REMOTE_CAP`.
    pub async fn set_remote_cap<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        c: DpCap,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        self.write(hal, ctl, DP_REMOTE_CAP, c.raw()).await
    }

    /// `DP_COMMON_CAP`.
    pub async fn common_cap<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<DpCap>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        Ok(DpCap(self.read(hal, ctl, DP_COMMON_CAP).await?))
    }

    /// The connection-manager handshake on a DP OUT before the capability
    /// exchange (`tb_dp_cm_handshake()`): `DP_STATUS_CTRL.UF | CMHS` set,
    /// then wait for the adapter to clear `CMHS`.
    pub async fn cm_handshake<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        t: &Timeouts,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let v = DpStatusCtrl(self.read(hal, ctl, DP_STATUS_CTRL).await?)
            .with(DpStatusCtrl::UF, 1)
            .with(DpStatusCtrl::CMHS, 1);
        self.write(hal, ctl, DP_STATUS_CTRL, v.raw()).await?;
        let mut w = hw::wait::Paced::start(
            hal,
            Wait::DpHandshake {
                route: self.route,
                port: self.port,
            },
            t.dp_handshake,
        );
        loop {
            let v = self.read(hal, ctl, DP_STATUS_CTRL).await?;
            if !DpStatusCtrl(v).is_set(DpStatusCtrl::CMHS) {
                w.ready(());
                return Ok(());
            }
            w.not_yet(v).await?;
        }
    }

    async fn cs2_update<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        f: impl FnOnce(AdpDpCs2) -> Result<AdpDpCs2>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        self.need_usb4_dpin()?;
        let v = f(AdpDpCs2(self.read(hal, ctl, ADP_DP_CS_2).await?))?;
        self.write(hal, ctl, ADP_DP_CS_2, v.raw()).await
    }

    /// `usb4_dp_port_set_cm_id()`.
    pub async fn set_cm_id<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>, id: u8) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        self.cs2_update(hal, ctl, |v| Ok(v.with(AdpDpCs2::CM_ID, u32::from(id))))
            .await
    }

    /// `usb4_dp_port_bandwidth_mode_supported()`: `DP_LOCAL_CAP.BW_MODE`
    /// of a USB4 DP IN. A failed read is "no".
    pub async fn bw_mode_supported<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if !self.is_usb4_dpin() {
            return Ok(false);
        }
        Ok(self.local_cap(hal, ctl).await?.is_set(DpCap::BW_MODE))
    }

    /// `usb4_dp_port_bandwidth_mode_enabled()`: `ADP_DP_CS_8.DPME`.
    pub async fn bw_mode_enabled<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<bool>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        if !self.is_usb4_dpin() {
            return Ok(false);
        }
        Ok(AdpDpCs8(self.read(hal, ctl, ADP_DP_CS_8).await?).is_set(AdpDpCs8::DPME))
    }

    /// `usb4_dp_port_set_cm_bandwidth_mode_supported()`: `ADP_DP_CS_2.CMMS`.
    pub async fn set_cmms<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>, on: bool) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        self.cs2_update(hal, ctl, |v| Ok(v.with(AdpDpCs2::CMMS, u32::from(on))))
            .await
    }

    /// `usb4_dp_port_set_group_id()`.
    pub async fn set_group_id<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>, group: u8) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        self.cs2_update(hal, ctl, |v| {
            Ok(v.with(AdpDpCs2::GROUP_ID, u32::from(group)))
        })
        .await
    }

    /// `usb4_dp_port_set_nrd()`.
    pub async fn set_nrd<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        rate: u32,
        lanes: u32,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let route = self.route;
        let port = self.port;
        self.cs2_update(hal, ctl, |v| {
            wdp::set_nrd(v, rate, lanes).ok_or_else(|| Invalid::AdapterType { route, port }.into())
        })
        .await
    }

    /// `usb4_dp_port_granularity()`.
    pub async fn granularity<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<u32>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        self.need_usb4_dpin()?;
        let v = AdpDpCs2(self.read(hal, ctl, ADP_DP_CS_2).await?);
        granularity(v).ok_or_else(|| {
            Invalid::AdapterType {
                route: self.route,
                port: self.port,
            }
            .into()
        })
    }

    /// `usb4_dp_port_set_granularity()`.
    pub async fn set_granularity<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>, g: u32) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let route = self.route;
        let port = self.port;
        self.cs2_update(hal, ctl, |v| {
            let code = granularity_code(g).ok_or(Invalid::AdapterType { route, port })?;
            Ok(v.with(AdpDpCs2::GR, code))
        })
        .await
    }

    /// `usb4_dp_port_set_estimated_bandwidth()`: `bw` Mb/s rounded down
    /// to the programmed granularity.
    pub async fn set_estimated<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>, bw: u32) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let g = self.granularity(hal, ctl).await?;
        self.cs2_update(hal, ctl, |v| {
            Ok(v.with(AdpDpCs2::ESTIMATED_BW, to_units(bw, g)))
        })
        .await
    }

    /// `usb4_dp_port_allocated_bandwidth()`: `DP_STATUS.ALLOCATED_BW` in Mb/s.
    pub async fn allocated<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<u32>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let g = self.granularity(hal, ctl).await?;
        let s = DpStatus(self.read(hal, ctl, DP_STATUS).await?);
        Ok(wdp::allocated(s, g))
    }

    /// `usb4_dp_port_allocate_bandwidth()`: `DP_STATUS.ALLOCATED_BW` set,
    /// `ADP_DP_CS_2.CA` set, then (`usb4_dp_port_wait_and_clear_cm_ack()`)
    /// `CA` cleared, wait for the DPTX to clear `ADP_DP_CS_8.DR`, and `CA`
    /// cleared again.
    pub async fn allocate<H, M, D>(
        &self,
        hal: &H,
        ctl: &mut Ctl<M, D>,
        timeouts: &Timeouts,
        bw: u32,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let gran = self.granularity(hal, ctl).await?;
        let status = DpStatus(self.read(hal, ctl, DP_STATUS).await?)
            .with(DpStatus::ALLOCATED_BW, to_units(bw, gran));
        self.write(hal, ctl, DP_STATUS, status.raw()).await?;
        self.cs2_update(hal, ctl, |v| Ok(v.with(AdpDpCs2::CA, 1)))
            .await?;
        self.cs2_update(hal, ctl, |v| Ok(v.without(AdpDpCs2::CA)))
            .await?;
        let mut w = hw::wait::Paced::start(
            hal,
            Wait::DpCmAck {
                route: self.route,
                port: self.port,
            },
            timeouts.dp_cm_ack,
        );
        loop {
            let v = self.read(hal, ctl, ADP_DP_CS_8).await?;
            if !AdpDpCs8(v).is_set(AdpDpCs8::DR) {
                w.ready(());
                break;
            }
            w.not_yet(v).await?;
        }
        self.cs2_update(hal, ctl, |v| Ok(v.without(AdpDpCs2::CA)))
            .await
    }

    /// `usb4_dp_port_requested_bandwidth()`: the DPTX's request in Mb/s,
    /// or `None` if `ADP_DP_CS_8.DR` is clear (`-ENODATA`).
    pub async fn requested<H, M, D>(&self, hal: &H, ctl: &mut Ctl<M, D>) -> Result<Option<u32>>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D: DmaBuffer,
    {
        let g = self.granularity(hal, ctl).await?;
        let v = AdpDpCs8(self.read(hal, ctl, ADP_DP_CS_8).await?);
        Ok(v.is_set(AdpDpCs8::DR)
            .then(|| v.get(AdpDpCs8::REQUESTED_BW) * g))
    }
}
