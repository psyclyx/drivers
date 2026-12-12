//! The physical port through ACCESS_REG: administrative state (PAOS) and
//! MTU (PMTU, with the NIC vport context), as Linux's Ethernet driver
//! sets them (`en_main.c` `mlx5e_set_dev_port_mtu()`,
//! `mlx5e_modify_admin_state()`; `port.c`, `vport.c`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::start_port`] | `mlx5e_nic_enable()`'s `mlx5e_set_dev_port_mtu()`, then `mlx5e_open()`'s `mlx5e_modify_admin_state(MLX5_PORT_UP)` |
//! | [`Controller::stop_port`] | `mlx5e_close()`: `mlx5e_modify_admin_state(MLX5_PORT_DOWN)` |
//! | [`Controller::set_mtu`] | `mlx5e_set_dev_port_mtu()`: PMTU, vport MTU, read back |

use hw::{DmaBuffer, Hal, Mmio};

use crate::ctrl::{Controller, State};
use crate::error::{Result, Wait};
use crate::pages::PagePool;
use crate::wire::commands::{Command, ModifyNicVportMtu, QueryNicVportContext};
use crate::wire::reg::{
    Paos, Pmtu, PortStatus, QueryPaos, QueryPmtu, SetPaos, SetPmtu, hw_to_sw_mtu, sw_to_hw_mtu,
};

impl<M: Mmio, D: DmaBuffer, P: PagePool> Controller<M, D, P> {
    /// Set the port's administrative state (`mlx5_set_port_admin_status()`).
    pub async fn set_port_admin<H: Hal + ?Sized>(&mut self, hal: &H, up: bool) -> Result<()> {
        self.require_init()?;
        let s = if up { PortStatus::Up } else { PortStatus::Down };
        self.exec(hal, &SetPaos(s)).await
    }

    /// The port's administrative and operational state
    /// (`mlx5_query_port_admin_status()`).
    pub async fn query_port_admin<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<Paos> {
        self.require_init()?;
        self.exec(hal, &QueryPaos).await
    }

    /// The port's maximum, administrative and operational hardware MTU
    /// (`mlx5_query_port_mtu()`).
    pub async fn query_port_mtu<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<Pmtu> {
        self.require_init()?;
        self.exec(hal, &QueryPmtu).await
    }

    /// `mlx5e_set_dev_port_mtu()`: write the hardware MTU for a netdev
    /// MTU of `sw_mtu` to PMTU and to the NIC vport context (whose result
    /// Linux ignores), then read back the MTU in effect (the vport's, or
    /// the port's operational MTU when the vport reports none) and return
    /// it as a netdev MTU.
    pub async fn set_mtu<H: Hal + ?Sized>(&mut self, hal: &H, sw_mtu: u16) -> Result<u16> {
        self.require_init()?;
        let hw_mtu = sw_to_hw_mtu(sw_mtu);
        self.exec(hal, &SetPmtu(hw_mtu)).await?;
        // "Update vport context MTU"
        let r = self.exec(hal, &ModifyNicVportMtu(hw_mtu)).await;
        match r {
            // a device that vanished or failed is not a result to ignore
            Err(e) if self.state() == State::Failed => return Err(e),
            r => hw::ignore(
                hal,
                Wait::Ignored {
                    opcode: ModifyNicVportMtu::OPCODE,
                },
                r,
            ),
        }
        // mlx5e_query_mtu(): "fallback to port oper mtu"
        let vport = match self.exec(hal, &QueryNicVportContext).await {
            Ok(v) => v.mtu,
            Err(e) if self.state() == State::Failed => return Err(e),
            Err(_) => 0,
        };
        let hw_now = if vport == 0 {
            self.exec(hal, &QueryPmtu).await?.oper
        } else {
            vport
        };
        let mtu = hw_to_sw_mtu(hw_now);
        if mtu != sw_mtu {
            hw::log!(
                hal,
                Warn,
                "VPort MTU {} is different than netdev mtu {}",
                mtu,
                sw_mtu
            );
        }
        Ok(mtu)
    }

    /// Bring the port up for traffic: the MTU (`mlx5e_set_dev_port_mtu()`),
    /// then the administrative state UP (`mlx5e_open()`). Returns the
    /// netdev MTU in effect.
    pub async fn start_port<H: Hal + ?Sized>(&mut self, hal: &H, sw_mtu: u16) -> Result<u16> {
        let mtu = self.set_mtu(hal, sw_mtu).await?;
        self.set_port_admin(hal, true).await?;
        Ok(mtu)
    }

    /// Take the port down (`mlx5e_close()`).
    pub async fn stop_port<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.set_port_admin(hal, false).await
    }
}
