//! Double VLAN mode after the package download (Linux `ice_vlan_mode.c`
//! `ice_set_vlan_mode()`, `ice_post_pkg_dwnld_vlan_mode_cfg()`;
//! `ice_ddp.c` `ice_post_dwnld_pkg_actions()`).

use hw::{ByteSource, DmaBuffer, Hal, Mmio, log};

use super::Controller;
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::wire::ddp::{BUF_SIZE, BufTable, PkgError};
use crate::wire::vlan::{
    self, DVM_DFLT_RECIPES, GET_RECIPE_LEN, RECIPE_ELEM_SIZE, RecipeUpdate, VLAN_MODE_SIZE,
    VlanModeParams,
};
use libie::cq::Data;

/// What the driver learned about the VLAN mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct VlanInfo {
    /// Firmware runs in double VLAN mode (`hw->dvm_ena`, cached after the
    /// package by `ice_cache_vlan_mode()`).
    pub dvm: bool,
    /// The package's metadata says it supports DVM (`None`: not asked;
    /// only the PF that downloads the package asks).
    pub pkg_supports: Option<bool>,
    /// Firmware answers Get VLAN Mode (`None`: not asked).
    pub fw_supports: Option<bool>,
    /// DVM setup failed and single VLAN mode was configured instead.
    pub fell_back: bool,
    /// Boost TCAM entries updated for DVM.
    pub boost_updates: u16,
}

/// A command firmware refused: Linux's "not supported" for these probes.
const fn refused(e: &Error) -> bool {
    matches!(e, Error::Device(Fault::Command { .. }))
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// `ice_pkg_get_supported_vlan_mode()`: Upload Section of the Rx parser
    /// metadata init table, one entry; a refusal reads as "no".
    async fn pkg_supports_dvm<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<bool> {
        let req = vlan::meta_init_request();
        let byte = |i: usize| req.get(i).copied().unwrap_or(0);
        let r = self
            .command(
                hal,
                vlan::upload_section(),
                Data::Gen(BUF_SIZE as u16, &byte),
            )
            .await;
        match r {
            Ok(_) => Ok(vlan::pkg_supports_dvm(&self.aq.response())),
            Err(e) if refused(&e) => Ok(false),
            Err(e) => Err(e),
        }
    }

    /// `ice_aq_get_vlan_mode()`: `Some(dvm)`, or `None` when firmware
    /// refuses the command (it predates VLAN modes).
    async fn get_vlan_mode<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<Option<bool>> {
        let r = self
            .command(
                hal,
                vlan::get_vlan_mode(),
                Data::Read(VLAN_MODE_SIZE as u16),
            )
            .await;
        match r {
            Ok(_) => Ok(Some(vlan::dvm_enabled(&self.aq.response()))),
            Err(e) if refused(&e) => Ok(None),
            Err(e) => Err(e),
        }
    }

    /// `ice_aq_set_vlan_mode()`.
    async fn set_vlan_params<H: Hal + ?Sized>(&mut self, hal: &H, p: VlanModeParams) -> Result<()> {
        let buf = p.encode();
        self.command(hal, vlan::set_vlan_mode(), Data::Write(&buf))
            .await?;
        Ok(())
    }

    /// `ice_update_recipe_lkup_idx()`: read the recipe, change one lookup,
    /// write it back.
    async fn update_recipe<H: Hal + ?Sized>(&mut self, hal: &H, u: &RecipeUpdate) -> Result<()> {
        let rid = u.rid;
        let first = move |i: usize| if i == 0 { rid } else { 0 };
        let d = self
            .command(
                hal,
                vlan::get_recipe(rid),
                Data::Gen(GET_RECIPE_LEN as u16, &first),
            )
            .await?;
        let resp = self.aq.response();
        if d.p16(0) == 0 || resp.len() < RECIPE_ELEM_SIZE {
            return Err(Fault::Protocol {
                opcode: crate::wire::aq::opc::GET_RECIPE,
            }
            .into());
        }
        let mut elem = [0u8; RECIPE_ELEM_SIZE];
        resp.read_into(0, &mut elem);
        let Some(e) = vlan::update_recipe(&elem, u) else {
            return Err(Fault::Protocol {
                opcode: crate::wire::aq::opc::GET_RECIPE,
            }
            .into());
        };
        self.command(hal, vlan::add_recipe(1), Data::Write(&e))
            .await?;
        Ok(())
    }

    /// `ice_set_dvm()`: the mode, the default recipes, the port, then the
    /// package's DVM/SVM boost TCAM entries (`ice_set_dvm_boost_entries()`).
    async fn set_dvm<H: Hal + ?Sized>(&mut self, hal: &H, bufs: BufTable<'_>) -> Result<()> {
        self.set_vlan_params(hal, VlanModeParams::DVM).await?;
        for u in &DVM_DFLT_RECIPES {
            self.update_recipe(hal, u).await?;
        }
        self.command(hal, vlan::set_port_params(true, 0), Data::None)
            .await?;
        let mut n = 0u16;
        for h in vlan::dvm_hints(bufs) {
            let entry = vlan::find_boost_entry(bufs, h.boost_addr).ok_or(Invalid::Package {
                why: PkgError::BoostEntry { addr: h.boost_addr },
            })?;
            let buf = vlan::boost_update(entry, h.enable).ok_or(Invalid::Package {
                why: PkgError::BoostEntry { addr: h.boost_addr },
            })?;
            // ice_update_pkg_no_lock(hw, buf, 1): one buffer, the last
            self.command(hal, vlan::update_pkg(true), Data::Write(&buf))
                .await?;
            n += 1;
        }
        self.detected.vlan.boost_updates = n;
        Ok(())
    }

    /// `ice_set_svm()`: the port first, then the mode.
    async fn set_svm<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.command(hal, vlan::set_port_params(false, 0), Data::None)
            .await?;
        self.set_vlan_params(hal, VlanModeParams::SVM).await
    }

    /// `ice_set_vlan_mode()` with the global configuration lock held after
    /// a download: nothing unless the package and firmware both support
    /// DVM; DVM, or SVM if setting DVM failed. `bufs` is the downloaded
    /// segment's buffer table (the package hints).
    pub(super) async fn set_vlan_mode<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        bufs: BufTable<'_>,
    ) -> Result<()> {
        self.detected.vlan.boost_updates = 0;
        self.detected.vlan.fell_back = false;
        let pkg = self.pkg_supports_dvm(hal).await?;
        self.detected.vlan.pkg_supports = Some(pkg);
        if !pkg {
            log!(hal, Debug, "DDP doesn't support DVM");
            return Ok(());
        }
        let fw = self.get_vlan_mode(hal).await?.is_some();
        self.detected.vlan.fw_supports = Some(fw);
        if !fw {
            log!(hal, Debug, "FW doesn't support DVM");
            return Ok(());
        }
        match self.set_dvm(hal, bufs).await {
            Ok(()) => Ok(()),
            Err(Error::Gone) => Err(Error::Gone),
            Err(e) => {
                log!(hal, Debug, "failed to set double VLAN mode: {e}");
                self.detected.vlan.fell_back = true;
                self.set_svm(hal).await
            }
        }
    }

    /// `ice_post_pkg_dwnld_vlan_mode_cfg()` → `ice_cache_vlan_mode()`:
    /// after the lock is released, every PF reads the mode (a failure
    /// reads as single VLAN mode).
    pub(super) async fn cache_vlan_mode<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let r = self.get_vlan_mode(hal).await;
        let dvm = match r {
            Ok(m) => m.unwrap_or(false),
            Err(Error::Gone) => return Err(Error::Gone),
            Err(e) => {
                hw::ignore(hal, Wait::VlanMode, Err::<(), _>(e));
                false
            }
        };
        self.detected.vlan.dvm = dvm;
        if !dvm {
            log!(
                hal,
                Info,
                "QinQ functionality cannot be enabled on this device"
            );
        }
        Ok(())
    }
}
