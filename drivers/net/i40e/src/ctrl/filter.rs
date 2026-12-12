//! The main VSI's MAC/VLAN filters and promiscuous modes (Linux
//! `i40e_main.c`: `i40e_rm_default_mac_filter()`, `i40e_config_netdev()`'s
//! address and broadcast filters, `i40e_sync_vsi_filters()`,
//! `i40e_aqc_add_filters()`, `i40e_aqc_del_filters()`,
//! `i40e_update_filter_state()`, `i40e_aqc_broadcast_filter()`,
//! `i40e_set_promiscuous()`).
//!
//! Linux keeps the filter list in a hash table inside `struct i40e_vsi`
//! and a service-task subtask pushes its changes. Here the list is the
//! caller's: a slice of [`Filter`]s whose `state` says what the device
//! should do with each ([`FilterState::New`] to add, [`FilterState::Remove`]
//! to remove), and [`Controller::sync_filters`] is the subtask, writing the
//! outcome back into the states. What the controller keeps is only what
//! Linux keeps per VSI beside the list: the overflow-promiscuous latch,
//! its threshold and the Rx mode firmware currently has.

use hw::{ByteSource, DmaBuffer, Hal, Mmio};

use super::Controller;
use crate::error::{Error, Invalid, Result, Step, Wait};
use crate::wire::aq::opc;
use crate::wire::filter::{self, AddElem, ELEM_SIZE, MacVlan, RemoveElem};
use libie::AqRc;
use libie::cq::{Completion, Data};

pub use eth::MacAddr;

/// `enum i40e_filter_state`, the states the caller sees.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FilterState {
    /// To be added at the next sync (`I40E_FILTER_NEW`).
    New,
    /// Firmware has it (`I40E_FILTER_ACTIVE`).
    Active,
    /// Firmware had no room (`I40E_FILTER_FAILED`); the VSI is in
    /// overflow promiscuous mode while any is failed. Set it back to `New`
    /// to try again.
    Failed,
    /// To be removed at the next sync (`I40E_FILTER_REMOVE`).
    Remove,
    /// Removed by the last sync; the caller may reuse the slot (Linux
    /// frees it).
    Removed,
}

/// One entry of the caller's filter list (`struct i40e_mac_filter`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Filter {
    /// Address and VLAN.
    pub mac_vlan: MacVlan,
    /// What to do with it, and what was done.
    pub state: FilterState,
}

impl Filter {
    /// A filter to add (`i40e_add_filter()`).
    #[must_use]
    pub const fn new(addr: MacAddr, vlan: Option<u16>) -> Self {
        Self {
            mac_vlan: MacVlan { addr, vlan },
            state: FilterState::New,
        }
    }

    /// `i40e_del_filter()`: mark for removal (a filter firmware never took
    /// is simply dropped).
    pub const fn remove(&mut self) {
        self.state = match self.state {
            FilterState::New | FilterState::Removed => FilterState::Removed,
            _ => FilterState::Remove,
        };
    }

    const fn is_broadcast(&self) -> bool {
        self.mac_vlan.addr.is_broadcast()
    }
}

/// The filters `i40e_config_netdev()` gives the main VSI: its address and
/// broadcast, both on any VLAN.
#[must_use]
pub const fn default_filters(addr: MacAddr) -> [Filter; 2] {
    [
        Filter::new(addr, None),
        Filter::new(MacAddr::BROADCAST, None),
    ]
}

/// What the stack asks of the receive path (`IFF_PROMISC`,
/// `IFF_ALLMULTI`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxMode {
    /// Every frame (`IFF_PROMISC`).
    pub promisc: bool,
    /// Every multicast frame (`IFF_ALLMULTI`).
    pub allmulti: bool,
}

/// The VSI's filter bookkeeping beside the list (`vsi->state`'s
/// `__I40E_VSI_OVERFLOW_PROMISC`, `vsi->promisc_threshold`,
/// `vsi->current_netdev_flags`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FilterMode {
    /// The Rx mode firmware has.
    pub rx_mode: RxMode,
    /// Promiscuous mode forced on because firmware ran out of filters.
    pub overflow: bool,
    /// Active filters below which overflow mode ends (three quarters of
    /// the count when it began).
    pub threshold: u16,
    /// Promiscuous mode as firmware has it (`pf->cur_promisc`).
    pub promisc: bool,
}

/// What [`Controller::sync_filters`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FilterSync {
    /// Filters firmware took.
    pub added: u16,
    /// Filters firmware had no room for.
    pub failed: u16,
    /// Filters removed.
    pub removed: u16,
    /// Active filters after the sync (`vsi->active_filters`).
    pub active: u16,
    /// Admin commands sent.
    pub commands: u16,
    /// A remove firmware refused with something other than `ENOENT`
    /// (Linux: "ignoring delete macvlan error", `-EIO`).
    pub remove_error: Option<AqRc>,
    /// A promiscuous-mode change firmware refused (Linux returns it; the
    /// next sync tries again).
    pub mode_error: Option<AqRc>,
    /// The VSI is in overflow promiscuous mode.
    pub overflow: bool,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// The filter bookkeeping.
    #[must_use]
    pub const fn filter_mode(&self) -> FilterMode {
        self.filters
    }

    /// `i40e_rm_default_mac_filter()`: remove whatever filter the NVM
    /// loaded for `addr`, both ways firmware might hold it (on VLAN 0, then
    /// ignoring the VLAN); errors ignored ("some firmware does it this
    /// way..."), a departed device is not.
    pub(super) async fn rm_default_mac_filter<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        seid: u16,
        addr: MacAddr,
    ) -> Result<()> {
        for vlan in [Some(0), None] {
            let e = RemoveElem::for_filter(MacVlan { addr, vlan });
            self.aq.stage(0, &e.encode())?;
            let r = self
                .admin(
                    hal,
                    filter::remove_macvlan(seid, 1),
                    Data::Staged(ELEM_SIZE as u16),
                )
                .await;
            if matches!(r, Err(Error::Gone)) {
                return Err(Error::Gone);
            }
            // linux: i40e_rm_default_mac_filter() ignores both removes.
            hw::ignore(
                hal,
                Wait::AdminCommand {
                    opcode: opc::REMOVE_MACVLAN,
                },
                r.and_then(Completion::ok),
            );
        }
        Ok(())
    }

    /// `i40e_sync_vsi_filters()` for the main VSI: remove every filter in
    /// [`FilterState::Remove`] and add every one in [`FilterState::New`],
    /// in batches of as many elements as the Admin Queue buffer holds
    /// (the broadcast filter as the broadcast promiscuous bit), record each
    /// outcome in its state, enter or leave overflow promiscuous mode, then
    /// apply `mode` (`IFF_ALLMULTI` as multicast promiscuous,
    /// `IFF_PROMISC` or overflow through [`set_promiscuous`]). Firmware
    /// refusals are reported in the [`FilterSync`]; a timeout or a departed
    /// device is an error, leaving the unsent entries as they were.
    ///
    /// [`set_promiscuous`]: Self::set_promiscuous
    pub async fn sync_filters<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        filters: &mut [Filter],
        mode: RxMode,
    ) -> Result<FilterSync> {
        let seid = self.vsi.ok_or(Invalid::NotReady(Step::Switch))?.seid;
        let mut rep = FilterSync::default();
        let old_overflow = self.filters.overflow;
        let batch = usize::from(filter::batch_len(self.aq.geometry().sq_buf));
        if batch == 0 {
            return Err(Invalid::AqBufferSize(u32::from(self.aq.geometry().sq_buf)).into());
        }

        // Deletes first.
        let mut staged = 0usize;
        let mut first = 0usize;
        for i in 0..filters.len() {
            if filters[i].state != FilterState::Remove {
                continue;
            }
            if filters[i].is_broadcast() {
                // A refusal only forces overflow mode (i40e_aqc_broadcast_filter()).
                self.broadcast_filter(hal, seid, filters[i], false).await?;
                rep.commands += 1;
                filters[i].state = FilterState::Removed;
                rep.removed += 1;
                continue;
            }
            if staged == 0 {
                first = i;
            }
            let e = RemoveElem::for_filter(filters[i].mac_vlan);
            self.aq.stage(staged * ELEM_SIZE, &e.encode())?;
            staged += 1;
            if staged == batch {
                self.del_batch(hal, seid, filters, first, i + 1, staged, &mut rep)
                    .await?;
                staged = 0;
            }
        }
        if staged > 0 {
            let end = filters.len();
            self.del_batch(hal, seid, filters, first, end, staged, &mut rep)
                .await?;
        }

        // Then adds.
        let mut staged = 0usize;
        for i in 0..filters.len() {
            if filters[i].state != FilterState::New {
                continue;
            }
            if filters[i].is_broadcast() {
                let failed = self.broadcast_filter(hal, seid, filters[i], true).await?;
                rep.commands += 1;
                if failed {
                    filters[i].state = FilterState::Failed;
                    rep.failed += 1;
                } else {
                    filters[i].state = FilterState::Active;
                    rep.added += 1;
                }
                continue;
            }
            if staged == 0 {
                first = i;
            }
            let e = AddElem::for_filter(filters[i].mac_vlan);
            self.aq.stage(staged * ELEM_SIZE, &e.encode())?;
            staged += 1;
            if staged == batch {
                self.add_batch(hal, seid, filters, first, i + 1, staged, &mut rep)
                    .await?;
                staged = 0;
            }
        }
        if staged > 0 {
            let end = filters.len();
            self.add_batch(hal, seid, filters, first, end, staged, &mut rep)
                .await?;
        }

        // "Determine the number of active and failed filters."
        let mut active = 0u16;
        let mut failed = 0u16;
        for f in filters.iter() {
            match f.state {
                FilterState::Active => active += 1,
                FilterState::Failed => failed += 1,
                _ => {}
            }
        }
        rep.active = active;
        // "Check if we are able to exit overflow promiscuous mode."
        if old_overflow && failed == 0 && active < self.filters.threshold {
            self.filters.overflow = false;
            self.filters.threshold = 0;
        }
        let new_overflow = self.filters.overflow;
        if !old_overflow && new_overflow {
            self.filters.threshold = active * 3 / 4;
        }
        rep.overflow = new_overflow;

        // "check for changes in promiscuous modes"
        if mode.allmulti != self.filters.rx_mode.allmulti {
            let r = self
                .admin(
                    hal,
                    filter::set_vsi_multicast_promiscuous(seid, mode.allmulti),
                    Data::None,
                )
                .await?;
            rep.commands += 1;
            match r.rc() {
                AqRc::Ok => self.filters.rx_mode.allmulti = mode.allmulti,
                rc => rep.mode_error = Some(rc),
            }
        }
        let want = mode.promisc || new_overflow;
        if mode.promisc != self.filters.rx_mode.promisc || old_overflow != new_overflow {
            let (n, rc) = self.set_promiscuous(hal, want).await?;
            rep.commands += n;
            match rc {
                AqRc::Ok => self.filters.rx_mode.promisc = mode.promisc,
                rc => rep.mode_error = Some(rc),
            }
        }
        Ok(rep)
    }

    /// Send the staged removes for `filters[first..end]` (the entries in
    /// `Remove` there, `count` of them) and mark them removed
    /// (`i40e_aqc_del_filters()`: `ENOENT` is not an error).
    #[allow(clippy::too_many_arguments)]
    async fn del_batch<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        seid: u16,
        filters: &mut [Filter],
        first: usize,
        end: usize,
        count: usize,
        rep: &mut FilterSync,
    ) -> Result<()> {
        let len = (count * ELEM_SIZE) as u16;
        let c = self
            .admin(
                hal,
                filter::remove_macvlan(seid, count as u16),
                Data::Staged(len),
            )
            .await?;
        rep.commands += 1;
        if !matches!(c.rc(), AqRc::Ok | AqRc::Enoent) {
            rep.remove_error = Some(c.rc());
        }
        for f in &mut filters[first..end] {
            if f.state == FilterState::Remove && !f.is_broadcast() {
                f.state = FilterState::Removed;
                rep.removed += 1;
            }
        }
        Ok(())
    }

    /// Send the staged adds for `filters[first..end]` and record each
    /// element's `match_method` (`i40e_aqc_add_filters()`,
    /// `i40e_update_filter_state()`): any refused forces overflow
    /// promiscuous mode on the main VSI.
    #[allow(clippy::too_many_arguments)]
    async fn add_batch<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        seid: u16,
        filters: &mut [Filter],
        first: usize,
        end: usize,
        count: usize,
        rep: &mut FilterSync,
    ) -> Result<()> {
        let len = (count * ELEM_SIZE) as u16;
        // Firmware's return code only names the failure; each element's
        // `match_method` says which (the buffer comes back either way).
        let _rc = self
            .admin(
                hal,
                filter::add_macvlan(seid, count as u16),
                Data::Staged(len),
            )
            .await?
            .rc();
        rep.commands += 1;
        let resp = self.aq.response();
        let mut k = 0usize;
        let mut taken = 0usize;
        for f in &mut filters[first..end] {
            if f.state != FilterState::New || f.is_broadcast() {
                continue;
            }
            if k == count {
                break;
            }
            let mut raw = [0u8; ELEM_SIZE];
            resp.read_into(k * ELEM_SIZE, &mut raw);
            if AddElem::decode(&raw).added() {
                f.state = FilterState::Active;
                rep.added += 1;
                taken += 1;
            } else {
                f.state = FilterState::Failed;
                rep.failed += 1;
            }
            k += 1;
        }
        if taken != count {
            self.filters.overflow = true;
        }
        Ok(())
    }

    /// `i40e_aqc_broadcast_filter()`: the broadcast filter is the
    /// broadcast promiscuous bit, on every VLAN or one. Returns whether
    /// firmware refused it (which forces overflow promiscuous mode).
    async fn broadcast_filter<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        seid: u16,
        f: Filter,
        enable: bool,
    ) -> Result<bool> {
        let d = match f.mac_vlan.vlan {
            None => filter::set_vsi_broadcast(seid, enable),
            Some(v) => filter::set_vsi_bc_promisc_on_vlan(seid, enable, v),
        };
        let c = self.admin(hal, d, Data::None).await?;
        let failed = c.rc() != AqRc::Ok;
        if failed {
            self.filters.overflow = true;
        }
        Ok(failed)
    }

    /// `i40e_set_promiscuous()`: with a main VEB outside multi-function
    /// mode the main VSI becomes the port's default VSI (it then sees all
    /// unicast, multicast and VLAN traffic but not VF or VMDq traffic);
    /// otherwise unicast (receive-only on API 1.5+) and multicast
    /// promiscuous. Returns the commands sent and firmware's answer (the
    /// last one's, as Linux's `aq_ret`).
    pub async fn set_promiscuous<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        promisc: bool,
    ) -> Result<(u16, AqRc)> {
        let seid = self.vsi.ok_or(Invalid::NotReady(Step::Switch))?.seid;
        let caps = self.detected.func_caps;
        let mfp = caps.npar_enable || caps.flex10_enable;
        let rc = if self.detected.seids.veb.is_some() && !mfp {
            let c = self
                .admin(hal, filter::set_default_vsi(seid, promisc), Data::None)
                .await?;
            (1, c.rc())
        } else {
            let api_1_5 = self.detected.fw.api_ge(1, 5);
            let c = self
                .admin(
                    hal,
                    filter::set_vsi_unicast_promiscuous(seid, promisc, true, api_1_5),
                    Data::None,
                )
                .await?;
            // linux: i40e_set_promiscuous() only logs the unicast failure;
            // the multicast result is what it returns.
            hw::ignore(
                hal,
                Wait::AdminCommand {
                    opcode: opc::SET_VSI_PROMISCUOUS_MODES,
                },
                c.ok::<crate::error::Vocab>(),
            );
            let c = self
                .admin(
                    hal,
                    filter::set_vsi_multicast_promiscuous(seid, promisc),
                    Data::None,
                )
                .await?;
            (2, c.rc())
        };
        if rc.1 == AqRc::Ok {
            self.filters.promisc = promisc;
        }
        Ok(rc)
    }
}
