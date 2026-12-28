//! CESTA resource manager: a hardware arbiter that turns the power state
//! of a subsystem into clock and bandwidth votes. linux: include/soc/qcom/crm.h.
use core::future::Future;
use hw::{Diag, Sleep, error::BusError};

/// Who votes. linux: enum crm_drv_type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Client {
    /// A hardware block. Its votes are kept and take effect together on
    /// [`Crm::apply`], from when on the block picks a power state itself.
    Hardware(u8),
    /// Software. Its votes take effect at once.
    Software(u8),
}

/// Power states of a software client. linux: enum crm_sw_drv_state.
/// Hardware clients number their own states from zero, lowest first.
pub mod state {
    /// Now.
    pub const ACTIVE: u8 = 0;
    /// While the subsystem is down.
    pub const SLEEP: u8 = 1;
    /// When the subsystem resumes.
    pub const WAKE: u8 = 2;
}

/// What is voted for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Resource {
    /// Performance level of a virtual clock domain, 0 to 7.
    Level,
    /// Bandwidth of a node, in the [`crate::bcm`] format.
    Bandwidth,
    /// Bandwidth passed on to RPMh unchanged, same format.
    PassThrough,
}

/// One vote. linux: struct crm_cmd.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vote {
    /// Voter.
    pub client: Client,
    /// Kind of resource.
    pub resource: Resource,
    /// Clock domain or node number.
    pub index: u8,
    /// Power state the value is for.
    pub state: u8,
    /// Level or packed bandwidth.
    pub data: u32,
}

/// Word by which a display path hands a frame to its hardware client. The
/// owner of the client makes it, the display driver writes it.
/// linux: struct sde_ctl_cesta_cfg.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Flush {
    /// Hardware client.
    pub client: u8,
    /// Register value.
    pub word: u32,
    /// Wait until the client took it.
    pub wait: bool,
}

/// One resource manager.
pub trait Crm {
    /// Controller error.
    type Error: BusError;
    /// Place one vote. For an active software vote return once it holds.
    /// linux: crm_write_perf_ol, crm_write_bw_vote, crm_write_bw_pt_vote.
    fn vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        vote: Vote,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Hand all votes kept for hardware client `client` to the hardware.
    /// linux: crm_write_pwr_states.
    fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: u8,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Level clock domain `index` runs at. linux: crm_read_curr_perf_ol.
    fn level(&self, index: u8) -> Result<u8, Self::Error>;
}
impl<C: Crm + ?Sized> Crm for &mut C {
    type Error = C::Error;
    fn vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        vote: Vote,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).vote(h, vote)
    }
    fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: u8,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).apply(h, client)
    }
    fn level(&self, index: u8) -> Result<u8, Self::Error> {
        (**self).level(index)
    }
}
