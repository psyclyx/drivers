//! PIL's proxy and SCM performance path requests.
//! linux: subsys-pil-tz.c pil_make_proxy_vote, pil_remove_proxy_vote,
//! scm_pas_enable_bw and scm_pas_disable_bw.
use super::{Power, Vote};
use crate::{Invalid, Result};
use hw::{Hal, Kind, error::BusError};
use interconnect::{Bandwidth, Path};

/// One dedicated interconnect request shared by selected vote groups.
/// Preserve this state over cancellation and recovery. The same logical
/// endpoint and backing power provider must be used throughout.
#[derive(Debug)]
#[must_use]
pub struct Reservation {
    groups: u8,
    bandwidth: Bandwidth,
    held: u8,
    enabled: u8,
    confirmed: Option<bool>,
}
impl Reservation {
    /// PIL_TZ_AVG_BW and PIL_TZ_PEAK_BW, in decimal kB/s.
    pub const LINUX: Bandwidth = Bandwidth::kbps(0, u32::MAX);
    /// Select one or more vote groups. If the SCM and proxy routes
    /// differ, give each its own reservation and provider binding.
    pub fn new(groups: &[Vote], bandwidth: Bandwidth) -> Result<Self> {
        let mut mask = 0;
        if bandwidth == Bandwidth::ZERO || groups.is_empty() {
            return Err(Invalid::Resources.into());
        }
        for &group in groups {
            if mask & group.bit() != 0 {
                return Err(Invalid::Resources.into());
            }
            mask |= group.bit();
        }
        Ok(Self {
            groups: mask,
            bandwidth,
            held: 0,
            enabled: 0,
            confirmed: Some(false),
        })
    }
    /// This group retains the path, including any uncertain operation.
    pub const fn held(&self, group: Vote) -> bool {
        self.held & group.bit() != 0
    }
    /// Confirmed active, released or awaiting reconciliation.
    pub const fn granted(&self) -> Option<bool> {
        self.confirmed
    }
    /// Lend this path and the underlying power provider. A clock
    /// or regulator request happens only after a successful path
    /// acquisition. Release the path after the last resource disable.
    pub fn port<'a, P: ?Sized, T: ?Sized, B: ?Sized>(
        &'a mut self,
        power: &'a mut P,
        path: &'a mut T,
        bus: &'a mut B,
    ) -> Fabric<'a, P, T, B> {
        Fabric {
            owner: self,
            power,
            path,
            bus,
        }
    }
}
/// Short-lived power binding to one interconnect route.
pub struct Fabric<'a, P: ?Sized, T: ?Sized, B: ?Sized> {
    owner: &'a mut Reservation,
    power: &'a mut P,
    path: &'a mut T,
    bus: &'a mut B,
}
impl<P: ?Sized, T: Path<B> + ?Sized, B: ?Sized> Fabric<'_, P, T, B> {
    async fn request<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        active: bool,
    ) -> core::result::Result<(), Kind> {
        if self.owner.confirmed == Some(active) {
            return Ok(());
        }
        self.owner.confirmed = None;
        let bw = if active {
            self.owner.bandwidth
        } else {
            Bandwidth::ZERO
        };
        self.path
            .request(self.bus, h, bw)
            .await
            .map_err(|e| e.bus_kind())?;
        self.owner.confirmed = Some(active);
        Ok(())
    }
}
impl<P: Power + ?Sized, T: Path<B> + ?Sized, B: ?Sized> Power for Fabric<'_, P, T, B> {
    type Error = Kind;
    async fn vote<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        group: Vote,
        on: bool,
    ) -> core::result::Result<(), Kind> {
        let bit = group.bit();
        if self.owner.groups & bit == 0 {
            return self
                .power
                .vote(h, group, on)
                .await
                .map_err(|e| e.bus_kind());
        }
        if on {
            self.owner.held |= bit;
            self.request(h, true).await?;
            self.owner.enabled |= bit;
            self.power
                .vote(h, group, true)
                .await
                .map_err(|e| e.bus_kind())?;
        } else {
            if self.owner.enabled & bit != 0 {
                self.power
                    .vote(h, group, false)
                    .await
                    .map_err(|e| e.bus_kind())?;
                self.owner.enabled &= !bit;
            }
            let next = self.owner.held & !bit;
            self.request(h, next != 0).await?;
            self.owner.held = next;
        }
        Ok(())
    }
}
#[cfg(kani)]
#[kani::proof]
#[kani::unwind(4)]
fn selected_groups() {
    let groups = [Vote::Proxy, Vote::Active, Vote::Secure];
    let i = usize::from(kani::any::<u8>() % 3);
    let j = usize::from(kani::any::<u8>() % 3);
    let result = Reservation::new(&[groups[i], groups[j]], Reservation::LINUX);
    assert_eq!(result.is_ok(), i != j);
    if let Ok(r) = result {
        assert_eq!(r.groups.count_ones(), 2);
        assert!(r.groups & groups[i].bit() != 0 && r.groups & groups[j].bit() != 0);
        assert_eq!(r.granted(), Some(false));
    }
}
