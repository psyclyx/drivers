//! Exclusive handoff over the shared host-controller interface.
//! linux: xhci_hooks_impl_whi.c setup_transfer_ring and offload_connect_work.

use super::{Command, Controller, Direction, Error, Fault, Hal, Invalid, Result, Ring, Wait};
use usb::host::{DeviceHandle, IsochOffload, IsochRing, TransferError};

/// Required host-controller state for application processor sleep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HostSleep {
    /// No offload or loan remains. Use ordinary USB suspend and
    /// resume after checking the rest of the host topology.
    Suspend,
    /// Keep USB running. Retain xHCI, PHY, bandwidth, DMA mappings,
    /// event rings and remote interrupt routing across processor sleep.
    KeepRunning,
}

/// One endpoint held for the service. [`Self::published`] stays true
/// even across lost replies, until a confirmed disable or reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Loan {
    /// Handle of the configured USB device.
    pub device: DeviceHandle,
    /// USB endpoint address including direction.
    pub endpoint: u8,
    /// The peer may be using this ring.
    pub published: bool,
}

#[derive(Default)]
pub(super) struct Leases {
    held: [Option<Loan>; 2],
    // A disabled endpoint may still be cached by the service. Require
    // fresh descriptors or complete host teardown before reactivation.
    retired: u8,
}
impl Leases {
    pub(super) fn any(&self) -> bool {
        self.held.iter().any(Option::is_some)
    }
    pub(super) fn has_slot(&self, slot: u8) -> bool {
        self.held.iter().flatten().any(|l| l.device.0 == slot)
    }
    pub(super) fn in_use(&self) -> bool {
        self.held.iter().flatten().any(|l| l.published)
    }
    pub(super) fn ready(&self) -> bool {
        self.retired == 0 && self.held.iter().flatten().all(|l| l.published)
    }
    pub(super) fn publish(&mut self, cmd: Command) {
        if let Command::Isoch(dir, _) = cmd
            && let Some(loan) = self.held[dir as usize].as_mut()
        {
            loan.published = true;
        }
    }
    pub(super) fn ack(&mut self, cmd: Command) {
        match cmd {
            Command::Isoch(dir, _) => self.retired &= !(1 << dir as u8),
            Command::Offload(false) => {
                for (i, loan) in self.held.iter_mut().enumerate() {
                    if let Some(l) = loan
                        && l.published
                    {
                        self.retired |= 1 << i;
                        l.published = false;
                    }
                }
            }
            Command::Connection(None, false) => self.reset(),
            _ => {}
        }
    }
    pub(super) fn reset(&mut self) {
        for loan in self.held.iter_mut().flatten() {
            loan.published = false;
        }
        self.retired = 0;
    }
}
fn host_error(error: TransferError) -> Error {
    match error {
        TransferError::ControllerGone => Error::Gone,
        TransferError::Timeout(timeout) => Error::Timeout {
            waiting_for: Wait::Host,
            timeout,
        },
        _ => Fault::Host(error).into(),
    }
}

impl<P: ipc::Packet> Controller<'_, P> {
    /// Select the processor sleep path for streams using [`Self::lend`].
    /// Pass the slot of each active stream as reported by the audio
    /// owner. An explicit feedback endpoint alone is not a capture
    /// stream. Keep all loans and audio state stable until wake.
    ///
    /// With no active stream, first disable offload and reclaim the
    /// rings. This decision does not cover callers publishing unmanaged
    /// rings via [`Self::ring`]. Always recheck [`Self::current`] on wake.
    /// linux: `aoc/usb/usb_hooks_impl_whi.c` usb_vendor_dev_suspend
    /// and usb_vendor_dev_resume.
    pub fn host_sleep(
        &self,
        playback: Option<DeviceHandle>,
        capture: Option<DeviceHandle>,
    ) -> Result<HostSleep> {
        self.check()?;
        self.session.read().sleep(playback, capture)
    }

    /// Outstanding HCD reservation for a direction, even on failure.
    #[must_use]
    pub const fn loan(&self, dir: Direction) -> Option<Loan> {
        self.session.read().loan(dir)
    }

    /// Reserve a configured, empty ring with the HCD and publish it to
    /// AoC. The service and xHCI must use the same bus addresses. Arrange
    /// for the peer to consume events on its own interrupter.
    ///
    /// On error or cancellation check [`Self::loan`]. Geometry failures
    /// and cancelled sends can leave an unpublished ring that still needs
    /// [`Self::reclaim`]. A published ring requires positive offload
    /// disable, [`Self::stop`] or [`Self::after_reset`] first.
    pub async fn lend<H: Hal + ?Sized, X: IsochOffload + ?Sized>(
        &mut self,
        h: &H,
        host: &mut X,
        device: DeviceHandle,
        endpoint: u8,
    ) -> Result<IsochRing<X::Speed>> {
        self.configured()?;
        let dir = Direction::from_endpoint(endpoint).ok_or(Invalid::Ring)?;
        if !self.connected(device.0) {
            return Err(Invalid::Device.into());
        }
        if self.loan(dir).is_some() {
            return Err(Invalid::Loan.into());
        }
        let shared = host.lend_isoch(h, device, endpoint).map_err(host_error)?;
        self.session.write().leases.held[dir as usize] = Some(Loan {
            device,
            endpoint,
            published: false,
        });
        if !shared.matches(device, endpoint) {
            return Err(Invalid::Ring.into());
        }
        let ring = Ring::from_host(&shared)?;
        self.exchange(h, Command::Isoch(dir, ring), self.state())
            .await?;
        Ok(shared)
    }

    /// Reclaim a ring from a quiescent peer. See [`super::Session::reclaim`].
    pub async fn reclaim<H: Hal, X: IsochOffload + ?Sized>(
        &mut self,
        h: &H,
        host: &mut X,
        dir: Direction,
    ) -> Result<()> {
        self.session.write().reclaim(h, host, dir).await
    }
}
impl super::Session {
    fn sleep(
        &self,
        playback: Option<DeviceHandle>,
        capture: Option<DeviceHandle>,
    ) -> Result<HostSleep> {
        if self.state == super::State::Pending {
            return Err(Invalid::State.into());
        }
        if playback.is_none() && capture.is_none() {
            if self.may_offload || self.leases.any() {
                return Err(Invalid::Loan.into());
            }
            return Ok(HostSleep::Suspend);
        }
        if self.state != super::State::Active || !self.leases.ready() {
            return Err(Invalid::Loan.into());
        }
        for (device, dir) in [
            (playback, Direction::Playback),
            (capture, Direction::Capture),
        ] {
            if let Some(device) = device {
                let loan = self.loan(dir).ok_or(Invalid::Loan)?;
                if device != loan.device || !self.connected(device.0) {
                    return Err(Invalid::Device.into());
                }
            }
        }
        Ok(HostSleep::KeepRunning)
    }

    /// Current reservation. Inspect it even if the last lease was cancelled.
    #[must_use]
    pub const fn loan(&self, dir: Direction) -> Option<Loan> {
        self.leases.held[dir as usize]
    }
    /// Stop, reset and return one ring to the original HCD. Quiesce the
    /// remote producer and consumer first. An interrupted operation keeps
    /// the reservation and is safe to retry.
    pub async fn reclaim<H: Hal, X: IsochOffload + ?Sized>(
        &mut self,
        h: &H,
        host: &mut X,
        dir: Direction,
    ) -> Result<()> {
        let loan = self.loan(dir).ok_or(Invalid::Loan)?;
        if loan.published {
            return Err(Invalid::Loan.into());
        }
        host.reclaim_isoch(h, loan.device, loan.endpoint)
            .await
            .map_err(host_error)?;
        self.leases.held[dir as usize] = None;
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(5)]
fn disable_retires_only_published_loans() {
    let mut leases = Leases::default();
    let before: u8 = kani::any();
    for i in 0..2 {
        if before & (4 << i) != 0 {
            leases.held[i] = Some(Loan {
                device: DeviceHandle(1),
                endpoint: if i == 0 { 0x81 } else { 1 },
                published: before & (1 << i) != 0,
            });
        }
    }
    let expected = ((before >> 2) & before) & 3;
    assert_eq!(leases.in_use(), expected != 0);
    leases.ack(Command::Offload(false));
    assert!(!leases.in_use());
    assert_eq!(leases.retired, expected);
    assert_eq!(leases.ready(), before & 12 == 0);
    leases.ack(Command::Offload(false));
    assert_eq!(leases.retired, expected);
    leases.ack(Command::Connection(None, false));
    assert_eq!(leases.retired, 0);
    assert_eq!(leases.any(), before & 12 != 0);
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(5)]
fn processor_sleep_requires_matching_producers() {
    let mut s = super::Session::new(super::Config::LINUX);
    s.state = if kani::any() {
        super::State::Ready
    } else {
        super::State::Active
    };
    s.may_offload = s.state == super::State::Active;
    let requests: [Option<u8>; 2] = kani::any();
    s.slots = kani::any();
    for i in 0..2 {
        if kani::any() {
            s.leases.held[i] = Some(Loan {
                device: DeviceHandle(kani::any()),
                endpoint: if i == 0 { 0x81 } else { 1 },
                published: kani::any(),
            });
        }
    }
    let decision = s.sleep(requests[1].map(DeviceHandle), requests[0].map(DeviceHandle));
    match decision {
        Ok(HostSleep::Suspend) => {
            assert!(!s.may_offload && !s.leases.any());
            assert!(requests[0].is_none() && requests[1].is_none());
        }
        Ok(HostSleep::KeepRunning) => {
            assert!(s.may_offload);
            assert!(requests[0].is_some() || requests[1].is_some());
            for (i, device) in requests.into_iter().enumerate() {
                if let Some(slot) = device {
                    let hold = s.leases.held[i].unwrap();
                    assert!(hold.published && hold.device.0 == slot && s.connected(slot));
                }
            }
        }
        Err(_) => (),
    }
}
