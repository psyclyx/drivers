//! Protected display streams on engines with separate normal and secure
//! context banks. Linux detaches the secure bank before SD_CTRL assigns
//! its streams to a direct translation domain. On return, CP_PIXEL has
//! to own the streams before that bank can be reattached.
//!
//! linux: qcom_scm-smc.c __qcom_scm_mem_protect_sd_ctrl,
//! sde_kms.c _sde_kms_{scm_call,detach_sec_cb,attach_sec_cb},
//! sde_rotator_core.c sde_rotator_secure_session_ctrl.

use crate::{
    Arg::{ReadWrite, Value},
    Error, Fault, Invalid, Request, Result, Scm, invoke,
    memory::{CP_CAMERA_PREVIEW, CP_PIXEL, CP_SEC_DISPLAY},
    service::SD_CTRL,
};
use hw::{BusAddr, DmaBuffer, Fence, Hal, error::BusError};

/// Maximum list size from sde_hw_catalog.h (`sec_sid_mask[MAX_BLOCKS]`).
pub const MAX_STREAMS: usize = 12;

/// SCM device identifier. The list contains one rotator SID or a set
/// of MDP SID masks in platform order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Device {
    /// SDE_ROTATOR_DEVICE.
    Rotator = 21,
    /// MDP_DEVICE_ID.
    Display = 0x1a,
}

/// Use of a directly addressed protected surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Purpose {
    /// Protected camera preview.
    Camera,
    /// Secure user interface. Only the display engine supports this.
    Ui,
}
impl Purpose {
    /// VM to which firmware routes the selected streams.
    #[must_use]
    pub const fn vmid(self) -> u8 {
        match self {
            Self::Camera => CP_CAMERA_PREVIEW,
            Self::Ui => CP_SEC_DISPLAY,
        }
    }
}

/// Acknowledged progress. A dropped future retains the pending operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Normal page-table translation, including CP_PIXEL.
    Attached,
    /// Quiesced, releasing the secure context bank.
    Detaching(Purpose),
    /// SD_CTRL issued. Finish recovery via [`Switch::release`].
    Switching(Purpose),
    /// Direct translation enabled for this purpose.
    Active(Purpose),
    /// CP_PIXEL request pending. Keep the bank detached.
    Returning(Purpose),
    /// Firmware permits reattaching the secure bank.
    Attaching(Purpose),
}

/// Caller-bound secure context bank. The nonsecure bank remains
/// available, for example for the rotator's completion buffer.
pub trait Bank {
    /// Context provider error.
    type Error: BusError;
    /// Set an absolute state. Ensure repeated calls after interruption
    /// converge to the requested state, including page-table updates and
    /// translation invalidation before returning success.
    fn attach<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        enabled: bool,
    ) -> impl core::future::Future<Output = core::result::Result<(), Self::Error>>;
}

fn bank_error(e: impl BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Context(k)),
    }
}

pub(crate) fn descriptor(
    device: Device,
    addr: BusAddr,
    capacity: usize,
    count: usize,
) -> Result<usize> {
    if count == 0 || count > MAX_STREAMS || (device == Device::Rotator && count != 1) {
        return Err(Invalid::Streams.into());
    }
    let n = count * 4;
    if capacity < n || !addr.is_aligned(4) || addr.0.checked_add(n as u64).is_none() {
        return Err(Invalid::Scratch.into());
    }
    Ok(n)
}

pub(crate) const fn request(device: Device, addr: BusAddr, bytes: usize, vmid: u8) -> Request {
    Request::new(
        SD_CTRL,
        [
            Value(device as u64),
            ReadWrite(addr),
            Value(bytes as u64),
            Value(vmid as u64),
        ],
    )
}

/// One exclusive owner for the streams and their firmware descriptor.
/// Provide physically addressed storage registered with QTEE when needed.
/// The caller owns all buffer VM assignments, page tables, display
/// interlocks and DMA quiescence across transitions.
pub struct Switch<D> {
    scratch: D,
    ids: [u32; MAX_STREAMS],
    count: usize,
    device: Device,
    phase: Phase,
    published: bool,
}
impl<D> Switch<D> {
    /// Device for which these streams are valid.
    #[must_use]
    pub const fn device(&self) -> Device {
        self.device
    }
    /// Most recent confirmed transition or pending recovery.
    #[must_use]
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Caller-provided stream list, in firmware order.
    #[must_use]
    pub fn streams(&self) -> &[u32] {
        &self.ids[..self.count]
    }
    /// Recover caller storage after returning to [`Phase::Attached`].
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.phase == Phase::Attached {
            Ok(self.scratch)
        } else {
            Err(self)
        }
    }
}
impl<D: DmaBuffer> Switch<D> {
    /// Bind a single secure rotator stream.
    pub fn rotator(scratch: D, sid: u32) -> Result<Self> {
        Self::new(scratch, Device::Rotator, &[sid])
    }
    /// Bind the display's secure stream masks.
    pub fn display(scratch: D, masks: &[u32]) -> Result<Self> {
        Self::new(scratch, Device::Display, masks)
    }
    fn new(scratch: D, device: Device, ids: &[u32]) -> Result<Self> {
        descriptor(device, scratch.bus_addr(), scratch.len(), ids.len())?;
        let mut copy = [0; MAX_STREAMS];
        copy[..ids.len()].copy_from_slice(ids);
        Ok(Self {
            scratch,
            ids: copy,
            count: ids.len(),
            device,
            phase: Phase::Attached,
            published: false,
        })
    }

    fn reclaim(&mut self, h: &(impl hw::Barrier + ?Sized)) {
        if self.published {
            // An interrupted pre-acceptance wait leaves the list published.
            h.fence(Fence::Full);
            self.scratch.sync_for_cpu(0, self.count * 4);
            self.published = false;
        }
    }

    async fn set_vm(
        &mut self,
        h: &(impl Hal + ?Sized),
        s: &mut (impl Scm + ?Sized),
        vmid: u8,
    ) -> Result<()> {
        self.reclaim(h);
        for (i, &id) in self.ids[..self.count].iter().enumerate() {
            self.scratch.write_u32_le(i * 4, id);
        }
        // SD_CTRL takes the payload byte count, even in a page-sized
        // QTEE allocation. Firmware is allowed to modify the list.
        let n = self.count * 4;
        self.scratch.sync_for_device(0, n);
        h.fence(Fence::DmaWrite);
        self.published = true;
        let r = request(self.device, self.scratch.bus_addr(), n, vmid);
        let response = invoke(s, h, &r).await;
        self.reclaim(h);
        response?.check()
    }

    /// After draining the engine, detach its secure bank and route the
    /// streams. Repeating an active purpose is a no-op. A definite service
    /// rejection restores the bank. For any other incomplete transition
    /// call [`Self::release`] before starting a new session.
    pub async fn enter(
        &mut self,
        h: &(impl Hal + ?Sized),
        s: &mut (impl Scm + ?Sized),
        bank: &mut (impl Bank + ?Sized),
        purpose: Purpose,
    ) -> Result<()> {
        if self.phase == Phase::Active(purpose) {
            return Ok(());
        }
        if self.phase != Phase::Attached
            || (self.device == Device::Rotator && purpose != Purpose::Camera)
        {
            return Err(Invalid::Transition.into());
        }
        self.phase = Phase::Detaching(purpose);
        bank.attach(h, false).await.map_err(bank_error)?;
        self.phase = Phase::Switching(purpose);
        match self.set_vm(h, s, purpose.vmid()).await {
            Ok(()) => {
                self.phase = Phase::Active(purpose);
                Ok(())
            }
            Err(e @ Error::Device(Fault::Service(_))) => {
                self.phase = Phase::Attaching(purpose);
                self.restore(h, bank).await?;
                Err(e)
            }
            Err(e) => Err(e),
        }
    }

    async fn restore(
        &mut self,
        h: &(impl Hal + ?Sized),
        bank: &mut (impl Bank + ?Sized),
    ) -> Result<()> {
        bank.attach(h, true).await.map_err(bank_error)?;
        self.phase = Phase::Attached;
        Ok(())
    }

    /// Quiesce DMA before calling. Complete or retry the return to
    /// CP_PIXEL. A failed or lost acknowledgment keeps the bank detached.
    /// If reattachment fails, retry only that step.
    pub async fn release(
        &mut self,
        h: &(impl Hal + ?Sized),
        s: &mut (impl Scm + ?Sized),
        bank: &mut (impl Bank + ?Sized),
    ) -> Result<()> {
        let purpose = match self.phase {
            Phase::Attached => return Ok(()),
            Phase::Detaching(p) | Phase::Attaching(p) => p,
            Phase::Switching(p) | Phase::Active(p) | Phase::Returning(p) => {
                self.phase = Phase::Returning(p);
                self.set_vm(h, s, CP_PIXEL).await?;
                p
            }
        };
        self.phase = Phase::Attaching(purpose);
        self.restore(h, bank).await
    }
}
