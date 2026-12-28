//! QSEE application ring registration and protected log export.
//! linux: tzdbg_register_qsee_log_buf and _disp_encrpted_log_stats.
//! Obtain any required QTEE shared mapping from the host before use.
use crate::{
    Error, Fault, Features, Invalid, Result, Ring, Unsupported,
    error::service,
    features::{EXPORT, REGISTER},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, lifecycle::enter};
use scm::{Arg, Request, Scm, invoke};

/// Protected log to export. Hypervisor reports use a separate mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    /// TrustZone diagnostic.
    Monitor,
    /// QSEE application diagnostic.
    Applications,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Ownership {
    /// Application or export area available.
    Free,
    /// Firmware continuation status unknown.
    Pending,
    /// Application buffer published until firmware reset.
    Registered,
    /// Opaque export complete.
    Ready,
}
hw::staged! {
    Ownership {
        Free => Attached,
        Pending => Handoff,
        Registered => Running,
        Ready => Configured,
    }
}

/// The published envelope has a 14-byte fixed header and a 284-byte
/// opaque metadata block before the encrypted bytes.
pub const ENVELOPE: usize = 298;

/// Firmware-visible coherent allocation. Hold a bridge lease for the
/// entire publication. This SCM interface has no unregister request.
/// Reclaim a registered area only after a confirmed firmware reset.
pub struct Shared<D> {
    buf: D,
    state: Ownership,
    features: Features,
}

impl<D: DmaBuffer> Shared<D> {
    /// Attach a page-aligned, physically contiguous allocation. The host
    /// retains ownership of any upstream QTEE bridge registration.
    pub fn new(buf: D, features: Features) -> core::result::Result<Self, (Error, D)> {
        let base = buf.bus_addr();
        if !base.is_aligned(4096) || base.0.checked_add(buf.len() as u64).is_none() {
            return Err((Invalid::Alignment.into(), buf));
        }
        if buf.is_empty() || !buf.len().is_multiple_of(4096) || buf.len() > u32::MAX as usize {
            return Err((Invalid::Size.into(), buf));
        }
        Ok(Self {
            buf,
            state: Ownership::Free,
            features,
        })
    }
    /// Current DMA ownership.
    pub const fn state(&self) -> Ownership {
        self.state
    }
    /// Recover the allocation while no firmware accesses remain.
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if matches!(self.state, Ownership::Free | Ownership::Ready) {
            Ok(self.buf)
        } else {
            Err(self)
        }
    }
    /// Confirm that a trusted OS reset retired every publication and
    /// pending SCM operation. Must precede freeing a registered buffer.
    pub fn after_reset(&mut self, h: &(impl Barrier + Diag + ?Sized)) {
        h.fence(Fence::DmaRead);
        self.buf.sync_for_cpu(0, self.buf.len());
        enter(h, &mut self.state, Ownership::Free);
    }
    async fn submit(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        req: Request,
        next: Ownership,
    ) -> Result<()> {
        if !matches!(self.state, Ownership::Free | Ownership::Ready) {
            return Err(Invalid::State.into());
        }
        self.buf.zero(0, self.buf.len());
        self.buf.sync_for_device(0, self.buf.len());
        h.fence(Fence::DmaWrite);
        enter(h, &mut self.state, Ownership::Pending);
        let reply = invoke(s, h, &req).await.map_err(service)?;
        h.fence(Fence::DmaRead);
        if let Err(e) = reply.check() {
            self.buf.sync_for_cpu(0, self.buf.len());
            enter(h, &mut self.state, Ownership::Free);
            return Err(service(e));
        }
        enter(h, &mut self.state, next);
        Ok(())
    }
    /// Publish an application ring. On protected systems it can only be
    /// consumed through a separate encrypted export.
    pub async fn register(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        if self.buf.len() != self.features.application_bytes()
            && (!self.features.wide() || self.buf.len() < self.features.application_bytes())
        {
            return Err(Invalid::Size.into());
        }
        let req = Request::new(
            REGISTER,
            [
                Arg::ReadWrite(self.buf.bus_addr()),
                Arg::Value(self.buf.len() as u64),
            ],
        );
        self.submit(s, h, req, Ownership::Registered).await
    }

    /// Copy the public application ring, checking the producer before
    /// and after the copy. The scratch buffer must include the cursor.
    pub fn applications<'a>(
        &self,
        h: &(impl Barrier + ?Sized),
        scratch: &'a mut [u8],
    ) -> Result<Ring<'a>> {
        if self.features.sealed {
            return Err(Unsupported::Sealed.into());
        }
        if self.state != Ownership::Registered {
            return Err(Invalid::State.into());
        }
        let img = scratch.get_mut(..self.buf.len()).ok_or(Invalid::Size)?;
        let width = self.features.width();
        let n = width.bytes();
        self.buf.sync_for_cpu(0, n);
        self.buf.read_bytes(0, &mut img[..n]);
        h.fence(Fence::DmaRead);
        self.buf.sync_for_cpu(n, img.len() - n);
        self.buf.read_bytes(n, &mut img[n..]);
        h.fence(Fence::DmaRead);
        self.buf.sync_for_cpu(0, n);
        let mut second = [0; 8];
        self.buf.read_bytes(0, &mut second[..n]);
        if second[..n] != img[..n] {
            return Err(Fault::Changed.into());
        }
        Ring::new(width, width.position(img)?, &img[n..])
    }

    /// Ask firmware for an encrypted envelope. No plaintext fallback.
    /// A completed envelope remains readable until the next request.
    pub async fn export(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        target: Target,
    ) -> Result<usize> {
        self.request(s, h, target, false).await
    }
    /// Ask for everything that the firmware still has, not only for what
    /// is new since the last export.
    pub async fn export_all(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        target: Target,
    ) -> Result<usize> {
        if !self.features.selective() {
            return Err(Unsupported::Extent.into());
        }
        self.request(s, h, target, true).await
    }
    async fn request(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        target: Target,
        all: bool,
    ) -> Result<usize> {
        if !self.features.sealed {
            return Err(Unsupported::Plain.into());
        }
        if target == Target::Applications
            && self.buf.len() < self.features.application_bytes() + 4096
        {
            return Err(Invalid::Size.into());
        }
        let id = match target {
            Target::Monitor => 0,
            Target::Applications => 1,
        };
        let to = Arg::ReadWrite(self.buf.bus_addr());
        let len = Arg::Value(self.buf.len() as u64);
        let req = if self.features.selective() {
            let args = [to, len, Arg::Value(id), Arg::Value(u64::from(all))];
            Request::new(EXPORT, args)
        } else {
            Request::new(EXPORT, [to, len, Arg::Value(id)])
        };
        self.submit(s, h, req, Ownership::Ready).await?;
        self.buf.sync_for_cpu(0, self.buf.len());
        self.envelope_size()
    }
    fn envelope_size(&self) -> Result<usize> {
        if self.state != Ownership::Ready {
            return Err(Invalid::State.into());
        }
        let len = self.buf.read_u32_le(8) as usize;
        if len > self.buf.len() - ENVELOPE || matches!(self.buf.read_u32_le(0), 0 | u32::MAX) {
            return Err(Fault::Layout.into());
        }
        Ok(ENVELOPE + len)
    }
    /// Copy the complete opaque envelope for the authorized consumer.
    pub fn envelope(&self, out: &mut [u8]) -> Result<usize> {
        let len = self.envelope_size()?;
        self.buf
            .read_bytes(0, out.get_mut(..len).ok_or(Invalid::Size)?);
        Ok(len)
    }
}
