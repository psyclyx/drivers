//! APF control over the serialized WLC session.
//!
//! linux: `dhd_linux.c` dhd_dev_apf_add_filter, _dhd_apf_config_filter,
//! dhd_dev_apf_read_filter_data and dhd_dev_apf_delete_filter.
//!
//! Keep one [`Filter`] per station interface. The host chooses the
//! image and coordinates global packet-filter mode with other users.
//! After cancellation or timeout, call [`Session::finish_filter`] on
//! the same control buffers before submitting another request.
use super::{Completion, Session};
use crate::{
    Invalid, Result,
    wire::wl::{
        Request,
        apf::{ID, Limits, Memory, Program},
        capabilities,
    },
};
use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep};

/// Last acknowledged state of this interface's APF slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// The slot has no program owned by this client.
    Empty,
    /// The last download has no confirmed final record.
    Partial,
    /// Programming complete and filtering off.
    Installed,
    /// The enable changed, and `pkt_filter_mode` is still due.
    Mode(bool),
    /// Filtering is enabled in forward-on-match mode.
    Enabled,
}

#[derive(Clone, Copy)]
enum Action {
    Set(Phase),
    Read,
}

/// Per-interface slot and pending transaction. Discard after DMA
/// isolation and rediscover after each firmware restart. Do not issue
/// raw packet-filter operations while using this handle.
#[must_use]
pub struct Filter {
    owner: (u64, u8),
    limits: Limits,
    phase: Phase,
    pending: Option<(u16, Action)>,
}
impl Filter {
    /// Limits from the current firmware.
    pub const fn limits(&self) -> Limits {
        self.limits
    }
    /// Last acknowledged phase.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// A request is still waiting for its response.
    pub const fn pending(&self) -> bool {
        self.pending.is_some()
    }
}

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, H: Barrier + Diag + Sleep + ?Sized, N: FnMut(Completion)>
    Session<'_, '_, M, B, D, H, N>
{
    /// Discover APF on a fresh station interface. Returns `None`
    /// without querying APF iovars if the `cap` list lacks the word.
    /// Supply scratch for the NUL-terminated capability list. If
    /// interrupted, drain [`Self::finish`] using the same scratch.
    pub async fn packet_filter(&mut self, scratch: &mut [u8]) -> Result<Option<Filter>> {
        if self.bss != 0 || scratch.len() < 4 {
            return Err(Invalid::Command.into());
        }
        let n = self.command(Request::get("cap", &[]), scratch).await?;
        if !capabilities(&scratch[..n])?.any(|word| word == b"apf") {
            return Ok(None);
        }
        let version = self.get_u32("apf_ver").await?;
        let size = self.get_u32("apf_size_limit").await?;
        Ok(Some(Filter {
            owner: (self.radio.ctrl.epoch, self.interface),
            limits: Limits::new(version, size)?,
            phase: Phase::Empty,
            pending: None,
        }))
    }
    fn filter_owner(&self, filter: &Filter, pending: bool) -> Result<()> {
        if self.bss != 0 || filter.owner != (self.radio.ctrl.epoch, self.interface) {
            return Err(Invalid::State.into());
        }
        if filter.pending() != pending {
            return Err(if pending {
                Invalid::State
            } else {
                Invalid::Busy
            }
            .into());
        }
        Ok(())
    }
    fn start_filter(
        &mut self,
        filter: &mut Filter,
        request: Request<'_>,
        action: Action,
    ) -> Result<()> {
        let capacity = match action {
            Action::Set(_) => 0,
            Action::Read => filter.limits.response(),
        };
        let id = self.begin(request, capacity)?;
        filter.pending = Some((id, action));
        Ok(())
    }
    /// Resume a pending transfer. Supply [`Limits::response`] bytes
    /// for a memory read and an empty slice for setters. If the phase
    /// remains [`Phase::Partial`], restart [`Self::load_filter`] from
    /// the beginning. Complete [`Phase::Mode`] with [`Self::filtering`].
    pub async fn finish_filter<'a>(
        &mut self,
        filter: &mut Filter,
        out: &'a mut [u8],
    ) -> Result<Option<Memory<'a>>> {
        self.filter_owner(filter, true)?;
        let (id, action) = filter.pending.ok_or(Invalid::State)?;
        if self.control.pending.is_none_or(|p| p.transaction != id) {
            return Err(Invalid::State.into());
        }
        let result = self.finish(out).await;
        if !self.control.pending() {
            filter.pending = None;
        }
        let n = result?;
        match action {
            Action::Set(phase) => {
                filter.phase = phase;
                Ok(None)
            }
            Action::Read => Memory::parse(filter.limits, &out[..n]).map(Some),
        }
    }
    async fn write_filter(
        &mut self,
        filter: &mut Filter,
        request: Request<'_>,
        phase: Phase,
    ) -> Result<()> {
        self.start_filter(filter, request, Action::Set(phase))?;
        self.finish_filter(filter, &mut []).await.map(|_| ())
    }
    /// Install or replace a disabled APF program in bounded chunks.
    /// The caller validates its contents against [`Limits::version`].
    /// Reserve [`crate::wire::wl::Blob::SCRATCH`] bytes for a maximum-sized chunk.
    pub async fn load_filter(
        &mut self,
        filter: &mut Filter,
        program: &[u8],
        scratch: &mut [u8],
    ) -> Result<()> {
        self.filter_owner(filter, false)?;
        if !matches!(
            filter.phase,
            Phase::Empty | Phase::Partial | Phase::Installed
        ) {
            return Err(Invalid::State.into());
        }
        let image = Program::new(filter.limits, program)?;
        for i in 0..image.chunks() {
            let n = image.chunk(i, scratch)?;
            let phase = if i + 1 == image.chunks() {
                Phase::Installed
            } else {
                Phase::Partial
            };
            self.write_filter(filter, Request::set("apf_pkt_dload", &scratch[..n]), phase)
                .await?;
        }
        Ok(())
    }
    /// Arm before suspend or disarm before reading counters, replacing
    /// the image or deleting the filter. This sets `pkt_filter_mode` to
    /// forward on match. Serialize with other packet-filter owners.
    pub async fn filtering(&mut self, filter: &mut Filter, on: bool) -> Result<()> {
        self.filter_owner(filter, false)?;
        let goal = if on { Phase::Enabled } else { Phase::Installed };
        if filter.phase == goal {
            return Ok(());
        }
        if matches!(filter.phase, Phase::Empty | Phase::Partial) {
            return Err(Invalid::State.into());
        }
        if filter.phase != Phase::Mode(on) {
            let mut bytes = [0; 8];
            bytes[..4].copy_from_slice(&ID.to_le_bytes());
            bytes[4] = u8::from(on);
            self.write_filter(
                filter,
                Request::set("pkt_filter_enable", &bytes),
                Phase::Mode(on),
            )
            .await?;
        }
        self.write_filter(
            filter,
            Request::set("pkt_filter_mode", &1u32.to_le_bytes()),
            goal,
        )
        .await
    }
    /// Capture a stable snapshot of the disabled filter. Re-enable
    /// explicitly after the read if the host is still suspended.
    pub async fn filter_memory<'a>(
        &mut self,
        filter: &mut Filter,
        out: &'a mut [u8],
    ) -> Result<Memory<'a>> {
        self.filter_owner(filter, false)?;
        if filter.phase != Phase::Installed {
            return Err(Invalid::State.into());
        }
        if out.len() < filter.limits.response() {
            return Err(Invalid::Command.into());
        }
        self.start_filter(
            filter,
            Request::get("apf_buf_get", &ID.to_le_bytes()),
            Action::Read,
        )?;
        self.finish_filter(filter, out)
            .await?
            .ok_or(Invalid::State.into())
    }
    /// Remove the disabled program. Wait for acknowledgement before
    /// reusing the slot or uninstalling the interface.
    pub async fn delete_filter(&mut self, filter: &mut Filter) -> Result<()> {
        self.filter_owner(filter, false)?;
        match filter.phase {
            Phase::Empty => Ok(()),
            Phase::Partial | Phase::Installed => {
                self.write_filter(
                    filter,
                    Request::set("pkt_filter_delete", &ID.to_le_bytes()),
                    Phase::Empty,
                )
                .await
            }
            _ => Err(Invalid::State.into()),
        }
    }
}
