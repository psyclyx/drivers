//! Fixed groups of interconnect paths for one consumer.
//!
//! Linux `ufs_qcom_set_bus_vote` and `sdhci_msm_bus_set_vote` issue
//! related memory and CPU path requests. Bind all paths once and
//! schedule a single transition for the complete vector.
use crate::{Bandwidth, Controller, Edit, Invalid, Path, Request, Result, State, vote};
use clock::Provider;
use hw::{Diag, Mmio, Sleep};
use rpm::Rpm;

/// One permanent association in a group of paths.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Binding {
    /// Exclusive slot in the fabric's client table.
    pub client: usize,
    /// Route for this slot.
    pub path: Path,
    /// Exclude the slot from sleep votes.
    pub active_only: bool,
}
impl Binding {
    pub(crate) fn edit(self, bandwidth: Bandwidth) -> Edit {
        Edit {
            client: self.client,
            request: (bandwidth != Bandwidth::ZERO).then_some(Request {
                path: self.path,
                active_only: self.active_only,
                bandwidth,
            }),
        }
    }
}

/// A borrowed group of P routes in an N-client controller. Each vector
/// submitted through [`interconnect::Path`] has one vote per binding.
/// Zero withdraws that slot. The controller commits all slots together.
pub struct Ports<'a, M, S, C: ?Sized, const N: usize, const P: usize> {
    fabric: &'a mut Controller<M, S, N>,
    clocks: &'a mut C,
    bindings: [Binding; P],
    pending: Option<[Bandwidth; P]>,
}

impl<M: Mmio, S: Mmio, const N: usize> Controller<M, S, N> {
    /// Bind distinct, caller-owned slots in vector order. No requests
    /// are sent by binding or dropping the group.
    pub fn ports<'a, C: ?Sized, const P: usize>(
        &'a mut self,
        clocks: &'a mut C,
        bindings: [Binding; P],
    ) -> Result<Ports<'a, M, S, C, N, P>> {
        if P == 0 {
            return Err(Invalid::Client.into());
        }
        vote::check_clients(N, P, |i| bindings[i].client)?;
        Ok(Ports {
            fabric: self,
            clocks,
            bindings,
            pending: None,
        })
    }
}

impl<M: Mmio, S: Mmio, C: ?Sized, const N: usize, const P: usize> Ports<'_, M, S, C, N, P> {
    /// In-flight vector, retained across cancellation or a provider
    /// failure. Further requests require `restore` or `retry`.
    #[must_use]
    pub const fn pending(&self) -> Option<&[Bandwidth; P]> {
        self.pending.as_ref()
    }

    /// Last fully committed requests in binding order. The hardware can
    /// have partial updates while `pending` is present.
    #[must_use]
    pub fn committed(&self) -> [Option<Request>; P] {
        self.bindings
            .map(|binding| self.fabric.clients()[binding.client])
    }

    /// Access the clock provider for recovery before `restore` or `retry`.
    pub fn clocks(&mut self) -> &mut C {
        self.clocks
    }

    /// After recovering RPM and the clock provider, reestablish the
    /// committed client state. Only a successful restore abandons the
    /// uncommitted vector. Keep auxiliary QoS clocks live.
    pub async fn restore<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        C: Provider<B, Id = u16>,
    {
        self.fabric.restore(b, self.clocks, h).await?;
        self.pending = None;
        Ok(())
    }

    /// After recovering RPM and the clock provider, restore the committed
    /// client state and resubmit the pending vector. Cancellation or a
    /// transport fault retains it for another recovery attempt.
    pub async fn retry<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        C: Provider<B, Id = u16>,
    {
        let next = self.pending.ok_or(Invalid::State)?;
        self.fabric.restore(b, self.clocks, h).await?;
        self.drive(b, h, next).await
    }

    async fn drive<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        next: [Bandwidth; P],
    ) -> Result<()>
    where
        C: Provider<B, Id = u16>,
    {
        let edits: [Edit; P] = core::array::from_fn(|i| self.bindings[i].edit(next[i]));
        self.pending = Some(next);
        let result = self.fabric.apply(b, self.clocks, h, &edits).await;
        // Validation failures never leave Running. A transport error or
        // cancellation leaves Failed or Changing until explicit replay.
        if self.fabric.state() == State::Running {
            self.pending = None;
        }
        result
    }
}

impl<
    M: Mmio,
    S: Mmio,
    B: Rpm + ?Sized,
    C: Provider<B, Id = u16> + ?Sized,
    const N: usize,
    const P: usize,
> interconnect::Path<B, [Bandwidth; P]> for Ports<'_, M, S, C, N, P>
{
    type Error = crate::Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        next: [Bandwidth; P],
    ) -> Result<()> {
        if self.pending.is_some() || self.fabric.state() != State::Running {
            return Err(Invalid::State.into());
        }
        self.drive(b, h, next).await
    }
}
