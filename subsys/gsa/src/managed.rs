//! Authentication and hardware-manager ownership for one processor.
//!
//! Use one instance, one exclusive manager connection and the serialized
//! loader throughout the reservation. Stage bytes only after `reserve`,
//! authenticate each file in processor order, then `verify` before start.
//! Keep mappings pinned until `release` succeeds. The caller serializes
//! reservations across clients. GSA's Get is a query, not a lock.
//!
//! Interrupted transactions remain pending. Stop submitting operations,
//! keep power and memory live and call `reconcile` before cleanup. A
//! failed manager transport requires a fresh connection to the same
//! processor. Neither Get nor a successful authentication proves that a
//! processor has stopped using external queues. Follow the processor's
//! quiescence protocol before shutdown.
use crate::{
    Command, Fault, HEADER, Image, Invalid, Loader, Manager, Phase, Reply, Request, Result, Status,
    error::transport,
};
use hw::{Diag, Hal, Sleep};

/// Last confirmed ownership. A pending command can change it remotely.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ownership {
    /// No reservation. The remote service may belong to another client.
    Free,
    /// An idle processor and a local reservation. Staging is permitted.
    Reserved,
    /// At least one successful load or partial multi-image authentication.
    Staged,
    /// The manager confirmed that the images are complete.
    Loaded,
    /// The processor can access its mappings and queues.
    Running,
    /// The processor retains its authenticated state.
    Suspended,
}
impl Ownership {
    fn observed(status: Status) -> Self {
        match status {
            Status::Inactive => Self::Reserved,
            Status::Loading => Self::Staged,
            Status::Loaded => Self::Loaded,
            Status::Running => Self::Running,
            Status::Suspended => Self::Suspended,
        }
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Pending {
    Load,
    Manager(Request),
}

/// Exclusive per-processor reservation and interrupted-operation record.
pub struct Managed {
    image: Image,
    ownership: Ownership,
    pending: Option<Pending>,
}
impl Managed {
    /// No hardware access. The caller serializes competing users.
    pub const fn new(image: Image) -> Self {
        Self {
            image,
            ownership: Ownership::Free,
            pending: None,
        }
    }
    /// Target service.
    pub const fn image(&self) -> Image {
        self.image
    }
    /// Last confirmed state. Check `pending` before using it.
    pub const fn ownership(&self) -> Ownership {
        self.ownership
    }
    /// A dropped or failed operation requires reconciliation.
    pub const fn pending(&self) -> bool {
        self.pending.is_some()
    }
    /// Both firmware and channel ownership are clear.
    pub const fn free(&self) -> bool {
        matches!(self.ownership, Ownership::Free) && !self.pending()
    }

    fn ready(&self, manager: &impl Manager) -> Result<()> {
        if self.pending()
            || manager.image() != self.image
            || manager.phase() != Phase::Ready
            || manager.pending().is_some()
        {
            return Err(Invalid::State.into());
        }
        Ok(())
    }

    async fn state<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        manager: &mut impl Manager,
        command: Command,
        expected: Status,
    ) -> Result<()> {
        self.ready(manager)?;
        self.pending = Some(Pending::Manager(Request::State(command)));
        let status = manager.command(h, command).await?;
        if status != expected {
            if self.ownership == Ownership::Free {
                self.pending = None;
            }
            return Err(Fault::Reply.into());
        }
        self.ownership = Ownership::observed(status);
        self.pending = None;
        Ok(())
    }
    /// Verify that no other service owns this processor. A non-idle reply
    /// never transfers authority to stop or unload the other client.
    pub async fn reserve<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        manager: &mut impl Manager,
    ) -> Result<()> {
        if !self.free() {
            return Err(Invalid::State.into());
        }
        self.state(h, manager, Command::Get, Status::Inactive).await
    }

    /// Authenticate a staged body. One processor can require several
    /// files, all kept pinned through the final unload.
    pub async fn load<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        loader: &mut impl Loader,
        header: &[u8; HEADER],
        body: u64,
    ) -> Result<()> {
        if self.pending()
            || loader.loading(self.image)
            || !(self.ownership == Ownership::Reserved
                || self.image == Image::Dsp && self.ownership == Ownership::Staged)
        {
            return Err(Invalid::State.into());
        }
        self.pending = Some(Pending::Load);
        loader
            .load(h, self.image, header, body)
            .await
            .map_err(transport)?;
        self.ownership = Ownership::Staged;
        self.pending = None;
        Ok(())
    }
    /// Require full authentication before programming a start.
    pub async fn verify<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        manager: &mut impl Manager,
    ) -> Result<()> {
        if self.ownership != Ownership::Staged {
            return Err(Invalid::State.into());
        }
        self.state(h, manager, Command::Get, Status::Loaded).await
    }
    /// Start the processor after all queue and memory setup.
    pub async fn start<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        manager: &mut impl Manager,
    ) -> Result<()> {
        if self.ownership != Ownership::Loaded {
            return Err(Invalid::State.into());
        }
        self.state(h, manager, Command::Start, Status::Running)
            .await
    }
    /// Suspend a running DSP or TPU.
    pub async fn suspend<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        manager: &mut impl Manager,
    ) -> Result<()> {
        if self.ownership != Ownership::Running || self.image == Image::Aoc {
            return Err(Invalid::State.into());
        }
        self.state(h, manager, Command::Suspend, Status::Suspended)
            .await
    }
    /// Resume a suspended DSP or TPU.
    pub async fn resume<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        manager: &mut impl Manager,
    ) -> Result<()> {
        if self.ownership != Ownership::Suspended {
            return Err(Invalid::State.into());
        }
        self.state(h, manager, Command::Resume, Status::Running)
            .await
    }
    /// Shut down a running or suspended processor after quiescence.
    pub async fn shutdown<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        manager: &mut impl Manager,
    ) -> Result<()> {
        if !matches!(self.ownership, Ownership::Running | Ownership::Suspended) {
            return Err(Invalid::State.into());
        }
        self.state(h, manager, Command::Shutdown, Status::Loaded)
            .await
    }
    /// Unload staged or stopped images and surrender this reservation.
    pub async fn release<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        manager: &mut impl Manager,
    ) -> Result<()> {
        self.ready(manager)?;
        match self.ownership {
            Ownership::Free | Ownership::Reserved => (),
            Ownership::Staged | Ownership::Loaded => {
                self.pending = Some(Pending::Manager(Request::Unload));
                manager.unload(h).await?;
            }
            _ => return Err(Invalid::State.into()),
        }
        self.pending = None;
        self.ownership = Ownership::Free;
        Ok(())
    }
    /// Finish the exact outstanding operation if still in flight, then
    /// query the processor after any ambiguous result. Calling this
    /// while idle does nothing. A late reservation reply merely drains
    /// the query. Only the original `reserve` call can acquire ownership.
    pub async fn reconcile<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        loader: &mut impl Loader,
        manager: &mut impl Manager,
    ) -> Result<()> {
        let Some(op) = self.pending else {
            return Ok(());
        };
        if manager.image() != self.image || manager.phase() == Phase::Failed {
            return Err(Invalid::State.into());
        }
        match (op, manager.pending()) {
            (Pending::Load, None) if loader.loading(self.image) => {
                loader.finish_load(h, self.image).await.map_err(transport)?;
            }
            (Pending::Manager(request), Some(queued)) if request == queued => {
                let reply = manager.finish(h).await?;
                if self.ownership != Ownership::Free {
                    self.ownership = match (request, reply) {
                        (Request::State(_), Reply::State(s)) => Ownership::observed(s),
                        (Request::Unload, Reply::Unloaded) => Ownership::Free,
                        _ => return Err(Fault::Reply.into()),
                    };
                }
                self.pending = None;
                return Ok(());
            }
            (_, None) => (),
            _ => return Err(Invalid::State.into()),
        }
        if self.ownership != Ownership::Free {
            self.pending = Some(Pending::Manager(Request::State(Command::Get)));
            self.ownership = Ownership::observed(manager.command(h, Command::Get).await?);
        }
        self.pending = None;
        Ok(())
    }
}
