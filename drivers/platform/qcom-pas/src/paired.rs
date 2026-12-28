//! Processors whose device tree is an image of its own.
//!
//! It is authenticated first and torn down last, under the votes of the
//! main image. linux: adsp_load, adsp_start, adsp_stop
use crate::{
    Controller, Error, Fault, Outcome, Ports, Power, Result, Sideband, Signals, State, Stop, Vote,
    error::STATE,
};
use hw::{DmaBuffer, Hal};
use mdt::Plan;
use scm::Scm;

/// The device tree image has no resources. It starts under the votes of
/// the main image.
struct Unpowered;
impl Power for Unpowered {
    type Error = hw::Kind;
    fn vote<H: Hal + ?Sized>(
        &mut self,
        _: &H,
        _: Vote,
        _: bool,
    ) -> impl Future<Output = core::result::Result<(), hw::Kind>> {
        core::future::ready(Ok(()))
    }
}

/// A processor and its device tree image.
#[must_use]
pub struct Paired<'a, D> {
    main: Controller<'a, D>,
    tree: Controller<'a, D>,
}

impl<'a, D: DmaBuffer> Paired<'a, D> {
    /// Combine two controllers without I/O. Neither may have been started.
    pub fn new(main: Controller<'a, D>, tree: Controller<'a, D>) -> Result<Self> {
        if main.state() != State::Attached || tree.state() != State::Attached {
            return Err(STATE);
        }
        Ok(Self { main, tree })
    }
    /// The main image, for its state, signals and relocation record.
    pub const fn main(&mut self) -> &mut Controller<'a, D> {
        &mut self.main
    }
    /// The device tree image, for its state and an uncertain request.
    pub const fn tree(&mut self) -> &mut Controller<'a, D> {
        &mut self.tree
    }
    /// Separate the controllers again, to recover the memory of each.
    /// They refuse that until the processor has stopped.
    pub fn into_parts(self) -> (Controller<'a, D>, Controller<'a, D>) {
        (self.main, self.tree)
    }
    /// Start the device tree image, then the main image. A known failure
    /// tears both down. See [`Controller::boot`].
    pub async fn boot<S: Scm + ?Sized, P: Power + ?Sized, L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
        tree: Plan<'_, '_>,
        main: Plan<'_, '_>,
    ) -> Result<()> {
        if !self.main.idle() || !self.tree.idle() {
            return Err(STATE);
        }
        self.main.check(main)?;
        self.tree.check(tree)?;
        let r = match self.start_tree(ports, h, tree).await {
            Ok(()) => self.main.attempt(ports, h, main).await,
            r => r,
        };
        let Err(e) = r else { return Ok(()) };
        if self.main.uncertain().is_some() || self.tree.uncertain().is_some() {
            return Err(e);
        }
        match self.release(ports, h).await {
            Ok(()) => Err(e),
            Err(Error::Gone) => Err(Error::Gone),
            Err(cleanup) => Err(Error::Device(Fault::Cleanup(cleanup.kind()))),
        }
    }
    async fn start_tree<S: Scm + ?Sized, P: Power + ?Sized, L: ?Sized, H: Hal + ?Sized>(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
        plan: Plan<'_, '_>,
    ) -> Result<()> {
        for v in [Vote::Proxy, Vote::Secure] {
            self.main.vote(ports.power, h, v, true).await?;
        }
        let mut ports = Ports {
            secure: &mut *ports.secure,
            power: &mut Unpowered,
            sideband: &mut Signals::default(),
        };
        self.tree.boot(&mut ports, h, plan).await
    }
    /// The votes go last, so that they cover both requests.
    async fn release<S: Scm + ?Sized, P: Power + ?Sized, L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
    ) -> Result<()> {
        let r = self.unload(ports, h).await;
        if let Err(e) = r {
            self.main.fail(h, e);
        }
        r
    }
    async fn unload<S: Scm + ?Sized, P: Power + ?Sized, L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
    ) -> Result<()> {
        self.main.quiesce(ports, h).await?;
        if !self.tree.idle() {
            for v in [Vote::Proxy, Vote::Secure] {
                self.main.vote(ports.power, h, v, true).await?;
            }
            let mut ports = Ports {
                secure: &mut *ports.secure,
                power: &mut Unpowered,
                sideband: &mut Signals::default(),
            };
            self.tree.shutdown(&mut ports, h, Stop::Immediate).await?;
        }
        self.main.settle(ports.power, h).await
    }
    /// Take over a processor the bootloader started with both images. See
    /// [`Controller::attach`].
    pub async fn attach<S: ?Sized, P: ?Sized, L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
    ) -> Result<()> {
        if !self.main.idle() || !self.tree.idle() {
            return Err(STATE);
        }
        self.tree.adopt(h)?;
        self.main.attach(ports, h).await
    }
    /// Service interrupts. See [`Controller::poll`].
    pub async fn poll<S: ?Sized, P: Power + ?Sized, L: Sideband + ?Sized, H: Hal + ?Sized>(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
    ) -> Result<Signals> {
        self.main.poll(ports, h).await
    }
    /// Stop the main image, then the device tree image. Also ends a boot
    /// that was cancelled. See [`Controller::shutdown`].
    pub async fn shutdown<
        S: Scm + ?Sized,
        P: Power + ?Sized,
        L: Sideband + ?Sized,
        H: Hal + ?Sized,
    >(
        &mut self,
        ports: &mut Ports<'_, S, P, L>,
        h: &H,
        mode: Stop,
    ) -> Result<Outcome> {
        if self.main.uncertain().is_some() || self.tree.uncertain().is_some() {
            return Err(Error::Invalid(crate::Invalid::Uncertain));
        }
        let voted = [Vote::Proxy, Vote::Active, Vote::Secure]
            .iter()
            .any(|v| self.main.voted(*v));
        if self.main.idle() && self.tree.idle() && !voted {
            return Ok(Outcome::Stopped);
        }
        let outcome = self.main.halt(ports.sideband, h, mode).await;
        self.release(ports, h).await?;
        outcome
    }
}
