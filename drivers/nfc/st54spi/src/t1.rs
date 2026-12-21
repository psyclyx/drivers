//! ST secure element T=1 link.
//!
//! AOSP: hardware/st/secure_element2, esehal/src/libse-gto.c,
//! iso7816_t1.c and transport.c. The host selects an authorized card,
//! owns SPI and supplies one reusable [`Buffer`]. No production APDU
//! bytes should be logged. Clear command, response and staging buffers
//! in the caller's storage after use.
//!
//! [`Card`] owns the raw endpoint. [`Card::link`] temporarily lends the
//! transport and control resources. Use [`Card::shared`] instead for all
//! operations on a shared package. Claim power in the package first.
//! After interruption, idle the transport and use [`Link::recover`].
//! Resolve application-side completion before sending another APDU.
use crate::{Controller, Fault, Invalid, Result, pins::Connection};
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms};
use iso7816::{
    Command, Response,
    t1::{Address, Checksum, MAX_BLOCK},
};
use nfc::{Endpoint::Element, Package};
use spi::Spi;
mod bus;
mod flow;
use bus::Bus;
/// One complete bidirectional block. Only one direction uses it at once.
pub type Buffer = [u8; MAX_BLOCK];

/// Limits on repeated blocks and extensions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Attempts without progress, including the original attempt.
    pub attempts: u8,
    /// Maximum waiting-time extensions between accepted information blocks.
    pub extensions: u16,
    /// Largest permitted multiplier for one block wait.
    pub multiplier: u8,
}
impl Retries {
    /// AOSP MAX_RETRIES, MAX_WTX_ROUNDS, WTX_MAX_VALUE.
    pub const AOSP: Self = Self {
        attempts: 3,
        extensions: 200,
        multiplier: 1,
    };
}
/// T=1 link parameters, independent of the physical bus.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Node address used in outgoing blocks.
    pub address: Address,
    /// Negotiated checksum algorithm on this link.
    pub checksum: Checksum,
    /// Initial card information field size before receiving the ATR.
    pub ifsc: u8,
    /// Desired host information field size.
    pub ifsd: u8,
    /// Block waiting time and NAD polling interval.
    pub block: Bound,
    /// Retry and extension limits.
    pub retries: Retries,
}
impl Config {
    /// AOSP GTO transport defaults. The card can negotiate a smaller
    /// outgoing block size through the ATR or an IFS request.
    pub const GTO: Self = Self {
        address: Address::GTO,
        checksum: Checksum::Lrc,
        ifsc: 32,
        ifsd: 254,
        block: Bound::new(ms(300), ms(2)),
        retries: Retries::AOSP,
    };
    fn valid(self) -> bool {
        self.address.bits() != 0
            && (1..=254).contains(&self.ifsc)
            && (1..=254).contains(&self.ifsd)
            && !self.block.poll.is_zero()
            && self.block.poll <= self.block.limit
            && self.retries.attempts != 0
            && self.retries.multiplier != 0
    }
}
/// Protocol lifecycle. Inspect the separate physical [`crate::State`]
/// through [`Card::transport`] after a failed operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// New client, no access yet.
    Attached,
    /// Initializing hardware or re-establishing sequence numbers.
    Starting,
    /// Ready for an APDU.
    Ready,
    /// A command may have reached the peer.
    Exchanging,
    /// Recover before further transfers.
    Failed,
    /// Closing, including a pending pin release.
    Stopping,
    /// No direct host claim.
    Stopped,
}
hw::staged! {
    State{Attached=>Attached,Starting=>Handoff,Ready=>Running,Exchanging=>Running,Failed=>Failed,Stopping=>Configured,Stopped=>Stopped,}
}
/// Counts of confirmed information bytes. A zero command count after a
/// fault does not establish that the card never processed the command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Progress {
    /// Command bytes acknowledged by the card.
    pub sent: usize,
    /// Received response bytes, including any data drained past capacity.
    pub received: usize,
}
impl Progress {
    const EMPTY: Self = Self {
        sent: 0,
        received: 0,
    };
}
struct Session {
    cfg: Config,
    state: State,
    shared: Option<bool>,
    progress: Progress,
    tx: bool,
    rx: bool,
    ifsc: u8,
    answer: [u8; iso7816::atr::MAX_BODY],
    length: u8,
}
/// One secure element. No caller APDU bytes are retained.
pub struct Card {
    raw: Controller,
    session: Session,
}
impl Card {
    /// Create the physical endpoint and T=1 client without I/O.
    pub fn new(physical: crate::Config, cfg: Config) -> Result<Self> {
        if !cfg.valid() || physical.limit < MAX_BLOCK {
            return Err(Invalid::Client.into());
        }
        Ok(Self {
            raw: Controller::new(physical)?,
            session: Session {
                cfg,
                state: State::Attached,
                shared: None,
                progress: Progress::EMPTY,
                tx: false,
                rx: false,
                ifsc: cfg.ifsc,
                answer: [0; iso7816::atr::MAX_BODY],
                length: 0,
            },
        })
    }
    /// Current protocol lifecycle.
    pub const fn state(&self) -> State {
        self.session.state
    }
    /// Physical endpoint, including a possible interrupted SPI message.
    pub const fn transport(&self) -> crate::State {
        self.raw.state()
    }
    /// Current card limit.
    pub const fn ifsc(&self) -> u8 {
        self.session.ifsc
    }
    /// Most recent successful reset answer from T0, omitting TS.
    /// A handoff has no answer until a fresh reset.
    pub fn atr(&self) -> Option<&[u8]> {
        let n = usize::from(self.session.length);
        (n != 0).then_some(&self.session.answer[..n])
    }
    /// Confirmed progress in the current or last APDU.
    pub const fn progress(&self) -> Progress {
        self.session.progress
    }
    /// Bind a dedicated package. Reuse the same SPI client and pins.
    pub fn link<'a, S: ?Sized, P>(
        &'a mut self,
        spi: &'a mut S,
        pins: &'a mut P,
        scratch: &'a mut Buffer,
    ) -> Link<'a, S, P> {
        let cfg = self.session.cfg;
        Link {
            session: &mut self.session,
            bus: Bus {
                controller: &mut self.raw,
                spi,
                pins,
                scratch,
                cfg,
            },
            package: None,
        }
    }
    /// Bind a shared package to an existing direct element claim.
    pub fn shared<'a, S: ?Sized, P>(
        &'a mut self,
        spi: &'a mut S,
        pins: &'a mut P,
        scratch: &'a mut Buffer,
        package: &'a mut Package,
    ) -> Link<'a, S, P> {
        let mut link = self.link(spi, pins, scratch);
        link.package = Some(package);
        link
    }
}
/// Short-lived worker binding. The card retains protocol progress.
pub struct Link<'a, S: ?Sized, P> {
    session: &'a mut Session,
    bus: Bus<'a, S, P>,
    package: Option<&'a mut Package>,
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Open {
    Cold,
    Warm,
    Handoff,
    Recover,
    Resync,
}
impl<S: Spi + ?Sized, P: Connection<S>> Link<'_, S, P> {
    fn owner(&self) -> Result<()> {
        if self
            .session
            .shared
            .is_some_and(|v| v != self.package.is_some())
        {
            return Err(Invalid::State.into());
        }
        if let Some(package) = self.package.as_deref() {
            package.check(Element).map_err(Invalid::Package)?;
        }
        Ok(())
    }
    /// Initialize physical pins, request GTO reset, parse the ATR and
    /// negotiate the local maximum response block.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.open(h, Open::Cold).await
    }
    /// A prepared chip can be opened with no physical or software
    /// reset. The existing card limit must be known in advance.
    pub async fn handoff<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.open(h, Open::Handoff).await
    }
    /// Request GTO warm reset and renegotiate the link. The physical
    /// master and endpoint must still be idle. An interrupted physical
    /// transfer requires [`Self::recover`] instead.
    pub async fn warm_reset<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.open(h, Open::Warm).await
    }
    /// Resynchronize an idle peer without resetting its applications.
    pub async fn resync<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.open(h, Open::Resync).await
    }
    /// After recovery of the master, reset the chip and link. Externally
    /// sequenced devices also require the external reset owner.
    pub async fn recover<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.open(h, Open::Recover).await
    }
    async fn open<H: Sleep + Diag + ?Sized>(&mut self, h: &H, mode: Open) -> Result<()> {
        self.bus.pins.controls()?;
        let state = self.session.state;
        if !match mode {
            Open::Cold | Open::Handoff => matches!(state, State::Attached | State::Stopped),
            Open::Warm => {
                matches!(state, State::Ready | State::Failed)
                    && self.bus.controller.state() == crate::State::Ready
            }
            Open::Recover => !matches!(state, State::Attached | State::Stopped),
            Open::Resync => state == State::Ready,
        } {
            return Err(Invalid::State.into());
        }
        if self
            .session
            .shared
            .is_some_and(|v| v != self.package.is_some())
        {
            return Err(Invalid::State.into());
        }
        let reset = matches!(mode, Open::Cold | Open::Recover | Open::Warm);
        let shared = self.package.is_some();
        let guard = if let Some(package) = self.package.as_deref_mut() {
            if reset {
                Some(package.reset(Element).map_err(Invalid::Package)?)
            } else {
                package.check(Element).map_err(Invalid::Package)?;
                None
            }
        } else {
            None
        };
        let session = &mut *self.session;
        session.shared = Some(shared);
        enter(h, &mut session.state, State::Starting);
        if mode != Open::Resync {
            session.length = 0;
            session.ifsc = session.cfg.ifsc;
        }
        let result = async {
            let io = &mut self.bus;
            match mode {
                Open::Cold => io.controller.start(io.pins.controls()?, h).await?,
                Open::Recover => io.controller.recover(io.pins.controls()?, h).await?,
                Open::Handoff => io.controller.handoff(h)?,
                Open::Warm | Open::Resync => {}
            }
            session.initialize(io, h, reset).await?;
            if let Some(guard) = guard {
                guard.complete();
            }
            Ok(())
        }
        .await;
        enter(
            h,
            &mut session.state,
            if result.is_ok() {
                State::Ready
            } else {
                State::Failed
            },
        );
        result
    }
    /// Send exactly one encoded command APDU. Card status is returned
    /// to the caller. An undersized response drains the remaining blocks
    /// before reporting the required length. Do not replay an application
    /// command merely because the reply could not be delivered.
    pub async fn exchange<'d, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        command: &[u8],
        dst: &'d mut [u8],
    ) -> Result<Response<'d>> {
        self.owner()?;
        if self.session.state != State::Ready {
            return Err(Invalid::State.into());
        }
        Command::parse(command).map_err(Invalid::Apdu)?;
        if dst.len() < 2 {
            return Err(Invalid::Response(2).into());
        }
        let session = &mut *self.session;
        session.progress = Progress::EMPTY;
        enter(h, &mut session.state, State::Exchanging);
        let result = session.exchange(&mut self.bus, h, command, dst).await;
        let next = if matches!(
            result,
            Ok(())
                | Err(crate::Error::Invalid(Invalid::Response(_))
                    | crate::Error::Device(Fault::Resynchronized))
        ) {
            State::Ready
        } else {
            State::Failed
        };
        enter(h, &mut session.state, next);
        result?;
        Response::parse(&dst[..session.progress.received]).map_err(|e| Fault::Frame(e).into())
    }
    /// Park pins and, when bound, return the package claim. True means
    /// another interface still holds power. Retry a failed release.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<bool> {
        if self.session.state == State::Stopped {
            if self.session.shared != Some(self.package.is_some()) {
                return Err(Invalid::State.into());
            }
            return Ok(self.package.as_deref().is_some_and(Package::powered));
        }
        self.owner()?;
        if self.session.state == State::Attached {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.session.state, State::Stopping);
        let io = &mut self.bus;
        let retain = if let Some(package) = self.package.as_deref_mut() {
            io.controller.shared(package).stop(io.pins.controls()?, h)?
        } else {
            io.controller
                .stop(io.pins.controls()?, h, crate::Release::Idle)?;
            false
        };
        self.session.length = 0;
        enter(h, &mut self.session.state, State::Stopped);
        Ok(retain)
    }
}
#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn limits() {
        let cfg = Config {
            ifsc: kani::any(),
            ifsd: kani::any(),
            retries: Retries {
                attempts: kani::any(),
                extensions: kani::any(),
                multiplier: kani::any(),
            },
            ..Config::GTO
        };
        if cfg.valid() {
            assert!(cfg.retries.attempts > 0 && cfg.retries.multiplier > 0);
            assert!(cfg.ifsc > 0 && cfg.ifsd > 0);
            assert!(usize::from(cfg.ifsc) + 5 <= MAX_BLOCK);
            assert!(usize::from(cfg.ifsd) + 5 <= MAX_BLOCK);
        }
    }
}
