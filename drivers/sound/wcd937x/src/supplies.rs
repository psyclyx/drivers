//! Static codec supplies and the demand-powered playback buck.
//!
//! linux: wcd937x_bind, wcd937x_codec_enable_vdd_buck, wcd937x_suspend.
//! Enable the static prefix before hardware reset. The final vote belongs
//! to playback. Stop playback normally to retain that vote for prompt
//! reuse. Call [`Port::suspend`] to withdraw it once the outputs are idle.
//!
//! Retain a [`Supplies`] for each codec. Bind the same ordered providers
//! and the same client slots on every call. Keep externally managed
//! supplies stable while the codec owns any active paths.
use crate::{
    Controller, Error, Fault, Invalid, Playback, Result, Routes, State,
    error::{BUSY, STATE},
};
use hw::{Diag, Kind, Sleep};
use regulator::{
    Level,
    sequence::{Sequence, Step},
};
use soundwire::{Bus, Manager};

/// Supply ownership, including the possibly active prefix of an
/// interrupted enable or disable. N includes the playback buck.
pub struct Supplies<const N: usize> {
    sequence: Sequence<N>,
}
impl<const N: usize> Supplies<N> {
    /// Use one step per independently supplied codec load, in power-up
    /// order. The last step is always the on-demand buck. Additional
    /// per-step delays are separate from [`crate::Timeouts::supply`].
    pub fn new(steps: [Step; N]) -> Result<Self> {
        if N == 0 {
            return Err(Error::Invalid(Invalid::Supply));
        }
        let sequence = Sequence::new(steps).map_err(|_| Error::Invalid(Invalid::Supply))?;
        Ok(Self { sequence })
    }
    /// Number of votes that may still be active, including a failed step.
    pub const fn held(&self) -> usize {
        self.sequence.held()
    }
    /// Reconcile the provider and transport before attempting withdrawal.
    pub const fn pending(&self) -> bool {
        self.sequence.pending()
    }
    /// Whether the playback supply completed its enable and remains held.
    pub const fn buck(&self) -> bool {
        self.held() == N && !self.pending()
    }
    /// Borrow the ordered consumers and their shared transport. Use
    /// `regulator::demand::Switch::array` for physical voltage and load
    /// requests with one enabled setting per logical supply.
    pub fn port<'a, B: ?Sized, V: Level<B>>(
        &'a mut self,
        votes: &'a mut [V; N],
        bus: &'a mut B,
    ) -> Port<'a, B, V, N> {
        Port {
            supplies: self,
            votes,
            bus,
        }
    }
}

/// Temporary access to power votes. Dropping this borrow preserves
/// ownership in [`Supplies`] and releases the transport for other clients.
pub struct Port<'a, B: ?Sized, V, const N: usize> {
    supplies: &'a mut Supplies<N>,
    votes: &'a mut [V; N],
    bus: &'a mut B,
}

#[derive(Clone, Copy)]
enum Transition {
    Start,
    Play,
    Suspend,
    Stop,
}
fn goal(
    n: usize,
    held: usize,
    pending: bool,
    state: State,
    playing: bool,
    action: Transition,
) -> Result<usize> {
    let statics = n.checked_sub(1).ok_or(STATE)?;
    let safe = matches!(state, State::Attached | State::Stopped);
    if held > n {
        return Err(STATE);
    }
    if playing {
        return Err(BUSY);
    }
    let target = match action {
        Transition::Start if safe => statics,
        Transition::Play if state == State::Running && held >= statics => n,
        Transition::Suspend if (safe || state == State::Running) && held >= statics => statics,
        Transition::Stop if safe => 0,
        _ => return Err(STATE),
    };
    if pending && target >= held {
        return Err(STATE);
    }
    Ok(target)
}
impl<B: ?Sized, V: Level<B>, const N: usize> Port<'_, B, V, N> {
    async fn change<H: Sleep + Diag + ?Sized>(
        &mut self,
        codec: &Controller,
        h: &H,
        action: Transition,
    ) -> Result<()> {
        let target = goal(
            N,
            self.supplies.held(),
            self.supplies.pending(),
            codec.state(),
            codec.playback().is_some(),
            action,
        )?;
        self.supplies
            .sequence
            .set(target, self.votes, self.bus, h)
            .await
            .map_err(|e| match e {
                Kind::Gone => Error::Gone,
                kind => Error::Device(Fault::Supply(kind)),
            })
    }
    /// Enable static supplies, then reset, enumerate and start the
    /// codec. On interruption restore affected providers and call
    /// [`Self::power_down`] to release the uncertain prefix.
    pub async fn power_up<H: Sleep + Diag + ?Sized>(
        &mut self,
        codec: &Controller,
        h: &H,
    ) -> Result<()> {
        self.change(codec, h, Transition::Start).await
    }
    /// Check the complete route before voting. Acquire and settle the
    /// playback buck only on first use. A later [`Controller::stop_playback`]
    /// keeps it voted until suspend or power down. Keep the RX macro
    /// muted until this returns successfully.
    ///
    /// If a regulator operation was interrupted, recover its provider,
    /// then [`Self::suspend`] the idle codec. If an analog operation was
    /// interrupted, mute and reset the hardware before changing power.
    pub async fn play<T: Bus + ?Sized, R: Manager + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        codec: &mut Controller,
        tx: &mut T,
        rx: &mut R,
        h: &H,
        path: Playback,
        routes: Routes<'_>,
    ) -> Result<()> {
        let plan = codec.prepare_playback(path, routes)?;
        codec.bind_links(tx, rx, h)?;
        let settle = !self.supplies.buck();
        self.change(codec, h, Transition::Play).await?;
        codec.enable_playback(tx, rx, h, plan, settle).await
    }
    /// Release the playback vote without disturbing static rails, jack
    /// detection or active capture. Stop the output paths first.
    pub async fn suspend<H: Sleep + Diag + ?Sized>(
        &mut self,
        codec: &Controller,
        h: &H,
    ) -> Result<()> {
        self.change(codec, h, Transition::Suspend).await
    }
    /// Withdraw the playback vote and the static supplies in reverse
    /// order after a clean stop or hardware reset. A cancelled withdrawal
    /// is safe to repeat after provider recovery.
    pub async fn power_down<H: Sleep + Diag + ?Sized>(
        &mut self,
        codec: &Controller,
        h: &H,
    ) -> Result<()> {
        self.change(codec, h, Transition::Stop).await
    }
}

#[cfg(kani)]
#[kani::proof]
fn preserve_running_supplies() {
    let n: usize = kani::any();
    let held: usize = kani::any();
    let pending: bool = kani::any();
    let playing: bool = kani::any();
    let operation = match kani::any::<u8>() {
        0 => Transition::Start,
        1 => Transition::Play,
        2 => Transition::Suspend,
        _ => Transition::Stop,
    };
    if let Ok(target) = goal(n, held, pending, State::Running, playing, operation) {
        assert!(!playing && n > 0 && target <= n && target >= n - 1);
        assert!(!pending || target < held);
        match operation {
            Transition::Play => assert!(target == n && !pending),
            Transition::Suspend => assert!(target == n - 1 && target <= held),
            Transition::Start | Transition::Stop => unreachable!(),
        }
    }
}
