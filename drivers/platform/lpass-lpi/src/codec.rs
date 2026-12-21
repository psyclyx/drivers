//! Shared audio pad groups, pin states and local wake gates.
//!
//! linux: msm-cdc-pinctrl.c, holi.c, bolero/{va,tx,rx}-macro.c.
//! One exclusive owner per set of LPI pads and wake gates. Keep all
//! clients muted during handoff and recovery. Serialize TLMM access and
//! the associated LPASS clock transitions separately from these calls.
use crate::{
    Controller, Error, Fault, Invalid, Result, Setting, Snapshot, Unsupported,
    error::{LAYOUT, STATE},
    regs::PADS,
};
use hw::{Kind, Mmio, error::BusError};

/// Maximum local wake gates in an MSM codec pinctrl group.
pub const GATES: usize = 16;

/// Pad state selected by the current clients.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// No active users.
    Sleep,
    /// Normal signal path.
    Active,
    /// Alternative mux or electrical configuration.
    Alternate,
}

/// Required behavior of a shared wake route.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wake {
    /// Keep the gates disabled, including during sleep. Common for RX and DMIC.
    Disabled,
    /// Arm the gates before sleep and disarm after activating the pads.
    /// Common for a capture SoundWire manager.
    Sleep,
}

/// Group lifecycle. Read [`Group::mode`] for the last confirmed selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Firmware state saved. No changes made.
    Bound,
    /// The mode and corresponding gates were confirmed.
    Ready,
    /// A transition failed or LPASS state was lost. Keep clients quiescent.
    Uncertain,
    /// Restored the firmware state and relinquished ownership.
    Released,
}

/// Complete pin lists. Each state must cover the same logical pins exactly
/// once. The order of configuration can differ between states.
#[derive(Clone, Copy, Debug)]
pub struct Profiles<'a, const N: usize> {
    /// aud_active.
    pub active: &'a [Setting; N],
    /// aud_sleep.
    pub sleep: &'a [Setting; N],
    /// Optional aud_alt_active.
    pub alternate: Option<&'a [Setting; N]>,
}

impl<const N: usize> Profiles<'_, N> {
    fn validate(&self, pads: &Controller<'_, impl Mmio>) -> Result<()> {
        if N == 0 || N > PADS {
            return Err(LAYOUT);
        }
        pads.check_group(self.active)?;
        for profile in [Some(self.sleep), self.alternate].into_iter().flatten() {
            pads.check_group(profile)?;
            if profile
                .iter()
                .any(|s| !self.active.iter().any(|a| a.pin == s.pin))
            {
                return Err(LAYOUT);
            }
        }
        Ok(())
    }
    fn settings(&self, mode: Mode) -> Result<&[Setting; N]> {
        match mode {
            Mode::Active => Ok(self.active),
            Mode::Alternate => self
                .alternate
                .ok_or(Error::Unsupported(Unsupported::Alternate)),
            Mode::Sleep => Ok(self.sleep),
        }
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Selection {
    users: u32,
    mode: Option<Mode>,
}

impl Selection {
    fn next(self, client: u8, request: Mode) -> Result<Self> {
        let bit = 1u32
            .checked_shl(u32::from(client))
            .ok_or(Error::Invalid(Invalid::Client(client)))?;
        let other = self.users & !bit;
        if request == Mode::Sleep {
            return Ok(Self {
                users: other,
                mode: if other == 0 {
                    Some(Mode::Sleep)
                } else {
                    self.mode
                },
            });
        }
        if other != 0 && self.mode != Some(request) {
            return Err(Error::Invalid(Invalid::Conflict));
        }
        Ok(Self {
            users: other | bit,
            mode: Some(request),
        })
    }
}

fn gate_error(index: usize, e: impl BusError) -> Error {
    let gate = index as u8;
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        Kind::Unsupported => Error::Unsupported(Unsupported::Wake(gate)),
        Kind::Invalid => Error::Invalid(Invalid::Wake(gate)),
        _ => Error::Device(Fault::Wake(gate)),
    }
}

/// Caller-owned group with N pads, W local wake bits and up to 32
/// independently named client slots. The controller and wake provider are
/// borrowed only while accessing hardware.
pub struct Group<'a, P, const N: usize, const W: usize> {
    profiles: Profiles<'a, N>,
    saved: [Snapshot; N],
    confirmed: [Snapshot; N],
    gates: [P; W],
    original: [bool; W],
    policy: Wake,
    selection: Selection,
    state: State,
}

impl<'a, P: Copy + Eq, const N: usize, const W: usize> Group<'a, P, N, W> {
    /// Validate every profile, check for duplicate wake routes and save
    /// the incoming hardware state. No writes. For TLMM supply
    /// `|pin| tlmm.wake_enabled(pin)` here and
    /// `|pin, on| tlmm.wake_checked(pin, on)` for all updates.
    pub fn bind<E: BusError>(
        pads: &Controller<'_, impl Mmio>,
        profiles: Profiles<'a, N>,
        policy: Wake,
        gates: [P; W],
        mut read: impl FnMut(P) -> core::result::Result<bool, E>,
    ) -> Result<Self> {
        profiles.validate(pads)?;
        if W > GATES
            || gates
                .iter()
                .enumerate()
                .any(|(i, p)| gates[..i].contains(p))
        {
            return Err(LAYOUT);
        }
        let mut original = [false; W];
        for (i, &pin) in gates.iter().enumerate() {
            original[i] = read(pin).map_err(|e| gate_error(i, e))?;
        }
        let first = profiles.active.first().ok_or(LAYOUT)?;
        let mut saved = [pads.save(first.pin)?; N];
        for (s, p) in saved.iter_mut().zip(profiles.active).skip(1) {
            *s = pads.save(p.pin)?;
        }
        Ok(Self {
            profiles,
            saved,
            confirmed: saved,
            gates,
            original,
            policy,
            selection: Selection::default(),
            state: State::Bound,
        })
    }
    /// Whether the physical state may be used.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last committed client bitmap. A failed request never changes it.
    pub const fn users(&self) -> u32 {
        self.selection.users
    }
    /// Committed mode, or None before the first explicit selection. It is
    /// a recovery target while [`State::Uncertain`].
    pub const fn mode(&self) -> Option<Mode> {
        self.selection.mode
    }

    fn check(&self, pads: &Controller<'_, impl Mmio>) -> Result<()> {
        if self.state == State::Released {
            return Err(STATE);
        }
        pads.running()?;
        pads.validate(&self.saved)
    }
    fn update<E: BusError>(
        &mut self,
        pads: &mut Controller<'_, impl Mmio>,
        mut write: impl FnMut(P, bool) -> core::result::Result<(), E>,
        next: Selection,
        release: bool,
    ) -> Result<()> {
        let settings = next
            .mode
            .map(|mode| self.profiles.settings(mode))
            .transpose()?;
        let levels = match (release, self.policy, next.mode) {
            (true, _, _) | (_, Wake::Sleep, None) => self.original,
            (_, Wake::Sleep, Some(Mode::Sleep)) => [true; W],
            _ => [false; W],
        };
        let restore = self.state != State::Bound;
        let changing = next.mode != self.selection.mode && !release;
        self.state = State::Uncertain;
        // Install the wake path before selecting sleep pads. Reverse the
        // order on activation to keep a receiver available throughout.
        for on in [true, false] {
            if !on {
                if changing {
                    pads.apply(settings.ok_or(STATE)?)?;
                } else if restore {
                    pads.replay(if release {
                        &self.saved
                    } else {
                        &self.confirmed
                    })?;
                }
            }
            for (i, &pin) in self.gates.iter().enumerate() {
                if levels[i] == on {
                    write(pin, on).map_err(|e| gate_error(i, e))?;
                }
            }
        }
        if changing {
            // A profile can deliberately retain slew and an input's output
            // latch. Remember their actual levels across retries and LPASS resets.
            let mut confirmed = self.confirmed;
            for s in &mut confirmed {
                *s = pads.save(s.pin())?;
            }
            self.confirmed = confirmed;
        }
        self.selection = next;
        self.state = if release {
            State::Released
        } else {
            State::Ready
        };
        Ok(())
    }
    /// Change one client's request. Sleep releases that client's vote.
    /// Identical active votes share the group. An incompatible request
    /// fails without changing hardware. On a write or readback failure
    /// keep the clock vote and call [`Self::sync`] before retrying.
    ///
    /// Select active pads before enabling link clocks. Quiesce the link
    /// and release its clocks before withdrawing the last client.
    pub fn vote<E: BusError>(
        &mut self,
        pads: &mut Controller<'_, impl Mmio>,
        write: impl FnMut(P, bool) -> core::result::Result<(), E>,
        client: u8,
        request: Mode,
    ) -> Result<()> {
        self.check(pads)?;
        if self.state == State::Uncertain {
            return Err(STATE);
        }
        let next = self.selection.next(client, request)?;
        if next.mode == self.selection.mode {
            self.selection = next;
            return Ok(());
        }
        self.update(pads, write, next, false)
    }
    /// Apply wake policy after handoff, leaving the LPI pads untouched.
    /// During recovery replay the last committed pad state and its wake
    /// gates. Only resume clients after full success.
    pub fn sync<E: BusError>(
        &mut self,
        pads: &mut Controller<'_, impl Mmio>,
        write: impl FnMut(P, bool) -> core::result::Result<(), E>,
    ) -> Result<()> {
        self.check(pads)?;
        self.update(pads, write, self.selection, false)
    }
    /// Block requests across LPASS power loss. No hardware access.
    /// After the controller resumes, call [`Self::sync`] on every group.
    pub fn offline(&mut self) {
        if self.state != State::Released {
            self.state = State::Uncertain;
        }
    }
    /// Restore the original pads and wake levels. Requires all clients
    /// released. Retry this call after an interrupted restore.
    pub fn release<E: BusError>(
        &mut self,
        pads: &mut Controller<'_, impl Mmio>,
        write: impl FnMut(P, bool) -> core::result::Result<(), E>,
    ) -> Result<()> {
        self.check(pads)?;
        if self.users() != 0 {
            return Err(Error::Invalid(Invalid::Conflict));
        }
        self.update(pads, write, Selection::default(), true)
    }
}

#[cfg(kani)]
#[kani::proof]
fn shared_votes_preserve_other_users() {
    let client: u8 = kani::any();
    let users: u32 = kani::any();
    let mode = if users == 0 {
        Some(Mode::Sleep)
    } else if kani::any() {
        Some(Mode::Active)
    } else {
        Some(Mode::Alternate)
    };
    let last = Selection { users, mode };
    let request = if kani::any() {
        Mode::Sleep
    } else if kani::any() {
        Mode::Active
    } else {
        Mode::Alternate
    };
    let next = last.next(client, request);
    if client >= 32 {
        assert!(next.is_err());
        return;
    }
    let bit = 1u32 << client;
    let others = users & !bit;
    assert_eq!(
        next.is_err(),
        request != Mode::Sleep && others != 0 && mode != Some(request)
    );
    if let Ok(value) = next {
        assert_eq!(value.users & !bit, others);
        assert_eq!(value.users & bit != 0, request != Mode::Sleep);
        assert_eq!(value.mode == Some(Mode::Sleep), value.users == 0);
        if others != 0 {
            assert_eq!(value.mode, mode);
        }
        assert_eq!(value.next(client, request), Ok(value));
    }
}
