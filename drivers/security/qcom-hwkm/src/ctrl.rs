//! Hardware startup, keyslot lifecycle and recovery.
//! linux: qti_hwkm_init, crypto_qti_program_key and
//! crypto_qti_derive_raw_secret_platform.
use crate::{
    Binding, Error, Fault, Invalid, Profile, Result, Wait, Wrapped,
    bank::{Bank, read, write},
    regs::{
        BIST_ERRORS, BOOT_READY, CRC_CHECK_EN, ICE_LUT_KEYS_CRYPTOCFG_OFFSET,
        ICE_LUT_KEYS_CRYPTOCFG_R_16, QTI_HWKM_ICE_RG_BANK0_AC_BANKN_BBAC_0,
        QTI_HWKM_ICE_RG_BANK0_BANKN_IRQ_STATUS, QTI_HWKM_ICE_RG_TZ_KM_CTL,
        QTI_HWKM_ICE_RG_TZ_KM_STATUS, QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_CTL,
        QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_STATUS, RSP_FIFO_FULL, STANDARD, TPKEY_EN,
    },
    wire::{self, Command, GP_KEYSLOT, MAX_SLOTS, RAW_SECRET_KEYSLOT, SECRET_BYTES, TPKEY_SLOT},
};
use hw::{
    Barrier, Bound, Diag, Hal, Mmio, Reg,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
/// Polling bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Boot commands and BIST.
    pub boot: Bound,
    /// Per-word backpressure.
    pub fifo: Bound,
    /// Completion or drain of an interrupted command.
    pub complete: Bound,
}

impl Timeouts {
    /// linux: WAIT_UNTIL uses 20,000 attempts. Allow a microsecond per
    /// probe with a wall time limit for each handshake.
    pub const LINUX: Self = Self {
        boot: Bound::new(ms(20), us(1)),
        fifo: Bound::new(ms(20), us(1)),
        complete: Bound::new(ms(20), us(1)),
    };
}
/// Ownership of the storage bank permission words.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    /// Platform has already granted storage access.
    Firmware,
    /// Exclusive bank, grant the host pairs and service slots, revoke on stop.
    Storage,
}

/// Storage slave setup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Bank permissions.
    pub access: Access,
    /// Clock and transaction limits.
    pub timeouts: Timeouts,
}

impl Config {
    /// Holi host-managed storage bank.
    pub const HOLI: Self = Self {
        access: Access::Storage,
        timeouts: Timeouts::LINUX,
    };
}
/// Completed setup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Self test and boot status.
    pub status: u32,
    /// Receiver status after the broadcast.
    pub transport: u32,
    /// Usable logical pairs.
    pub slots: u8,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Before transport setup.
    New,
    /// Transport setup in progress, stop before retry.
    Starting,
    /// Available for key operations.
    Ready,
    /// Storage transaction or recovery in progress.
    Changing,
    /// Returning the storage bank.
    Stopping,
    /// No live host slots.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Starting => Handoff,
        Ready => Running,
        Changing => Configured,
        Stopping => Configured,
        Stopped => Stopped,
    }
}
/// One master bank shared by storage engines.
pub struct Master<M> {
    bank: Bank<M>,
}
impl<M: Mmio> Master<M> {
    /// Exclusive ownership of the master command port.
    pub const fn new(m: M) -> Self {
        Self {
            bank: Bank::master(m),
        }
    }
    /// A previous transport command has yet to complete.
    pub const fn outstanding(&self) -> bool {
        self.bank.outstanding()
    }
    /// Drain a cancelled transport command before arming any receiver.
    pub async fn recover(&mut self, h: &(impl Hal + ?Sized), t: Timeouts) -> Result<()> {
        self.bank.recover(h, t).await
    }
    /// Notify the port of a completed platform master reset.
    pub fn after_reset(&mut self) {
        self.bank.after_reset();
    }
}
// Listen only for this broadcast. Closing the receive window is
// synchronous, including on cancellation while the master is busy.
struct Receiver<'a, M: Mmio, H: Barrier + ?Sized> {
    m: &'a M,
    h: &'a H,
}
impl<M: Mmio, H: Barrier + ?Sized> Drop for Receiver<'_, M, H> {
    fn drop(&mut self) {
        write(
            self.m,
            self.h,
            QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_CTL,
            u32::from(TPKEY_SLOT),
        );
    }
}
struct Destination<'a> {
    out: &'a mut [u8; SECRET_BYTES],
    done: bool,
}
impl Drop for Destination<'_> {
    fn drop(&mut self) {
        if !self.done {
            self.out.fill(0);
        }
    }
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Scratch {
    Empty,
    Import,
    Software,
}
fn set(m: &impl Mmio, h: &(impl Barrier + ?Sized), r: Reg<u32>, v: u32) -> Result<()> {
    write(m, h, r, v);
    if read(m, r)? != v {
        return Err(Fault::Readback(r.offset).into());
    }
    Ok(())
}
/// Owns one storage slave and the corresponding ICE configuration
/// table. Keep the non-secure engine registers under the ICE driver.
pub struct Controller<M> {
    slave: Bank<M>,
    ice: M,
    profile: Profile,
    cfg: Config,
    state: State,
    detected: Option<Detected>,
    slots: u8,
    live: u128,
    dirty: Option<u8>,
    scratch: Scratch,
    grants: bool,
    prior: Option<u32>,
}
impl<M: Mmio> Controller<M> {
    /// Attach a slave to the capabilities discovered from the host.
    /// Truncate at the first pair that would overlap a staging slot.
    pub fn new(slave: M, ice: M, profile: Profile, cfg: Config) -> Self {
        Self {
            slave: Bank::slave(slave),
            ice,
            profile,
            cfg,
            state: State::New,
            detected: None,
            slots: profile.slots().min(u16::from(MAX_SLOTS)) as u8,
            live: 0,
            dirty: None,
            scratch: Scratch::Empty,
            grants: false,
            prior: None,
        }
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Most recent successful startup.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Number of XTS pairs usable by this host.
    pub const fn slots(&self) -> u8 {
        self.slots
    }
    /// Logical slot enabled and ready for I/O.
    pub const fn live(&self, slot: u8) -> bool {
        matches!(self.state, State::Ready) && slot < self.slots && self.live & (1u128 << slot) != 0
    }
    fn slot(&self, logical: u8) -> Result<u8> {
        if logical >= self.slots {
            return Err(Invalid::Slot(logical).into());
        }
        wire::physical(logical).ok_or_else(|| Invalid::Slot(logical).into())
    }
    fn check(&self, b: Binding) -> Result<(u8, u32)> {
        let slot = self.slot(b.slot)?;
        let cfg = wire::config(b).ok_or(Invalid::Binding)?;
        let bytes = u32::from(b.size_mask) * 512;
        if self.profile.binding(b.slot, bytes).ok() != Some(b) {
            return Err(Invalid::Binding.into());
        }
        Ok((slot, cfg))
    }
    fn lut(&self, h: &(impl Barrier + ?Sized), logical: u8, value: u32) -> Result<()> {
        let r = ICE_LUT_KEYS_CRYPTOCFG_R_16.at(usize::from(logical), ICE_LUT_KEYS_CRYPTOCFG_OFFSET);
        set(&self.ice, h, r, value)
    }
    fn permissions(&mut self, h: &(impl Barrier + ?Sized), enable: bool) -> Result<()> {
        if self.cfg.access == Access::Firmware {
            return Ok(());
        }
        let m = &self.slave.m;
        if enable {
            self.grants = true;
        }
        for i in 0..5 {
            let r = QTI_HWKM_ICE_RG_BANK0_AC_BANKN_BBAC_0.at(i, 4);
            let v = if enable {
                wire::access(self.slots, i)
            } else {
                0
            };
            write(m, h, r, v);
        }
        read(m, QTI_HWKM_ICE_RG_TZ_KM_STATUS)?;
        self.grants = enable;
        Ok(())
    }
    /// Initialize storage mode and self tests. Arm reception only during
    /// the master command. linux: qti_hwkm_set_tpkey.
    pub async fn start(
        &mut self,
        master: &mut Master<M>,
        h: &(impl Hal + ?Sized),
    ) -> Result<Detected> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let t = self.cfg.timeouts;
        master.recover(h, t).await?;
        let m = &self.slave.m;
        let ctl = QTI_HWKM_ICE_RG_TZ_KM_CTL;
        let prior = read(m, ctl)?;
        enter(h, &mut self.state, State::Starting);
        self.prior = Some(prior);
        self.detected = None;
        set(m, h, ctl, STANDARD | CRC_CHECK_EN)?;
        let status = wait::until(h, Wait::Boot, t.boot, || {
            match read(m, QTI_HWKM_ICE_RG_TZ_KM_STATUS) {
                Ok(v) if v & BIST_ERRORS != 0 => Some(Err(Error::Device(Fault::SelfTest(v)))),
                Ok(v) if v & BOOT_READY != BOOT_READY => None,
                v => Some(v),
            }
        })
        .await??;
        set(m, h, ctl, STANDARD)?;
        self.permissions(h, true)?;
        let m = &self.slave.m;
        write(m, h, QTI_HWKM_ICE_RG_BANK0_BANKN_IRQ_STATUS, RSP_FIFO_FULL);
        let receive = QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_CTL;
        let slot = u32::from(TPKEY_SLOT);
        set(m, h, receive, slot)?;
        let guard = Receiver { m, h };
        set(m, h, receive, slot | TPKEY_EN)?;
        master.bank.run(h, t, Command::Transport, None).await?;
        let transport = read(m, QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_STATUS)?;
        drop(guard);
        if read(m, receive)? & TPKEY_EN != 0 {
            return Err(Fault::Readback(receive.offset).into());
        }
        let detected = Detected {
            status,
            transport,
            slots: self.slots,
        };
        self.detected = Some(detected);
        enter(h, &mut self.state, State::Ready);
        Ok(detected)
    }
    async fn command(&mut self, h: &(impl Hal + ?Sized), cmd: Command<'_>) -> Result<()> {
        self.slave.run(h, self.cfg.timeouts, cmd, None).await
    }
    async fn clear(&mut self, h: &(impl Hal + ?Sized), slot: u8, pair: bool) -> Result<()> {
        self.command(h, Command::Clear { slot, pair }).await
    }
    async fn import(&mut self, h: &(impl Hal + ?Sized), key: &Wrapped<'_>) -> Result<()> {
        self.scratch = Scratch::Import;
        self.clear(h, GP_KEYSLOT, false).await?;
        self.command(h, Command::Unwrap(key.blob)).await
    }
    async fn discard(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.scratch == Scratch::Software {
            self.clear(h, RAW_SECRET_KEYSLOT, false).await?;
            self.scratch = Scratch::Import;
        }
        if self.scratch == Scratch::Import {
            self.clear(h, GP_KEYSLOT, false).await?;
            self.scratch = Scratch::Empty;
        }
        Ok(())
    }
    fn ready(&self) -> Result<()> {
        if self.state == State::Ready {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    fn begin(&mut self, h: &(impl Diag + ?Sized), slot: u8) {
        enter(h, &mut self.state, State::Changing);
        self.live &= !(1u128 << slot);
        self.dirty = Some(slot);
    }
    // A known error response leaves a reusable command port. Discard
    // temporary slots before returning the hardware error. For an
    // ambiguous transaction leave the state for explicit recovery.
    async fn finish(&mut self, h: &(impl Hal + ?Sized), result: Result<()>) -> Result<()> {
        match result {
            Ok(()) => {
                if let Some(logical) = self.dirty.take() {
                    self.live |= 1u128 << logical;
                }
                enter(h, &mut self.state, State::Ready);
                Ok(())
            }
            Err(e @ Error::Device(Fault::Status { .. } | Fault::Policy)) => {
                self.recover(h).await?;
                Err(e)
            }
            Err(e) => Err(e),
        }
    }
    /// Install a wrapped AES-XTS-256 key. Quiesce the logical slot
    /// before replacement. Disable the LUT until the new pair is
    /// derived and the staging key erased.
    pub async fn program(
        &mut self,
        h: &(impl Hal + ?Sized),
        binding: Binding,
        key: &Wrapped<'_>,
    ) -> Result<()> {
        self.ready()?;
        let (slot, value) = self.check(binding)?;
        self.begin(h, binding.slot);
        let result = async {
            self.lut(h, binding.slot, 0)?;
            self.import(h, key).await?;
            self.clear(h, slot, true).await?;
            self.command(h, Command::Inline(slot)).await?;
            self.discard(h).await?;
            self.lut(h, binding.slot, value)
        }
        .await;
        self.finish(h, result).await
    }
    /// Return only the software child defined by the storage ABI. The
    /// managed data key is never read. A prefixed input carries this value
    /// separately. On error or cancellation clear the caller's output.
    pub async fn derive_secret(
        &mut self,
        h: &(impl Hal + ?Sized),
        key: &Wrapped<'_>,
        out: &mut [u8; SECRET_BYTES],
    ) -> Result<()> {
        let mut dst = Destination { out, done: false };
        self.ready()?;
        if let Some(prefix) = key.prefix {
            dst.out.copy_from_slice(prefix);
            dst.done = true;
            return Ok(());
        }
        enter(h, &mut self.state, State::Changing);
        let result = async {
            self.import(h, key).await?;
            self.scratch = Scratch::Software;
            self.clear(h, RAW_SECRET_KEYSLOT, false).await?;
            self.command(h, Command::Software).await?;
            self.slave
                .run(h, self.cfg.timeouts, Command::ReadSoftware, Some(dst.out))
                .await?;
            self.discard(h).await
        }
        .await;
        self.finish(h, result).await?;
        dst.done = true;
        Ok(())
    }
    /// Invalidate an idle slot and evict both halves even if the previous
    /// key was installed before handoff. Empty slots are already evicted.
    pub async fn evict(&mut self, h: &(impl Hal + ?Sized), logical: u8) -> Result<()> {
        self.ready()?;
        self.slot(logical)?;
        self.begin(h, logical);
        self.recover(h).await
    }
    /// Recover an interrupted program, derivation or eviction. Wait out
    /// any completed submission before reusing the bank. Never publish
    /// a partially provisioned slot.
    pub async fn recover(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.state == State::Ready {
            return Ok(());
        }
        if self.state != State::Changing {
            return Err(Invalid::State.into());
        }
        self.slave.recover(h, self.cfg.timeouts).await?;
        self.discard(h).await?;
        if let Some(logical) = self.dirty {
            let slot = self.slot(logical)?;
            self.lut(h, logical, 0)?;
            self.clear(h, slot, true).await?;
            self.dirty = None;
        }
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// With storage I/O stopped, release every pair programmed by this
    /// controller and close its storage access window. Safe to retry.
    pub async fn stop(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if matches!(self.state, State::New | State::Stopped) {
            return Ok(());
        }
        if self.state == State::Changing {
            self.recover(h).await?;
        }
        while self.live != 0 {
            let n = self.live.trailing_zeros() as u8;
            self.evict(h, n).await?;
        }
        enter(h, &mut self.state, State::Stopping);
        set(&self.slave.m, h, QTI_HWKM_ICE_RG_TZ_TPKEY_RECEIVE_CTL, 0)?;
        if self.grants {
            self.permissions(h, false)?;
        }
        if let Some(mode) = self.prior {
            set(&self.slave.m, h, QTI_HWKM_ICE_RG_TZ_KM_CTL, mode)?;
        }
        self.prior = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Forget stale software state after a completed physical reset of
    /// the slave and ICE key table. The caller reprovisions before I/O.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.slave.after_reset();
        self.live = 0;
        self.dirty = None;
        self.prior = None;
        self.detected = None;
        self.grants = false;
        self.scratch = Scratch::Empty;
        enter(h, &mut self.state, State::New);
    }
}

/// Storage-host integration. The profile must come from this bank.
/// Keep the clocks on until the host drains and every update finishes.
impl<M: Mmio> qcom_ice::keys::Manager for Controller<M> {
    type Error = crate::Error;
    type Wrapped<'a> = Wrapped<'a>;
    fn available(&self, profile: &Profile, slot: u8) -> bool {
        self.state == State::Ready && &self.profile == profile && slot < self.slots
    }
    async fn install<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        binding: Binding,
        key: Self::Wrapped<'_>,
    ) -> Result<()> {
        self.program(h, binding, &key).await
    }
    async fn remove<H: Hal + ?Sized>(&mut self, h: &H, slot: u8) -> Result<()> {
        self.evict(h, slot).await
    }
}
