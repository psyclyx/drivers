//! Command ordering and connector change tracking.
use crate::{
    AltMode, Capability, Cci, Command, ConnectorCapability, ConnectorStatus, DataRole, Error,
    ErrorStatus, Fault, Invalid, PowerRole, Recipient, Result, Unsupported, Version, Wait,
    error::bus,
    wire::{self, notify},
};
use core::future::Future;
use hw::{Bound, Diag, Sleep, error::BusError, lifecycle::enter, time::ms, wait::Paced};

/// Access to the shared UCSI memory.
pub trait Mailbox {
    /// Transport failure.
    type Error: BusError;
    /// Read `out.len()` bytes at `offset`.
    fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        offset: usize,
        out: &mut [u8],
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// Write the command register. This starts the command.
    fn command<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        command: Command,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// Take the pending notification flag without blocking.
    fn notified<H: Diag + ?Sized>(&mut self, h: &H) -> core::result::Result<bool, Self::Error>;
}

/// Firmware response limits.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// Command and acknowledgement completion, looking for a
    /// notification between sleeps.
    pub command: Bound,
    /// Reset indication, read from the mailbox after each sleep.
    pub reset: Bound,
}
impl Timeouts {
    /// Linux UCSI_TIMEOUT_MS and the 20 ms reset poll.
    pub const LINUX: Self = Self {
        command: Bound::new(ms(10_000), ms(5)),
        reset: Bound::new(ms(10_000), ms(20)),
    };
}

/// Interface state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Nothing accessed.
    Attached,
    /// Reset and discovery in progress.
    Starting,
    /// Commands accepted.
    Online,
    /// Notifications disabled.
    Stopped,
    /// Firmware lost or not answering.
    Failed,
}
hw::staged! {
    State{
        Attached=>Attached,Starting=>Reset,Online=>Running,
        Stopped=>Stopped,Failed=>Failed,
    }
}

/// Policy manager for one mailbox.
#[derive(Debug)]
pub struct Opm {
    timeouts: Timeouts,
    state: State,
    version: Version,
    capability: Capability,
    changed: u128,
    outstanding: bool,
}
enum Outcome {
    Data(usize),
    Failed,
}
impl Opm {
    /// Retain timing without touching the mailbox.
    pub fn new(timeouts: Timeouts) -> Self {
        Self {
            timeouts,
            state: State::Attached,
            version: Version::default(),
            capability: Capability::default(),
            changed: 0,
            outstanding: false,
        }
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Interface version read on start.
    pub const fn version(&self) -> Version {
        self.version
    }
    /// Capability read on start.
    pub const fn capability(&self) -> Capability {
        self.capability
    }
    /// The firmware restarted. All connector state is stale.
    pub fn lost<H: Diag + ?Sized>(&mut self, h: &H) {
        self.changed = 0;
        self.outstanding = false;
        enter(h, &mut self.state, State::Failed);
    }
    fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        if matches!(e, Error::Gone | Error::Timeout { .. }) {
            self.lost(h);
        }
        e
    }
    fn ready(&self) -> Result<()> {
        match self.state {
            State::Online if !self.outstanding => Ok(()),
            State::Failed => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    fn check(&self, n: u8) -> Result<()> {
        self.ready()?;
        if n == 0 || n > self.capability.connectors {
            return Err(Invalid::Connector(n).into());
        }
        Ok(())
    }
    /// Record a change bit. Linux `ucsi_notify_common` ignores the whole
    /// indication while busy and rejects unknown connectors.
    fn note<H: Diag + ?Sized>(&mut self, h: &H, cci: Cci) {
        let n = cci.connector();
        if n == 0 || cci.has(Cci::BUSY) {
            return;
        }
        let max = self.capability.connectors;
        if max != 0 && n > max {
            let e = Error::Invalid(Invalid::Connector(n));
            // linux: ucsi_notify_common logs a bogus connector number
            hw::ignore(h, Wait::Connector, Err::<(), _>(e));
            return;
        }
        self.changed |= 1 << n;
    }
    async fn cci<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<Cci> {
        let mut b = [0; 4];
        m.read(h, wire::CCI, &mut b).await.map_err(bus)?;
        Ok(Cci(u32::from_le_bytes(b)))
    }
    /// Linux `ucsi_sync_control_common`. A lost notification is covered
    /// by one last look at the indication after the bound.
    async fn sync<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        command: Command,
        done: u32,
    ) -> Result<Cci> {
        m.command(h, command).await.map_err(bus)?;
        let mut wait = Paced::start(h, Wait::Command, self.timeouts.command);
        loop {
            let last = wait.expired();
            if m.notified(h).map_err(bus)? || last {
                let cci = self.cci(m, h).await?;
                self.note(h, cci);
                if cci.has(done) && !cci.has(Cci::BUSY) || last && cci.has(Cci::BUSY) {
                    return Ok(wait.ready(cci));
                }
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Run one command and acknowledge it. Linux `ucsi_run_command`.
    async fn once<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        command: Command,
        out: &mut [u8],
        change: Option<u8>,
    ) -> Result<Outcome> {
        let cci = self.sync(m, h, command, Cci::COMPLETE).await?;
        if cci.has(Cci::BUSY) {
            let end = self.sync(m, h, Command::CANCEL, Cci::COMPLETE).await?;
            if end.has(Cci::BUSY) {
                self.lost(h);
                return Err(Error::Gone);
            }
            self.sync(m, h, Command::acknowledge(false), Cci::ACK)
                .await?;
            return Err(Fault::Busy.into());
        }
        let failed = cci.0 & (Cci::ERROR | Cci::NOT_SUPPORTED) != 0;
        let n = if failed {
            0
        } else {
            cci.length().min(out.len())
        };
        if n != 0 {
            m.read(h, wire::MESSAGE_IN, &mut out[..n])
                .await
                .map_err(bus)?;
        }
        // Do not acknowledge a connector change that was not delivered.
        let change = change.filter(|_| !failed);
        self.sync(m, h, Command::acknowledge(change.is_some()), Cci::ACK)
            .await?;
        if let Some(c) = change {
            self.changed &= !(1 << c);
        }
        if cci.has(Cci::NOT_SUPPORTED) {
            return Err(Unsupported::Command(command.opcode()).into());
        }
        Ok(if failed {
            Outcome::Failed
        } else {
            Outcome::Data(n)
        })
    }
    async fn run<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        command: Command,
        out: &mut [u8],
        change: Option<u8>,
    ) -> Result<usize> {
        if out.len() > self.version.data() {
            return Err(Invalid::Length(out.len()).into());
        }
        out.fill(0);
        self.outstanding = true;
        let result = self.exchange(m, h, command, out, change).await;
        self.outstanding = false;
        result.map_err(|e| self.fail(h, e))
    }
    async fn exchange<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        command: Command,
        out: &mut [u8],
        change: Option<u8>,
    ) -> Result<usize> {
        if let Outcome::Data(n) = self.once(m, h, command, out, change).await? {
            return Ok(n);
        }
        let mut b = [0; 2];
        let query = Command::error(command.failed_connector(self.version));
        match self.once(m, h, query, &mut b, None).await? {
            Outcome::Data(2..) => Err(Fault::Command(ErrorStatus(u16::from_le_bytes(b))).into()),
            _ => Err(Fault::Protocol.into()),
        }
    }
    /// Linux `ucsi_reset_ppm`.
    async fn reset<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        if self.cci(m, h).await?.has(Cci::RESET) {
            // A second reset is not observable until this clears.
            m.command(h, Command::notifications(0)).await.map_err(bus)?;
            let mut wait = Paced::start(h, Wait::Command, self.timeouts.reset);
            // linux: ucsi_reset_ppm tries the reset even after a timeout
            while !self.cci(m, h).await?.has(Cci::COMPLETE) {
                if wait.not_yet_unread().await.is_err() {
                    break;
                }
            }
        }
        m.command(h, Command::RESET).await.map_err(bus)?;
        let mut wait = Paced::start(h, Wait::Reset, self.timeouts.reset);
        loop {
            wait.not_yet_unread().await?;
            let cci = self.cci(m, h).await?;
            if cci.has(Cci::RESET) {
                return wait.ready(Ok(()));
            }
            if cci.0 != 0 {
                m.command(h, Command::RESET).await.map_err(bus)?;
            }
        }
    }
    async fn discover<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<Capability> {
        let mut b = [0; 2];
        m.read(h, wire::VERSION, &mut b).await.map_err(bus)?;
        self.version = Version(u16::from_le_bytes(b));
        if !self.version.known() {
            return Err(Unsupported::Version(self.version.0).into());
        }
        self.reset(m, h).await?;
        // The reset discards notifications raised before it.
        m.notified(h).map_err(bus)?;
        self.changed = 0;
        self.exchange(m, h, Command::notifications(notify::BASIC), &mut [], None)
            .await?;
        let mut b = [0; Capability::LEN];
        let n = self
            .exchange(m, h, Command::CAPABILITY, &mut b, None)
            .await?;
        if n < Capability::LEN {
            return Err(Fault::Protocol.into());
        }
        let cap = Capability::decode(&b);
        if cap.connectors == 0 {
            return Err(Fault::Empty.into());
        }
        self.capability = cap;
        let mask = cap.notifications(self.version);
        self.exchange(m, h, Command::notifications(mask), &mut [], None)
            .await?;
        let cci = self.cci(m, h).await?;
        self.note(h, cci);
        Ok(cap)
    }
    /// Reset the firmware interface, read its capability and enable all
    /// supported notifications. Linux `ucsi_init`.
    pub async fn start<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<Capability> {
        if self.state == State::Online && !self.outstanding {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Starting);
        self.outstanding = false;
        self.capability = Capability::default();
        match self.discover(m, h).await {
            Ok(cap) => {
                enter(h, &mut self.state, State::Online);
                Ok(cap)
            }
            Err(e) => {
                self.lost(h);
                Err(e)
            }
        }
    }
    /// Disable notifications. A failure still leaves the interface stopped.
    pub async fn stop<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        self.ready()?;
        let r = self
            .run(m, h, Command::notifications(0), &mut [], None)
            .await;
        if r == Err(Error::Gone) {
            return Err(Error::Gone);
        }
        // linux: ucsi_unregister ignores the disable result
        hw::ignore(h, Wait::Quiet, r);
        self.changed = 0;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Take the pending notification and return the lowest connector
    /// with an unserviced change.
    pub async fn poll<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<Option<u8>> {
        self.ready()?;
        if m.notified(h).map_err(|e| self.fail(h, bus(e)))? {
            let cci = self.cci(m, h).await.map_err(|e| self.fail(h, e))?;
            self.note(h, cci);
        }
        Ok((self.changed != 0).then_some(self.changed.trailing_zeros() as u8))
    }
    async fn read_status<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        n: u8,
        change: Option<u8>,
    ) -> Result<ConnectorStatus> {
        self.check(n)?;
        let mut raw = [0; ConnectorStatus::LEN];
        let want = raw.len().min(self.version.data());
        let len = self
            .run(m, h, Command::status(n), &mut raw[..want], change)
            .await?;
        // Nine bytes hold every field through the battery status.
        if len < 9 {
            return Err(Fault::Protocol.into());
        }
        Ok(ConnectorStatus::new(self.version, raw))
    }
    /// Read a connector without acknowledging a change.
    pub async fn status<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        n: u8,
    ) -> Result<ConnectorStatus> {
        self.read_status(m, h, n, None).await
    }
    /// Read a connector returned by [`Self::poll`] and acknowledge its
    /// change. A failure leaves the change pending.
    pub async fn change<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        n: u8,
    ) -> Result<ConnectorStatus> {
        self.check(n)?;
        if self.changed & 1 << n == 0 {
            return Err(Invalid::State.into());
        }
        self.read_status(m, h, n, Some(n)).await
    }
    /// Read a connector's fixed capability.
    pub async fn connector<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        n: u8,
    ) -> Result<ConnectorCapability> {
        self.check(n)?;
        let mut b = [0; 4];
        let len = self
            .run(m, h, Command::connector_capability(n), &mut b, None)
            .await?;
        // Version 1.0 returns two bytes.
        if len < 2 {
            return Err(Fault::Protocol.into());
        }
        Ok(ConnectorCapability(b))
    }
    fn feature(&self, bit: u16) -> Result<()> {
        if self.capability.features & bit == 0 {
            return Err(Unsupported::Feature(bit).into());
        }
        Ok(())
    }
    /// Read up to seven power objects of the port or its partner.
    /// Linux `ucsi_get_pdos`.
    pub async fn pdos<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        n: u8,
        partner: bool,
        role: PowerRole,
        out: &mut [u32; 7],
    ) -> Result<usize> {
        self.check(n)?;
        self.feature(Capability::PDOS)?;
        out.fill(0);
        let mut found = 0;
        for (offset, count) in [(0u8, 4u8), (4, 3)] {
            let command = Command::pdos(n, partner, role, offset, count)
                .ok_or(Error::Invalid(Invalid::Objects))?;
            let mut b = [0; 16];
            let len = self
                .run(m, h, command, &mut b[..usize::from(count) * 4], None)
                .await?;
            for (d, s) in out[found..].iter_mut().zip(b[..len].as_chunks::<4>().0) {
                *d = u32::from_le_bytes(*s);
            }
            found += len / 4;
            if len < usize::from(count) * 4 {
                break;
            }
        }
        Ok(found)
    }
    /// Read alternate modes from `offset`. Some firmware returns two for
    /// a request of one, so advance by the returned count. Zero ends the
    /// list. Linux `ucsi_register_altmodes`.
    pub async fn alt_modes<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        n: u8,
        recipient: Recipient,
        offset: u8,
        out: &mut [AltMode; 2],
    ) -> Result<usize> {
        self.check(n)?;
        self.feature(Capability::ALT_MODES)?;
        let mut b = [0; 12];
        let len = self
            .run(m, h, Command::alt_modes(n, recipient, offset), &mut b, None)
            .await?;
        let mut found = 0;
        for (d, s) in out.iter_mut().zip(b[..len].as_chunks::<6>().0) {
            let mode = AltMode::decode(*s);
            if mode.svid == 0 {
                break;
            }
            *d = mode;
            found += 1;
        }
        Ok(found)
    }
    async fn control<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        n: u8,
        command: Command,
    ) -> Result<()> {
        self.check(n)?;
        self.run(m, h, command, &mut [], None).await.map(|_| ())
    }
    /// Ask for a data role swap. Completion of the command only means the
    /// request was accepted. Wait for the partner change.
    pub async fn set_data_role<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        n: u8,
        role: DataRole,
    ) -> Result<()> {
        self.control(m, h, n, Command::data_role(n, role)).await
    }
    /// Ask for a power role swap. Wait for the power direction change.
    pub async fn set_power_role<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        n: u8,
        role: PowerRole,
    ) -> Result<()> {
        self.control(m, h, n, Command::power_role(n, role)).await
    }
    /// Reset a connector. A hard reset removes VBUS.
    pub async fn reset_connector<M: Mailbox + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
        n: u8,
        hard: bool,
    ) -> Result<()> {
        let command = Command::reset_connector(self.version, n, hard);
        self.control(m, h, n, command).await
    }
}
