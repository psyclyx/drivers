//! Rate, policy and margin commands, plus asynchronous votes.
use crate::{Domain, Error, Fault, Invalid, Point, Result, Unsupported, Wait, error::bus};
use hw::{Bound, lifecycle::enter, wait};
use hw::{Diag, Sleep};
use ipc::Rpc;
use ipc::StateTable;
const FREQ_REQ: u32 = 0;
const FREQ_GET: u32 = 1;
const MARGIN: u32 = 2;
const POLICY: u32 = 4;
pub(crate) const INIT: u32 = 5;
const INITIAL: u32 = 3;
/// ACPM clock ID prefix before stripping the protocol's tag bits.
pub const PREFIX: u32 = 0x0b04_0000;
/// Convert a CAL ACPM clock identifier to the firmware index.
pub const fn index(id: u32) -> Result<u8> {
    if id & 0xffff_ff00 != PREFIX {
        return Err(Error::Invalid(Invalid::Binding));
    }
    Ok(id as u8)
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Domain selected.
    Attached,
    /// Reading live rate.
    Starting,
    /// Service available.
    Running,
    /// No outstanding shared vote.
    Stopped,
    /// Retry handoff.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Voltage margin format selected by firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Margin {
    /// Signed percentage between minus and plus 100.
    Percent(i8),
    /// Signed absolute offset outside the percentage encoding range.
    Microvolts(i32),
}

impl Margin {
    /// Encode a signed argument without changing units under the caller.
    pub const fn encode(self) -> Result<i32> {
        match self {
            Self::Percent(n) if n.unsigned_abs() <= 100 => Ok(n as i32),
            Self::Microvolts(uv) if uv.unsigned_abs() > 100 => Ok(uv),
            _ => Err(Error::Invalid(Invalid::Margin)),
        }
    }
    /// Nominal voltage with this margin applied. Reject overflow.
    pub fn apply(self, uv: u32) -> Result<u32> {
        let value = i64::from(self.encode()?);
        let uv = i64::from(uv);
        let change = match self {
            Self::Percent(_) => uv * value / 100,
            Self::Microvolts(_) => value,
        };
        u32::try_from(uv + change).map_err(|_| Error::Invalid(Invalid::Margin))
    }
}
/// Two independent shared memory samples in kHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rates {
    /// Last local vote.
    pub requested: u32,
    /// Rate reported by firmware.
    pub running: u32,
}

/// Exclusive owner of one firmware domain.
pub struct Controller<'a> {
    domain: Domain<'a>,
    fast: bool,
    voted: bool,
    state: State,
}
pub(crate) async fn issue<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    words: [u32; 4],
) -> Result<u32> {
    let reply = b.call(h, words).await.map_err(bus)?;
    if reply[3] != 0 {
        return Err(Error::Device(Fault::Status(reply[3])));
    }
    if reply[0] & 0xffff != words[0] & 0xffff {
        return Err(Error::Device(Fault::Reply(reply[0])));
    }
    Ok(reply[1])
}
impl<'a> Controller<'a> {
    /// Attach to one validated domain. Set fast only for domains
    /// represented on a bidirectional asynchronous channel.
    pub const fn new(domain: Domain<'a>, fast: bool) -> Self {
        Self {
            domain,
            fast,
            voted: false,
            state: State::Attached,
        }
    }
    /// Bound frequency table.
    pub const fn domain(&self) -> Domain<'a> {
        self.domain
    }
    /// Current stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Whether an asynchronous request still needs to be cleared.
    pub const fn voted(&self) -> bool {
        self.voted
    }
    fn check(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    async fn send<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        cmd: u32,
        value: u32,
    ) -> Result<u32> {
        let mut id = u32::from(self.domain.id());
        // The CAL voltage path carries the VCLK type in the high byte.
        // ACPM owns bits 16..21, including the CAL subtype.
        if cmd == MARGIN {
            id |= PREFIX & !0x003f_0000;
        }
        let arg = if cmd == INIT {
            INITIAL
        } else {
            (h.now().as_nanos() / 1_000_000) as u32
        };
        issue(b, h, [id, value, cmd, arg]).await
    }
    /// Read the running clock before accepting rate changes. A clock
    /// can legitimately be gated or externally capped.
    pub async fn start<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u32> {
        enter(h, &mut self.state, State::Starting);
        let result = self.send(b, h, FREQ_GET, 0).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    /// Read the current rate in kHz.
    pub async fn rate<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u32> {
        self.check()?;
        self.send(b, h, FREQ_GET, 0).await
    }
    /// Send an initial rate to the firmware constraint engine.
    pub async fn initial<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        khz: u32,
    ) -> Result<()> {
        self.check()?;
        self.domain.select(khz, khz)?;
        self.send(b, h, INIT, khz).await.map(|_| ())
    }
    /// Queue a supported rate. Read the actual rate separately when
    /// firmware constraints can cap the requested operating point.
    pub async fn set_rate<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        khz: u32,
    ) -> Result<Point> {
        self.check()?;
        if self.voted {
            return Err(Error::Invalid(Invalid::State));
        }
        let point = self.domain.select(khz, khz)?;
        self.send(b, h, FREQ_REQ, khz).await?;
        Ok(point)
    }
    /// Set the domain policy word on the DVFS service.
    pub async fn policy<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        value: u32,
    ) -> Result<()> {
        self.check()?;
        self.send(b, h, POLICY, value).await.map(|_| ())
    }
    /// Set an explicit signed margin. Every represented voltage must
    /// still fit in the firmware voltage field.
    pub async fn margin<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        margin: Margin,
    ) -> Result<()> {
        self.check()?;
        let value = margin.encode()?;
        for point in self.domain.points() {
            margin.apply(point.uv)?;
        }
        self.send(b, h, MARGIN, value.cast_unsigned())
            .await
            .map(|_| ())
    }
    fn slot(&self, table: &(impl StateTable + ?Sized)) -> Result<u32> {
        let n = u32::from(self.domain.id());
        if !self.fast || n >= table.words() {
            return Err(Error::Unsupported(Unsupported::Async));
        }
        Ok(n)
    }
    /// Last request and current hardware operating frequency.
    pub fn rates(&self, table: &(impl StateTable + ?Sized)) -> Result<Rates> {
        self.check()?;
        let id = self.slot(table)?;
        Ok(Rates {
            requested: table.local(id).map_err(bus)?,
            running: table.remote(id).map_err(bus)?,
        })
    }
    /// Publish a new fast vote. A failed notification still leaves the
    /// slot owned until [`Self::release`] succeeds.
    pub fn request(&mut self, table: &mut (impl StateTable + ?Sized), khz: u32) -> Result<Point> {
        self.check()?;
        let id = self.slot(table)?;
        let point = self.domain.select(khz, khz)?;
        self.voted = true;
        table.stage(id, khz).map_err(bus)?;
        table.publish().map_err(bus)?;
        Ok(point)
    }
    /// Wait for the remote value to reach a particular frequency.
    pub async fn wait_running(
        &self,
        table: &(impl StateTable + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        khz: u32,
        bound: Bound,
    ) -> Result<()> {
        self.check()?;
        let id = self.slot(table)?;
        wait::until(h, Wait::Rate, bound, || match table.remote(id) {
            Ok(v) if v == khz => Some(Ok(())),
            Ok(_) => None,
            Err(e) => Some(Err(bus(e))),
        })
        .await?
    }
    /// Clear an outstanding or inherited asynchronous vote, then notify.
    pub fn release(&mut self, table: &mut (impl StateTable + ?Sized)) -> Result<()> {
        let id = self.slot(table)?;
        self.voted = true;
        table.stage(id, 0).map_err(bus)?;
        table.publish().map_err(bus)?;
        self.voted = false;
        Ok(())
    }
    /// Detach without changing the firmware's normal rate or policy.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.voted {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
