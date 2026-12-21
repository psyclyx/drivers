//! Optional MAX77759 PMIC companion. This command goes to a separate
//! MAXQ target. Never send it to the TCPCI address or to MAX77779.
//! linux: `max77759_maxq.c`, maxq_issue_opcode_command and
//! maxq_query_contaminant, `max777x9_contaminant.c`,
//! max777x9_maxq_detect_contaminant.
use crate::{
    Condition, Error, Fault, Invalid, Result, Wait,
    connector::{Channels, Raw},
    error::bus,
};
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
use i2c::{Addr, Client, I2c};

/// First outgoing mailbox byte.
pub const OUTPUT: u8 = 0x81;
/// Write zero after a short request.
pub const COMMIT: u8 = 0xa1;
/// First reply byte.
pub const INPUT: u8 = 0xb1;
/// CHECK_CC_AND_SBU.
pub const CLASSIFY: u8 = 0x85;

/// Request bytes in AP_DATAOUT order, excluding the address.
pub const fn request(raw: Raw) -> [u8; 9] {
    let both = matches!(raw.channels, Channels::All);
    [
        CLASSIFY,
        raw.channels as u8,
        (both && raw.flags[0] & 2 != 0) as u8,
        (both && raw.flags[1] & 0x20 != 0) as u8,
        0,
        if both { raw.cc[0] } else { 0 },
        if both { raw.cc[1] } else { 0 },
        raw.sbu[0],
        raw.sbu[1],
    ]
}
/// Validated classification. A reply never releases a physical gate by itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Response {
    /// Companion decision.
    pub condition: Condition,
    /// CC threshold code.
    pub cc: u8,
    /// SBU threshold code.
    pub sbu: u8,
}
impl Response {
    /// Validate the response before inspecting its result.
    pub fn parse([opcode, kind, status, cc, sbu]: [u8; 5], channels: Channels) -> Result<Self> {
        if opcode != CLASSIFY || channels as u8 != kind {
            return Err(Fault::Reply.into());
        }
        let condition = match status {
            0 => Condition::Clear,
            1 => Condition::Contaminant,
            2 => Condition::Floating,
            3 => Condition::Sink,
            _ => return Err(Fault::Reply.into()),
        };
        Ok(Self { condition, cc, sbu })
    }
}
/// One outstanding request. The PMIC has no transaction ID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Mailbox idle, with previous PMIC IRQ drained.
    Idle,
    /// Writing the request or strobe, completion uncertain.
    Posting,
    /// Awaiting a fresh completion from the PMIC IRQ handler.
    Waiting,
    /// Reply readable without taking another IRQ.
    Reading,
    /// Bad response. Reset the companion before another request.
    Failed,
}
hw::staged! {
    State{
        Idle=>Running,
        Posting=>Handoff,
        Waiting=>Configured,
        Reading=>Configured,
        Failed=>Failed,
    }
}
/// Timing for the IRQ-driven companion.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// MAXQ_REPLY_TIMEOUT_MS.
    pub reply: Bound,
}
impl Timeouts {
    /// linux: maxq_wait_for_response_locked.
    pub const LINUX: Self = Self {
        reply: Bound::new(ms(200), us(500)),
    };
}
/// Isolated MAX77759 companion mailbox. Serialize with all other PMIC
/// commands. Drain previous completions before constructing this owner.
pub struct Mailbox {
    client: Client,
    timeouts: Timeouts,
    state: State,
    channels: Channels,
}
impl Mailbox {
    /// Bind a firmware-ready MAXQ I²C target.
    pub const fn new(addr: Addr, timeouts: Timeouts) -> Self {
        Self {
            client: Client::new(addr),
            timeouts,
            state: State::Idle,
            channels: Channels::All,
        }
    }
    /// Current mailbox phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Post a request. If interrupted in Posting, reset the companion
    /// and drain its IRQ before binding a new mailbox.
    pub async fn begin<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        raw: Raw,
    ) -> Result<()> {
        if self.state != State::Idle {
            return Err(Invalid::Busy.into());
        }
        let mut bytes = [0; 10];
        bytes[0] = OUTPUT;
        bytes[1..].copy_from_slice(&request(raw));
        self.channels = raw.channels;
        enter(h, &mut self.state, State::Posting);
        self.client.send(b, h, &bytes).await.map_err(bus)?;
        self.client.write_reg8(b, h, COMMIT, 0).await.map_err(bus)?;
        enter(h, &mut self.state, State::Waiting);
        Ok(())
    }
    /// Complete a pending request. `take` consumes only the fresh PMIC
    /// MAXQ completion flag. Retry after a timeout to accept a late
    /// completion, or after an interrupted reply read to retry that read.
    pub async fn finish<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mut take: impl FnMut() -> bool,
    ) -> Result<Response> {
        if self.state == State::Waiting {
            wait::until(h, Wait::Maxq, self.timeouts.reply, || take().then_some(())).await?;
            enter(h, &mut self.state, State::Reading);
        }
        if self.state != State::Reading {
            return Err(Error::Invalid(Invalid::State));
        }
        let mut bytes = [0; 5];
        self.client
            .write_read(b, h, &[INPUT], &mut bytes)
            .await
            .map_err(bus)?;
        let reply = Response::parse(bytes, self.channels);
        enter(
            h,
            &mut self.state,
            if reply.is_ok() {
                State::Idle
            } else {
                State::Failed
            },
        );
        reply
    }
}
