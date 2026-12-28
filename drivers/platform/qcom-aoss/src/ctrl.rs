//! Handshake and messages. linux: drivers/soc/qcom/qcom_aoss.c.
use crate::{
    Error, Invalid, Result, Unsupported, Wait,
    regs::{
        DOWN, LOCAL_CHANNEL, LOCAL_CHANNEL_ACK, LOCAL_LINK, LOCAL_LINK_ACK, LOCAL_OFFSET,
        LOCAL_SIZE, MAGIC, MAILBOX, PROTOCOL, REMOTE_CHANNEL, REMOTE_CHANNEL_ACK, REMOTE_LINK,
        REMOTE_LINK_ACK, UP, VERSION,
    },
};
use hw::{
    Barrier, Bound, Diag, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{s, us},
    wait,
};
use qcom_ipcc::Doorbell;
use rpmh::aoss::{Aoss, LENGTH};

/// Platform description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Bytes of message RAM behind the mapping.
    pub size: usize,
    /// Bound for each answer. linux: HZ in every wait.
    pub answer: Bound,
}
impl Config {
    /// `power-controller@c300000` of SM8850.
    pub const SM8850: Self = Self {
        size: 0x400,
        answer: Bound::new(s(1), us(50)),
    };
}
/// Channel lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No access yet.
    New,
    /// Handshake under way, or left behind by a dropped call.
    Opening,
    /// Accepting messages.
    Open,
    /// Closed, or the handshake failed.
    Closed,
}
hw::staged! {
    State {
        New => Attached,
        Opening => Configured,
        Open => Running,
        Closed => Stopped,
    }
}

/// Bytes Linux hands over with every message. linux: QMP_MSG_LEN.
const BLOCK: usize = LENGTH + 1;

/// The mailbox. `B` is the mapping of the IPCC doorbell, `F` the barrier it
/// issues.
pub struct Controller<M, B, F> {
    m: M,
    bell: Doorbell<B>,
    fence: F,
    cfg: Config,
    state: State,
    // Message area towards the processor: its length word, and the bytes
    // sent with every message.
    area: usize,
    block: usize,
}
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
/// Bytes per message in an area of `size` bytes at `offset`, of `ram` bytes
/// in all.
pub(crate) const fn block(offset: u32, size: u32, ram: usize) -> Option<usize> {
    let (offset, size) = (offset as usize, size as usize);
    // The descriptor ends at 0x3c.
    if offset < 0x3c || offset % 4 != 0 || size < 8 || offset > ram || size > ram - offset {
        return None;
    }
    let room = (size - 4) & !3;
    Some(if room < BLOCK { room } else { BLOCK })
}
impl<M: Mmio, B: Mmio, F: Barrier> Controller<M, B, F> {
    /// Attach without an access.
    pub const fn new(m: M, bell: Doorbell<B>, fence: F, cfg: Config) -> Self {
        Self {
            m,
            bell,
            fence,
            cfg,
            state: State::New,
            area: 0,
            block: 0,
        }
    }
    /// Channel state.
    pub const fn state(&self) -> State {
        self.state
    }
    // The readback drains the message RAM writes before the doorbell.
    fn kick(&self) -> Result<()> {
        read(&self.m, MAGIC)?;
        self.bell.notify(&self.fence);
        Ok(())
    }
    async fn up<H: Sleep + Diag + ?Sized>(&self, h: &H, what: Wait, r: Reg<u32>) -> Result<()> {
        wait::until(h, what, self.cfg.answer, || match read(&self.m, r) {
            Ok(UP) => Some(Ok(())),
            Ok(_) => None,
            Err(e) => Some(Err(e)),
        })
        .await?
    }
    /// Open the channel. Also the way back after a deep sleep, a dropped
    /// call or [`Self::stop`]. linux: qmp_open.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let magic = read(&self.m, MAGIC)?;
        if magic != MAILBOX {
            return Err(Unsupported::Magic(magic).into());
        }
        let version = read(&self.m, VERSION)?;
        if version != PROTOCOL {
            return Err(Unsupported::Version(version).into());
        }
        let (offset, size) = (read(&self.m, LOCAL_OFFSET)?, read(&self.m, LOCAL_SIZE)?);
        self.block = block(offset, size, self.cfg.size).ok_or(Unsupported::Layout)?;
        self.area = offset as usize;
        enter(h, &mut self.state, State::Opening);
        let r = self.open(h).await;
        let next = if r.is_ok() {
            State::Open
        } else {
            State::Closed
        };
        enter(h, &mut self.state, next);
        r
    }
    async fn open<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        self.m.write(REMOTE_LINK_ACK, read(&self.m, REMOTE_LINK)?);
        self.m.write(LOCAL_LINK, UP);
        self.kick()?;
        let r = self.up(h, Wait::Link, LOCAL_LINK_ACK).await;
        if r.is_err() {
            self.m.write(LOCAL_LINK, DOWN);
            self.kick()?;
            return r;
        }
        self.m.write(LOCAL_CHANNEL, UP);
        self.kick()?;
        let mut r = self.up(h, Wait::Remote, REMOTE_CHANNEL).await;
        if r.is_ok() {
            self.m.write(REMOTE_CHANNEL_ACK, UP);
            self.kick()?;
            r = self.up(h, Wait::Channel, LOCAL_CHANNEL_ACK).await;
        }
        if r.is_err() {
            self.close()?;
        }
        r
    }
    // linux: qmp_close.
    fn close(&self) -> Result<()> {
        self.m.write(LOCAL_CHANNEL, DOWN);
        self.m.write(LOCAL_LINK, DOWN);
        self.kick()
    }
    /// Close the channel.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::New {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Closed);
        self.close()
    }
    /// The system enters a sleep in which the processor forgets the
    /// channel. Messages are refused until [`Self::start`].
    /// linux: aoss_qmp_mbox_suspend_noirq.
    pub fn suspend<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Open {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Closed);
        Ok(())
    }
    const fn length(&self) -> Reg<u32> {
        Reg::new(self.area)
    }
    // Wait until the processor has taken the message. Withdraw it if it
    // does not, as Linux does.
    async fn taken<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        let r = wait::until(h, Wait::Message, self.cfg.answer, || {
            match read(&self.m, self.length()) {
                Ok(0) => Some(Ok(())),
                Ok(_) => None,
                Err(e) => Some(Err(e)),
            }
        })
        .await;
        if r.is_err() {
            self.m.write(self.length(), 0);
        }
        r?
    }

    /// Send one message and wait until the processor has taken it. A
    /// message left by a dropped call goes first. linux: qmp_send.
    pub async fn message<H: Sleep + Diag + ?Sized>(&mut self, h: &H, text: &[u8]) -> Result<()> {
        if self.state != State::Open {
            return Err(Invalid::State.into());
        }
        if text.is_empty() || text.len() >= self.block || text.contains(&0) {
            return Err(Invalid::Message.into());
        }
        if read(&self.m, self.length())? != 0 {
            self.taken(h).await?;
        }
        for i in 0..self.block / 4 {
            let mut word = [0; 4];
            for (b, v) in word.iter_mut().zip(text.iter().skip(4 * i)) {
                *b = *v;
            }
            let at = Reg::new(self.area + 4 + 4 * i);
            self.m.write(at, u32::from_le_bytes(word));
        }
        self.m.write(self.length(), self.block as u32);
        self.kick()?;
        self.taken(h).await
    }
}
impl<M: Mmio, B: Mmio, F: Barrier> Aoss for Controller<M, B, F> {
    type Error = Error;
    async fn send<H: Sleep + Diag + ?Sized>(&mut self, h: &H, message: &[u8]) -> Result<()> {
        self.message(h, message).await
    }
}
