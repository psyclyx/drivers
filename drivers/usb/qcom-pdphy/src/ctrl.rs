//! Bounded QPNP PD worker. linux: drivers/usb/pd/qpnp-pdphy.c.
use crate::{
    Error, Fault, Filter, Invalid, Irq, Report, Result, Tx, Unsupported, Wait,
    error::bus,
    regs::{
        BIST_MODE, EN_CONTROL, FRAME_FILTER, MSG_CONFIG, RX_ACKNOWLEDGE, RX_BUFFER, RX_SIZE,
        RX_STATUS, TX_BUFFER_DATA, TX_BUFFER_HDR, TX_CONTROL, TX_SIZE,
    },
    wire,
};
use core::time::Duration;
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
use spmi::{Peripheral, Spmi};
use usb_pd::{Frame, MAX_MESSAGE, Message, Reset, Roles};

/// Timing for the PHY and host worker.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// tReceiverResponse.
    pub message: Bound,
    /// tHardResetComplete.
    pub signal: Bound,
    /// TX_CONTROL low time.
    pub clear: Duration,
    /// BIST_MODE low time.
    pub bist: Duration,
}
impl Timeouts {
    /// linux: pd_phy_write, pd_phy_signal, pd_phy_bist_mode.
    pub const LINUX: Self = Self {
        message: Bound::new(ms(15), us(100)),
        signal: Bound::new(ms(5), us(100)),
        clear: us(2),
        bist: us(5),
    };
}
/// Caller-selected SPMI page and deadlines.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// USB_PDPHY.
    pub page: Peripheral,
    /// Hardware timing.
    pub timeouts: Timeouts,
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No hardware access.
    Attached,
    /// Taking the PHY out of reset.
    Starting,
    /// Enabled.
    Running,
    /// Hard reset has disabled reception.
    Reset,
    /// PHY disabled.
    Stopped,
    /// Reinitialize before further traffic.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Reset => Reset,
        Stopped => Stopped,
        Failed => Failed,
    }
}
#[derive(Clone, Copy)]
enum Pending {
    Message,
    Signal(Reset),
}
impl Pending {
    fn signal(self) -> bool {
        matches!(self, Self::Signal(_))
    }
}
/// Owner of the two windows and single transmitter.
pub struct Controller {
    cfg: Config,
    state: State,
    pending: Option<Pending>,
}
impl Controller {
    /// No bus traffic.
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            state: State::Attached,
            pending: None,
        }
    }
    /// Present lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// True until an interrupt, timeout or shutdown retires the request.
    pub const fn busy(&self) -> bool {
        self.pending.is_some()
    }
    fn active(&self) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }
    fn idle(&self) -> Result<()> {
        if self.busy() {
            return Err(Error::Invalid(Invalid::Busy));
        }
        Ok(())
    }
    async fn byte<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
    ) -> Result<u8> {
        self.cfg.page.byte(b, h, r).await.map_err(bus)
    }
    async fn write<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
        v: u8,
    ) -> Result<()> {
        self.cfg.page.write(b, h, r, &[v]).await.map_err(bus)
    }
    async fn roles<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: Roles,
    ) -> Result<()> {
        self.cfg
            .page
            .update(b, h, MSG_CONFIG, 15, wire::config(r))
            .await
            .map_err(bus)
    }
    /// Enable the PHY and hand the receive token to hardware.
    /// Use PD 2.0 until the partner's revision is known.
    /// linux: pd_phy_open.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        roles: Roles,
        filter: Filter,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Starting);
        self.pending = None;
        let result = async {
            self.roles(b, h, roles).await?;
            self.write(b, h, EN_CONTROL, 0).await?;
            self.write(b, h, BIST_MODE, 0).await?;
            self.write(b, h, TX_CONTROL, 0).await?;
            self.write(b, h, EN_CONTROL, 1).await?;
            self.write(b, h, FRAME_FILTER, filter.bits()).await?;
            self.write(b, h, RX_ACKNOWLEDGE, 0).await
        }
        .await;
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
    /// Set automatic GoodCRC roles, protocol revision and receive filters.
    pub async fn configure<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        roles: Roles,
        filter: Filter,
    ) -> Result<()> {
        if self.state != State::Reset {
            self.active()?;
        }
        self.idle()?;
        self.roles(b, h, roles).await?;
        self.write(b, h, FRAME_FILTER, filter.bits()).await?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    async fn check_rx<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.byte(b, h, RX_ACKNOWLEDGE).await? & 1 != 0 {
            return Err(Error::Invalid(Invalid::Pending));
        }
        Ok(())
    }
    /// Load a packet or signal then assert the trigger. Recheck ownership
    /// after filling the buffer in case an incoming message won the race.
    /// linux: pd_phy_write, pd_phy_signal.
    pub async fn submit<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        tx: Tx,
    ) -> Result<()> {
        self.active()?;
        self.idle()?;
        let control = tx.control()?;
        let pending = match tx {
            Tx::Signal(reset) => Pending::Signal(reset),
            Tx::Message(f) => {
                self.check_rx(b, h).await?;
                let bytes = f.message.bytes();
                self.cfg
                    .page
                    .write(b, h, TX_BUFFER_HDR, &bytes[..2])
                    .await
                    .map_err(bus)?;
                for (i, chunk) in bytes[2..].chunks(8).enumerate() {
                    self.cfg
                        .page
                        .write(b, h, TX_BUFFER_DATA + (i * 8) as u8, chunk)
                        .await
                        .map_err(bus)?;
                }
                self.write(b, h, TX_SIZE, (bytes.len() - 1) as u8).await?;
                Pending::Message
            }
        };
        self.write(b, h, TX_CONTROL, 0).await?;
        hw::wait::delay(h, self.cfg.timeouts.clear).await;
        if !pending.signal() {
            self.check_rx(b, h).await?;
        }
        self.pending = Some(pending);
        if let Err(e) = self.write(b, h, TX_CONTROL, control).await {
            self.pending = None;
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        Ok(())
    }
    /// Resolve any terminal event and block subsequent traffic on hard reset.
    /// linux: pdphy_msg_tx_irq and pdphy_sig_{rx,tx}_irq_thread.
    pub async fn on_irq<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        irq: Irq,
    ) -> Result<Report> {
        self.active()?;
        let completion = self.pending.and_then(|p| irq.completion(p.signal()));
        let mut hard = irq.signal();
        if hard {
            let tag = self.byte(b, h, RX_STATUS).await? & 7;
            if tag != 0 {
                return Err(Error::Unsupported(Unsupported::Signal(tag)));
            }
        }
        if completion.is_some()
            && let Some(Pending::Signal(reset)) = self.pending
        {
            self.write(b, h, BIST_MODE, 0).await?;
            self.write(b, h, TX_CONTROL, 0).await?;
            hard |= reset == Reset::Hard;
        }
        if hard {
            self.write(b, h, FRAME_FILTER, 0).await?;
            self.write(b, h, RX_ACKNOWLEDGE, 0).await?;
            enter(h, &mut self.state, State::Reset);
        }
        if completion.is_some() {
            self.pending = None;
        }
        Ok(Report {
            irq,
            completion,
            hard_reset: hard,
        })
    }
    /// Bounded convenience form. `take` drains newly latched IRQ bits
    /// from the parent's queue. Unrelated causes are returned as well.
    pub async fn send<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        tx: Tx,
        mut take: impl FnMut() -> Irq,
    ) -> Result<Report> {
        self.submit(b, h, tx).await?;
        self.finish(b, h, &mut |_: &mut B| Ok(take())).await
    }
    /// Wait for a submitted operation while lending the shared bus to
    /// the parent arbiter. A received signal preempts packet delivery.
    pub(crate) async fn finish<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        take: &mut impl crate::policy::Interrupts<B>,
    ) -> Result<Report> {
        let signal = self.pending.ok_or(Invalid::State)?.signal();
        let (label, bound) = if signal {
            (Wait::Signal, self.cfg.timeouts.signal)
        } else {
            (Wait::Transmit, self.cfg.timeouts.message)
        };
        let mut irq = Irq(0);
        let mut poll = wait::Paced::start(h, label, bound);
        loop {
            irq.0 |= take.take(b, h).await.map_err(crate::policy::interrupt)?.0;
            if irq.completion(signal).is_some() {
                poll.ready(());
                break;
            }
            if irq.fast_swap() {
                // A PHY FRS indication demands an immediate policy
                // response, even if the prior packet lost arbitration.
                self.write(b, h, TX_CONTROL, 0).await?;
                self.pending = None;
                poll.ready(());
                break;
            }
            if let Err(e) = poll.not_yet(irq.0).await {
                self.pending = None;
                enter(h, &mut self.state, State::Failed);
                self.write(b, h, TX_CONTROL, 0).await?;
                return Err(e.into());
            }
        }
        self.on_irq(b, h, irq).await
    }
    async fn read_frame<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Frame> {
        let size = self.byte(b, h, RX_SIZE).await?;
        let len = usize::from(size) + 1;
        if !(2..=MAX_MESSAGE).contains(&len) {
            return Err(Error::Device(Fault::Size(size)));
        }
        let target = wire::target(self.byte(b, h, RX_STATUS).await? & 7)?;
        let mut bytes = [0; MAX_MESSAGE];
        for (i, chunk) in bytes[..len].chunks_mut(8).enumerate() {
            self.cfg
                .page
                .read(b, h, RX_BUFFER + (i * 8) as u8, chunk)
                .await
                .map_err(bus)?;
        }
        let message = Message::parse(&bytes[..len]).map_err(|e| Error::Device(Fault::Packet(e)))?;
        Ok(Frame { target, message })
    }
    /// Take the token once. Always release a bad frame so that the next
    /// message can arrive. A bus error leaves the frame for retry.
    /// linux: pdphy_msg_rx_irq.
    pub async fn receive<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Option<Frame>> {
        self.active()?;
        if self.byte(b, h, RX_ACKNOWLEDGE).await? & 1 == 0 {
            return Ok(None);
        }
        let result = self.read_frame(b, h).await;
        if !matches!(result, Err(Error::Gone | Error::Device(Fault::Bus(_)))) {
            self.write(b, h, RX_ACKNOWLEDGE, 0).await?;
        }
        result.map(Some)
    }
    /// Explicit test mode entry, authorized by the caller. Mask message
    /// reception on the parent during test data mode (8).
    /// linux: pd_phy_bist_mode.
    pub async fn bist<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: Option<u8>,
    ) -> Result<()> {
        self.active()?;
        self.idle()?;
        if mode.is_some_and(|m| m > 15) {
            return Err(Error::Invalid(Invalid::Mode));
        }
        self.write(b, h, BIST_MODE, 0).await?;
        if let Some(m) = mode {
            hw::wait::delay(h, self.cfg.timeouts.bist).await;
            self.write(b, h, BIST_MODE, 0x80 | m).await?;
        }
        Ok(())
    }
    /// Disable the PHY before removing its supply. linux: pd_phy_close.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.pending = None;
        let result = async {
            self.write(b, h, BIST_MODE, 0).await?;
            self.write(b, h, TX_CONTROL, 0).await?;
            self.write(b, h, EN_CONTROL, 0).await
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        result
    }
}
