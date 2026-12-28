//! Enable, tuning and role sequence.
use crate::{Error, Fault, Invalid, Result, Tune, Wait, error::bus};
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::us, wait::Paced};
use spmi::{Peripheral, Spmi};

const REVISION1: u8 = 0;
const RPTR_STATUS: u8 = 0x08;
const RPTR_OK: u8 = 0x80;
const EN_CTL1: u8 = 0x46;
const RPTR_EN: u8 = 0x80;
const FORCE_EN_5: u8 = 0xe8;
const FORCE_VAL_5: u8 = 0xed;
const CLK_19P2M_EN: u8 = 0x40;

/// Wait limits.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// Time for the OK status.
    pub ready: Bound,
}
impl Timeouts {
    /// linux: eusb2_repeater_init, five looks 10 to 20 us apart.
    pub const LINUX: Self = Self {
        ready: Bound::new(us(100), us(20)),
    };
}
/// Role of the USB port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// The phone is the peripheral.
    Device,
    /// The phone is the host.
    Host,
}
/// Board settings.
#[derive(Clone, Copy, Debug)]
pub struct Config<'a> {
    /// SPMI peripheral.
    pub page: Peripheral,
    /// `qcom,param-override-seq`.
    pub device: &'a [Tune],
    /// `qcom,host-param-override-seq`. With OPLUS_FEATURE_CHG_BASIC, as on
    /// the OnePlus 15, a host gets this list only. Other kernels write it
    /// after the device list, so join the two there.
    pub host: &'a [Tune],
    /// Wait limits.
    pub timeouts: Timeouts,
}
/// Repeater lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No transfers yet.
    Attached,
    /// Enabling and tuning. A dropped start leaves this state.
    Starting,
    /// Set up for a role.
    Running,
    /// Disabled.
    Stopped,
    /// Start or stop again.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Configured,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Result of a start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Started {
    /// REVISION1.
    pub revision: u8,
    /// The repeater reported OK in time. Linux logs a missing report and
    /// goes on, because the PHY can still bring the link up.
    pub ready: bool,
}
/// One repeater.
pub struct Controller<'a> {
    cfg: Config<'a>,
    state: State,
}
impl<'a> Controller<'a> {
    /// Attach without a transfer.
    #[must_use]
    pub const fn new(cfg: Config<'a>) -> Self {
        Self {
            cfg,
            state: State::Attached,
        }
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    async fn field<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        register: u8,
        mask: u8,
        value: u8,
    ) -> Result<()> {
        if self
            .cfg
            .page
            .update_checked(b, h, register, mask, value)
            .await
            .map_err(bus)?
        {
            Ok(())
        } else {
            Err(Fault::Latch(register).into())
        }
    }
    async fn program<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        role: Role,
    ) -> Result<Started> {
        let page = self.cfg.page;
        let revision = page.byte(b, h, REVISION1).await.map_err(bus)?;
        self.field(b, h, EN_CTL1, RPTR_EN, RPTR_EN).await?;
        let (tunes, clock) = match role {
            Role::Device => (self.cfg.device, 0),
            Role::Host => (self.cfg.host, CLK_19P2M_EN),
        };
        for t in tunes {
            page.write(b, h, t.register(), &[t.value()])
                .await
                .map_err(bus)?;
            let got = page.byte(b, h, t.register()).await.map_err(bus)?;
            if got != t.value() {
                return Err(Fault::Latch(t.register()).into());
            }
        }
        // A host keeps the 19.2 MHz clock on, so that the repeater takes
        // CM.Lx while already in Lx. The supplies are shared and the block
        // has no reset, so a device must turn that off again.
        self.field(b, h, FORCE_EN_5, CLK_19P2M_EN, clock).await?;
        self.field(b, h, FORCE_VAL_5, CLK_19P2M_EN, clock).await?;
        let mut wait = Paced::start(h, Wait::Ready, self.cfg.timeouts.ready);
        loop {
            let status = page.byte(b, h, RPTR_STATUS).await.map_err(bus)?;
            if status & RPTR_OK != 0 {
                wait.ready(());
                return Ok(Started {
                    revision,
                    ready: true,
                });
            }
            match wait.not_yet(status).await.map_err(Error::from) {
                Ok(()) => {}
                Err(Error::Timeout { .. }) => {
                    return Ok(Started {
                        revision,
                        ready: false,
                    });
                }
                Err(e) => return Err(e),
            }
        }
    }
    /// Enable the repeater and set it up for a role. Also use this to
    /// change the role. linux: eusb2_repeater_reset, eusb2_repeater_init.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        role: Role,
    ) -> Result<Started> {
        enter(h, &mut self.state, State::Starting);
        let result = self.program(b, h, role).await;
        let next = if result.is_ok() {
            State::Running
        } else {
            State::Failed
        };
        enter(h, &mut self.state, next);
        result
    }
    /// Disable the repeater. The tuning registers keep their values.
    /// linux: eusb2_repeater_reset.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state == State::Attached {
            return Err(Invalid::State.into());
        }
        let result = self.field(b, h, EN_CTL1, RPTR_EN, 0).await;
        let next = if result.is_ok() {
            State::Stopped
        } else {
            State::Failed
        };
        enter(h, &mut self.state, next);
        result
    }
}
