//! Loaded five-volt input qualification.
//!
//! linux: qpnp-smb5.c, oplus_chg_set_input_current and smbchg_rerun_aicl.
//! The two intermediate loads are probes. A source which tolerates
//! 1.35 A has not necessarily qualified for continuous use at 1.5 A.
//! Keep the negotiated ceiling in force throughout the measurement.
//! On collapse suspend the path and require a fresh source decision.
//!
//! The caller serializes collapse IRQ processing with the transaction,
//! supplies calibrated VBUS conversions and owns any independent loads.
//! Do not use for PD, high-voltage charging or USB data ports.
use crate::{
    Adapter, Charger, Controller, Error, Fault, Input, Invalid, Result,
    error::bus,
    io::{adc as conversion, checked, expect},
    regs::{AICL_OPTIONS, CMD_IL, OTG, USB_LIMIT, USB_OPTIONS_1},
};
use adc::{Voltage, Window};
use charger::Pack;
use core::time::Duration;
use hw::{Diag, Sleep, time::ms, wait::delay};
use spmi::Spmi;

// (test current, fallback index). 1.35 A and 1.75 A are transient.
const STEPS: [(u16, usize); 9] = [
    (300, 0),
    (500, 1),
    (900, 1),
    (1200, 2),
    (1350, 2),
    (1500, 2),
    (1750, 3),
    (2000, 5),
    (3000, 7),
];

/// Load settling and automatic limit reset times.
#[derive(Clone, Copy, Debug)]
pub struct Timing {
    /// 300, 500, 900, 1200, 1350, 1500, 1750, 2000 and 3000 mA.
    pub settle: [Duration; 9],
    /// Minimum hold after installing the selected current.
    pub reset: Duration,
}
impl Timing {
    /// linux: oplus_chg_set_input_current, smbchg_rerun_aicl.
    pub const LINUX: Self = Self {
        settle: [
            ms(0),
            ms(90),
            ms(90),
            ms(90),
            ms(130),
            ms(120),
            ms(120),
            ms(90),
            ms(90),
        ],
        reset: ms(50),
    };
}

/// Caller-approved DCP budget for the primary path only.
#[derive(Clone, Copy, Debug)]
pub struct Request {
    /// Fresh sample used to select the droop threshold.
    pub pack: Pack,
    /// Requested steady current. Rounded down to a continuous step.
    pub target_ma: u16,
    /// Maximum permitted load, including test steps.
    pub ceiling_ma: u16,
    /// Absolute allowed VBUS range, including transient droop.
    pub vbus: Window,
    /// Time to wait after each load.
    pub timing: Timing,
}
/// Settled current and first failed step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Qualified {
    /// Current installed in the override register.
    pub current_ma: u16,
    /// First weak step and the corresponding measured microvolts.
    pub droop: Option<(u16, u32)>,
}

struct Schedule {
    target: usize,
    last: usize,
}
impl Schedule {
    fn new(ma: u16, ceiling: u16) -> Result<Self> {
        if ma < STEPS[0].0 || ma > ceiling {
            return Err(Invalid::Limit.into());
        }
        let target = match ma {
            ..500 => 0,
            500..900 => 1,
            900..1200 => 2,
            1200..1500 => 3,
            1500..2000 => 5,
            2000..3000 => 7,
            _ => 8,
        };
        // Linux tests 1500 even for a 1200 target. Never exceed
        // authorization to do so. The 1750 probe precedes 2000.
        let last = if target == 3 {
            match ceiling {
                ..1350 => 3,
                1350..1500 => 4,
                _ => 5,
            }
        } else {
            target
        };
        Ok(Self { target, last })
    }

    fn first(&self) -> usize {
        self.last.min(1)
    }
    fn finish(&self, i: usize, uv: u32, point: u32) -> Option<Qualified> {
        if uv < point {
            return Some(Qualified {
                current_ma: STEPS[STEPS[i].1].0,
                droop: Some((STEPS[i].0, uv)),
            });
        }
        (i == self.last).then_some(Qualified {
            current_ma: STEPS[self.target].0,
            droop: None,
        })
    }
}

impl Request {
    fn validate(self, cap: u16) -> Result<Schedule> {
        if self.ceiling_ma > cap {
            return Err(Invalid::Limit.into());
        }
        let (low, high) = self.vbus.limits();
        if self.pack.voltage_uv == 0
            || !(4_000_000..=5_000_000).contains(&low)
            || !(5_000_000..=5_500_000).contains(&high)
        {
            return Err(Invalid::Range.into());
        }
        Schedule::new(self.target_ma, self.ceiling_ma)
    }

    fn point(self) -> u32 {
        if self.pack.voltage_uv / 1000 > 4100 {
            4_550_000
        } else {
            4_500_000
        }
    }

    async fn sample<B: ?Sized, A: Voltage<B> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        adc: &mut A,
        channel: A::Channel,
    ) -> Result<u32> {
        let uv = adc.microvolts(b, h, channel).await.map_err(conversion)?;
        if !self.vbus.contains(uv) {
            return Err(Fault::Voltage(uv).into());
        }
        Ok(uv)
    }
}

impl Controller {
    pub(crate) async fn check_dcp<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let p = self.cfg.pages;
        self.check_sink(b, h).await?;
        let status = self.read_status(b, h).await?;
        status.check()?;
        if !status.usb()
            || status.aicl & 0x40 != 0
            || p.usb.byte(b, h, CMD_IL).await.map_err(bus)? & 1 != 0
        {
            return Err(Fault::Input(status.path).into());
        }
        if p.dcdc.byte(b, h, OTG).await.map_err(bus)? & 1 != 0 {
            return Err(Invalid::Conflict.into());
        }
        if self.read_adapter(b, h).await? != Adapter::Bc(Charger::Dcp)
            || p.usb.byte(b, h, USB_OPTIONS_1).await.map_err(bus)? & 0x6c != 8
        {
            return Err(Fault::Adapter.into());
        }
        Ok(())
    }

    /// Test the existing dedicated 5 V input, using the caller's ADC and
    /// shared SPMI bus. Leaves the selected current in high-current mode.
    /// Reject invalid budgets or ineligible ports before the first write.
    /// After interruption or a device error in the sweep, finish
    /// [`Self::stop`] before starting again. The caller must separately
    /// recover an interrupted ADC conversion.
    pub async fn qualify<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized, A: Voltage<B> + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        adc: &mut A,
        channel: A::Channel,
        request: Request,
    ) -> Result<Qualified> {
        let usb = self.independent()?.usb;
        let schedule = request.validate(self.cfg.cap.usb_ma)?;
        self.check_dcp(b, h).await?;
        request.sample(b, h, adc, channel).await?;
        self.check_dcp(b, h).await?;
        let options = usb.byte(b, h, AICL_OPTIONS).await.map_err(bus)?;
        self.begin_sweep(h, options);
        let result = async {
            for i in schedule.first()..=schedule.last {
                let ma = STEPS[i].0;
                self.set_limit(b, h, Input::Current(ma)).await?;
                if i == schedule.first() {
                    // Do not expose a stale higher ceiling to the source.
                    checked(b, h, usb, AICL_OPTIONS, 4, 0).await?;
                }
                delay(h, request.timing.settle[i]).await;
                let uv = request.sample(b, h, adc, channel).await?;
                self.check_dcp(b, h).await?;
                expect(b, h, usb, USB_LIMIT, 255, (ma / 50) as u8).await?;
                if let Some(choice) = schedule.finish(i, uv, request.point()) {
                    if choice.current_ma != ma {
                        self.set_limit(b, h, Input::Current(choice.current_ma))
                            .await?;
                    }
                    delay(h, request.timing.reset).await;
                    let settled = request.sample(b, h, adc, channel).await?;
                    if settled < request.point() && choice.current_ma > 500 {
                        return Err(Fault::Voltage(settled).into());
                    }
                    self.check_dcp(b, h).await?;
                    expect(b, h, usb, USB_LIMIT, 255, (choice.current_ma / 50) as u8).await?;
                    self.restore_aicl(b, h).await?;
                    return Ok(choice);
                }
            }
            Err(Invalid::State.into())
        }
        .await;
        match result {
            Ok(choice) => {
                self.end_sweep(h);
                Ok(choice)
            }
            Err(Error::Gone) => Err(Error::Gone),
            Err(e) => {
                if self.halt_input(b, h, false).await == Err(Error::Gone) {
                    return Err(Error::Gone);
                }
                Err(e)
            }
        }
    }
}

#[cfg(kani)]
#[kani::proof]
fn current_never_exceeds_authority() {
    let target = kani::any();
    let ceiling = kani::any();
    let Ok(s) = Schedule::new(target, ceiling) else {
        return;
    };
    let i: usize = kani::any();
    kani::assume(i >= s.first() && i <= s.last);
    assert!(STEPS[i].0 <= ceiling);
    if let Some(v) = s.finish(i, kani::any(), 4_500_000) {
        assert!(v.current_ma <= target);
        assert!(v.current_ma <= STEPS[i].0);
        assert!(v.current_ma >= 300);
        assert!(v.current_ma.is_multiple_of(50));
    } else {
        assert!(i < s.last);
    }
}
