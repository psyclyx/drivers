//! Requests to the always-on processor.
//!
//! linux: cnss2/power.c cnss_aop_set_vreg_param,
//! cnss_aop_ol_cpr_cfg_setup and cnss_aop_pdc_name_str.
use crate::{Fault, Invalid, Result};
use core::fmt::{self, Write};

/// Fixed size of a request on the channel, zero padded.
/// linux: CNSS_MBOX_MSG_MAX_LEN, BTPOWER_MBOX_MSG_MAX_LEN.
pub const SIZE: usize = 64;
/// Longest text that still ends in a zero byte.
pub const TEXT: usize = SIZE - 1;
/// Firmware reports at most this many PMU inputs.
/// linux: QMI_WLFW_PMU_PARAMS_MAX_V01.
pub const PINS: usize = 16;

/// Regulator voltages of the chip's sleep and wake sequences.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sequence {
    /// Voltage on wake.
    Up,
    /// Voltage on sleep.
    Down,
}

/// One formatted request.
#[derive(Clone, Copy)]
pub struct Message {
    bytes: [u8; SIZE],
    len: usize,
}
impl Write for Message {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let end = self.len + s.len();
        if end > TEXT {
            return Err(fmt::Error);
        }
        self.bytes[self.len..end].copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}
impl fmt::Debug for Message {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(self.as_str(), f)
    }
}
impl Message {
    /// Set a regulator's voltage in one sequence, in millivolts.
    pub fn voltage(domain: &str, regulator: &str, seq: Sequence, mv: u32) -> Result<Self> {
        let mut m = Self {
            bytes: [0; SIZE],
            len: 0,
        };
        let field = match seq {
            Sequence::Up => "upval",
            Sequence::Down => "dwnval",
        };
        write!(
            m,
            "{{class: wlan_pdc, ss: {domain}, res: {regulator}.v, {field}: {mv}}}"
        )
        .map_err(|_| Invalid::Message)?;
        Ok(m)
    }
    /// Request text.
    #[must_use]
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.bytes[..self.len]).unwrap_or_default()
    }
    /// Zero-padded wire form.
    #[must_use]
    pub const fn wire(&self) -> &[u8; SIZE] {
        &self.bytes
    }
}

/// Voltages firmware needs at one PMU input, in millivolts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PmuPin<'a> {
    /// Firmware's name of the input.
    pub name: &'a str,
    /// Active voltage, if reported.
    pub wake: Option<u32>,
    /// Sleep voltage, if reported.
    pub sleep: Option<u32>,
}

/// Millivolt corrections between PMU input and regulator output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Margins {
    /// Regulator step.
    pub step: u32,
    /// Headroom the regulator adds in automatic mode.
    pub headroom: u32,
    /// Supply path drop when awake.
    pub wake: u32,
    /// Supply path drop asleep.
    pub sleep: u32,
}
impl Margins {
    /// linux: CNSS_PMIC_VOLTAGE_STEP, CNSS_PMIC_AUTO_HEADROOM_DEFAULT,
    /// CNSS_IR_DROP_WAKE_DEFAULT and CNSS_IR_DROP_SLEEP_DEFAULT.
    pub const LINUX: Self = Self {
        step: 4,
        headroom: 16,
        wake: 30,
        sleep: 10,
    };
    /// Regulator setting for an input voltage. None on overflow, on a
    /// result of zero or on a zero step.
    #[must_use]
    pub const fn output(self, input: u32, drop: u32) -> Option<u32> {
        if self.step == 0 {
            return None;
        }
        let Some(rounded) = input.checked_next_multiple_of(self.step) else {
            return None;
        };
        let Some(raised) = rounded.checked_add(drop) else {
            return None;
        };
        match raised.checked_sub(self.headroom) {
            Some(0) | None => None,
            some => some,
        }
    }
}

/// Board wiring of PMU inputs, regulators and power domains.
#[derive(Debug, Clone, Copy)]
pub struct Regulators<'a> {
    /// PMU input name and the regulator behind it.
    pub pins: &'a [(&'a str, &'a str)],
    /// Regulator and its `ss` domain. An unlisted one is in `rf`.
    pub domains: &'a [(&'a str, &'a str)],
    /// Voltage corrections.
    pub margins: Margins,
}

/// Highest need of all inputs on one regulator, in millivolts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Target<'a> {
    /// Regulator resource name.
    pub regulator: &'a str,
    /// Wake sequence value.
    pub wake: Option<u32>,
    /// Sleep sequence value.
    pub sleep: Option<u32>,
}

impl<'a> Regulators<'a> {
    /// No wiring known: every pin is skipped.
    pub const NONE: Self = Self {
        pins: &[],
        domains: &[],
        margins: Margins::LINUX,
    };
    /// Power domain of a regulator.
    #[must_use]
    pub fn domain(&self, regulator: &str) -> &'a str {
        self.domains
            .iter()
            .find(|(name, _)| *name == regulator)
            .map_or("rf", |(_, domain)| domain)
    }
    /// Combine the needs of all wired inputs per regulator. Firmware may
    /// shorten a name, so a board name containing it matches.
    pub fn plan(&self, pins: &[PmuPin<'_>]) -> Result<[Option<Target<'a>>; PINS]> {
        let mut plan: [Option<Target<'a>>; PINS] = [None; PINS];
        for pin in pins {
            if pin.name.is_empty() || (pin.wake.is_none() && pin.sleep.is_none()) {
                continue;
            }
            let Some(&(_, regulator)) = self.pins.iter().find(|(name, _)| name.contains(pin.name))
            else {
                continue;
            };
            let scale = |input: Option<u32>, drop| match input {
                None => Ok(None),
                Some(v) => self.margins.output(v, drop).map(Some).ok_or(Fault::Voltage),
            };
            let wake = scale(pin.wake, self.margins.wake)?;
            let sleep = scale(pin.sleep, self.margins.sleep)?;
            let slot = plan
                .iter_mut()
                .find(|t| t.is_none_or(|t| t.regulator == regulator))
                .ok_or(Invalid::Plan)?;
            let old = slot.unwrap_or(Target {
                regulator,
                wake: None,
                sleep: None,
            });
            // None orders below every voltage.
            *slot = Some(Target {
                regulator,
                wake: old.wake.max(wake),
                sleep: old.sleep.max(sleep),
            });
        }
        Ok(plan)
    }
}
