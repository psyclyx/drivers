//! SWRM frame timing and command packing. linux: swr-mstr-ctrl.c
//! swrm_get_ssp_period, swrm_get_clk_div_rate and swrm_get_packed_reg_val.
use crate::{
    Error, Invalid, Result,
    error::CLOCK,
    regs::{Command, FrameControl, PortControl},
};
use soundwire::{Endpoint, Frame, Number, Schedule, wire::BROADCAST};

/// Input clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Clock {
    /// 9.6 MHz.
    Mhz9p6 = 9_600_000,
    /// 12.288 MHz.
    Mhz12p288 = 12_288_000,
    /// 11.2896 MHz.
    Native = 11_289_600,
}

impl Clock {
    /// Synchronization frequency, in hertz.
    pub const fn sync_hz(self) -> u32 {
        match self {
            Self::Native => 3675,
            _ => 4000,
        }
    }
    /// Default number of rows for this clock.
    pub const fn rows(self) -> u16 {
        match self {
            Self::Mhz9p6 => 50,
            _ => 64,
        }
    }
    /// Linux's three operating points for the 48 kHz family. The
    /// native clock is not divided. An idle bus uses the full clock.
    pub const fn bus_hz(self, aggregate: u32) -> Result<u32> {
        let input = self as u32;
        if aggregate > input {
            return Err(CLOCK);
        }
        if aggregate == 0 || matches!(self, Self::Native) {
            return Ok(input);
        }
        if aggregate <= input / 16 {
            Ok(input / 16)
        } else if aggregate <= input / 2 {
            Ok(input / 2)
        } else {
            Ok(input)
        }
    }
    /// Linux frame dimensions for the given aggregate bit rate.
    /// Here zero means idle. Use [`Self::schedule`] or [`Self::layout`]
    /// for active, fixed-clock paths without dynamic votes.
    pub fn shape(self, aggregate: u32) -> Result<Frame> {
        self.frame_for(aggregate, aggregate != 0)
    }
    pub(crate) fn frame_for(self, aggregate: u32, active: bool) -> Result<Frame> {
        let bus = self.bus_hz(aggregate)?;
        let columns = if !active || bus == (self as u32) / 16 {
            2
        } else {
            16
        };
        Frame::new(self.rows(), columns).ok_or(CLOCK)
    }
    /// Encode an integer synchronization period and power-of-two
    /// input divider without disturbing reserved bits.
    pub const fn control(
        self,
        clock_hz: u32,
        frame: Frame,
        old: FrameControl,
    ) -> Result<FrameControl> {
        let input = self as u32;
        if clock_hz == 0 || !input.is_multiple_of(clock_hz) {
            return Err(CLOCK);
        }
        let divider = input / clock_hz;
        if divider > 32 || !divider.is_power_of_two() {
            return Err(CLOCK);
        }
        let denominator = frame.bits() as u32 * self.sync_hz();
        let bits = clock_hz * 2;
        let period = bits / denominator;
        if period == 0 || period > 256 || !bits.is_multiple_of(denominator) {
            return Err(CLOCK);
        }
        let shape = frame.encode() as u32;
        Ok(old
            .with(FrameControl::COL, shape & 7)
            .with(FrameControl::ROW, shape >> 3)
            .with(FrameControl::CLK_DIV, divider.trailing_zeros())
            .with(FrameControl::SSP_PERIOD, period - 1))
    }
    /// Return a checked Linux-shaped schedule for an aggregate bit rate.
    pub fn schedule(self, aggregate: u32, paths: &[soundwire::Path]) -> Result<Schedule<'_>> {
        Schedule::new(
            self.bus_hz(aggregate)?,
            self.frame_for(aggregate, !paths.is_empty() || aggregate != 0)?,
            paths,
        )
        .map_err(|_| Error::Invalid(Invalid::Config))
    }
}
/// Pack a data port's low interval byte, offsets and channel enables.
pub fn port_control(endpoint: Endpoint) -> Result<PortControl> {
    let t = endpoint.timing;
    let interval = t.interval_code().ok_or(Error::Invalid(Invalid::Port))?;
    Ok(PortControl(0)
        .with(PortControl::INTERVAL, u32::from(interval & 255))
        .with(PortControl::OFFSET1, u32::from(t.offset))
        .with(PortControl::OFFSET2, u32::from(t.offset2.unwrap_or(0)))
        .with(PortControl::EN_CHAN, u32::from(endpoint.channels)))
}
/// Next ordinary command identifier. 15 belongs to special commands.
pub const fn next_tag(tag: u8) -> u8 {
    if tag < 14 { tag + 1 } else { 0 }
}
/// Pack a byte write or a one-byte read request. A special identifier
/// is legal only on broadcast writes.
pub const fn command(device: u8, reg: u16, tag: u8, write: Option<u8>) -> Result<Command> {
    if device == BROADCAST {
        if write.is_none() || tag > 15 {
            return Err(Error::Invalid(Invalid::Command));
        }
    } else if Number::new(device).is_none() || tag >= 15 {
        return Err(Error::Invalid(Invalid::Command));
    }
    let data = match write {
        Some(v) => v,
        None => 1,
    };
    Ok(Command(0)
        .with(Command::REG, reg as u32)
        .with(Command::ID, tag as u32)
        .with(Command::DEVICE, device as u32)
        .with(Command::DATA, data as u32))
}
