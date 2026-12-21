//! ASM matrix mixer and stream-router clocks.
//! linux: q6asm_send_mtmx_strtr_window, q6asm_get_session_time_v2,
//! q6asm_send_mtmx_strtr_render_mode, q6asm_send_mtmx_strtr_clk_rec_mode
//! and q6asm_send_mtmx_strtr_enable_adjust_session_clock.
use super::Stream;
use crate::{
    Command, Direction, Encoded, Error, Reply, Result,
    wire::{Writer, get32, get64},
};

/// Set a matrix or router parameter.
pub const SET: u32 = 0x0001_0dce;
/// Query a matrix or router parameter.
pub const GET: u32 = 0x0001_0dcf;
/// GET response.
pub const RESPONSE: u32 = 0x0001_0dd0;
/// Audio and video synchronization module.
pub const AVSYNC: u32 = 0x0001_0dc6;
/// Session time v3.
pub const TIME: u32 = 0x0001_2f0b;
/// Hold threshold.
pub const WINDOW_START: u32 = 0x0001_0dd1;
/// Drop threshold.
pub const WINDOW_END: u32 = 0x0001_0dd2;
/// Rendering clock.
pub const RENDER: u32 = 0x0001_2f0d;
/// Clock recovery policy.
pub const RECOVERY: u32 = 0x0001_2f0e;
/// Enable smooth clock adjustment.
pub const SMOOTH: u32 = 0x0001_3217;

/// Receive-side AV synchronization parameter. Window values are signed microseconds of session time minus packet timestamp, with 1 ms hardware granularity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Setting {
    /// Hold earlier buffers.
    Start(i64),
    /// Drop later buffers.
    End(i64),
    /// Use the local system time clock instead of the device rate.
    Local(bool),
    /// Enable automatic rate matching.
    Recover(bool),
    /// Interpolate or drop samples for clock adjustments. Set before run.
    Smooth(bool),
}

impl Setting {
    fn parameter(self) -> (u32, u32, u64) {
        match self {
            Self::Start(n) => (WINDOW_START, 8, n.cast_unsigned()),
            Self::End(n) => (WINDOW_END, 8, n.cast_unsigned()),
            Self::Local(b) => (RENDER, 4, u64::from(b)),
            Self::Recover(b) => (RECOVERY, 4, u64::from(b)),
            Self::Smooth(b) => (SMOOTH, 4, u64::from(b)),
        }
    }
}

/// Set one parameter in-band on an output matrix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Control {
    /// Stream identifier.
    pub stream: Stream,
    /// Parameter to set.
    pub setting: Setting,
}

impl Command for Control {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        let (id, size, value) = self.setting.parameter();
        w.zero(12)?;
        w.u32(12 + size)?;
        w.u32(0)?;
        w.u32(AVSYNC)?;
        w.u32(id)?;
        w.u32(size)?;
        // q6asm sends the entire fixed-size union even for a four-byte flag.
        w.u64(value)?;
        Ok(self.stream.command(SET, Reply::Basic, &w))
    }
}

/// Read session time v3 from either routing direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Read {
    /// Stream identifier.
    pub stream: Stream,
    /// Selected matrix.
    pub direction: Direction,
}

impl Command for Read {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        w.zero(12)?;
        w.u32(u32::from(self.direction == Direction::Capture))?;
        w.u32(AVSYNC)?;
        w.u32(TIME)?;
        w.u32(40)?;
        Ok(self.stream.command(GET, Reply::Service(RESPONSE), &w))
    }
}

/// Simultaneous ASM matrix time sample. Values are in microseconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clock {
    /// Signed session time, including possible negative startup values.
    pub session: i64,
    /// Absolute render time for the same sample.
    pub render: u64,
    /// Last processed buffer timestamp.
    pub timestamp: u64,
    /// Bit 31 verbatim. The ABI calls a set bit valid, while q6asm.c warns when it is set.
    pub timestamp_flag: bool,
}

impl Clock {
    /// Decode the full response including DSP status and the v1 parameter
    /// header. A nonzero DSP status terminates processing before the data.
    pub fn parse(b: &[u8]) -> Result<core::result::Result<Self, u32>> {
        let status = get32(b, 0)?;
        if status != 0 {
            return Ok(Err(status));
        }
        if b.len() != 44 || get32(b, 12)? != 28 {
            return Err(Error::Length);
        }
        if get32(b, 4)? != AVSYNC || get32(b, 8)? != TIME {
            return Err(Error::Field);
        }
        let flags = get32(b, 40)?;
        if flags & 0x7fff_ffff != 0 {
            return Err(Error::Field);
        }
        Ok(Ok(Self {
            session: get64(b, 16)?.cast_signed(),
            render: get64(b, 24)?,
            timestamp: get64(b, 32)?,
            timestamp_flag: flags != 0,
        }))
    }
}

#[cfg(kani)]
#[kani::proof]
fn signed_window() {
    let n: i64 = kani::any();
    let start: bool = kani::any();
    let setting = if start {
        Setting::Start(n)
    } else {
        Setting::End(n)
    };
    let mut b = [0xff; 40];
    let c = Control {
        stream: Stream::new(1, 1).unwrap(),
        setting,
    };
    assert_eq!(c.encode(&mut b).unwrap().len, 40);
    assert_eq!(
        get32(&b, 24).unwrap(),
        if start { WINDOW_START } else { WINDOW_END }
    );
    assert_eq!(get64(&b, 32).unwrap().cast_signed(), n);
}
