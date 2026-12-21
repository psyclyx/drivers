//! Manual mutual and self snapshots from the enabled report worker.
//! linux: syna_tcm2.c manual REPORT_RAW, REPORT_DELTA and
//! REPORT_BASELINE acquisition.
use crate::{
    Controller, Endpoint, Error, Fault, Info, Invalid, Result, State, Wait,
    dynamic::{Field, Report},
    transport::Link,
};
use hw::{Bound, Diag, Sleep, lifecycle::enter, wait::Paced};

/// Destination in the same ordering as a decoded [`crate::heatmap::Heatmap`].
/// Signed delta values keep their original two's complement bit patterns.
pub struct Samples<'a> {
    /// Column-major mutual cells.
    pub mutual: &'a mut [u16],
    /// Row channels, followed by columns.
    pub channels: &'a mut [u16],
}
fn sizes(rows: u16, cols: u16) -> Result<(usize, usize, usize)> {
    if rows == 0 || cols == 0 {
        return Err(Invalid::Output.into());
    }
    let (r, c) = (usize::from(rows), usize::from(cols));
    let cells = r * c;
    let channels = r + c;
    let bytes = cells
        .checked_add(channels)
        .and_then(|n| n.checked_mul(2))
        .ok_or(Invalid::Output)?;
    Ok((cells, channels, bytes))
}
impl Samples<'_> {
    fn size(&self, rows: u16, cols: u16) -> Result<usize> {
        let (cells, channels, n) = sizes(rows, cols)?;
        if self.mutual.len() < cells || self.channels.len() < channels {
            return Err(Invalid::Output.into());
        }
        Ok(n)
    }
    /// Check the complete report before writing either destination.
    pub fn decode(&mut self, rows: u16, cols: u16, data: &[u8]) -> Result<()> {
        if self.size(rows, cols)? != data.len() {
            return Err(Fault::Report.into());
        }
        let (r, c) = (usize::from(rows), usize::from(cols));
        let sample = |i: usize| u16::from_le_bytes([data[i * 2], data[i * 2 + 1]]);
        for x in 0..c {
            for y in 0..r {
                self.mutual[x * r + y] = sample(y * c + x);
            }
            self.channels[r + x] = sample(r * c + x);
        }
        for (y, channel) in self.channels[..r].iter_mut().enumerate() {
            *channel = sample(r * c + c + y);
        }
        Ok(())
    }
}

/// Select the uncompressed one-shot report and its deadline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request {
    /// Delta, raw or baseline.
    pub report: Report,
    /// Use [`crate::Timeouts::SENSOR`] for the reference defaults.
    pub timeout: Bound,
}
impl<E: Endpoint<B>, B: ?Sized, H: Sleep + Diag + ?Sized> Link<'_, E, B, H> {
    async fn measure(
        &mut self,
        buf: &mut [u8],
        info: Info,
        request: Request,
        mut samples: Samples<'_>,
    ) -> Result<()> {
        let tag = request.report as u8;
        let mut poll = Paced::start(self.h, Wait::Sensor, request.timeout);
        loop {
            let msg = self.report(buf).await?;
            if msg.code == tag {
                poll.ready(());
                return samples.decode(info.rows, info.cols, &buf[..msg.len]);
            }
            poll.not_yet(msg.code).await?;
        }
    }
    async fn capture(
        &mut self,
        buf: &mut [u8],
        info: Info,
        request: Request,
        samples: Samples<'_>,
    ) -> Result<()> {
        let tag = request.report as u8;
        let field = Field::DisableDoze as u8;
        if self.command(0x23, &[field], buf).await? < 2 {
            return Err(Fault::Packet.into());
        }
        let original = [field, buf[0], buf[1]];
        self.command(0x24, &[field, 1, 0], buf).await?;
        self.command(5, &[tag], buf).await?;
        let result = self.measure(buf, info, request, samples).await;
        if result.is_ok()
            || matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: Wait::Sensor,
                    ..
                } | Error::Device(Fault::Report))
            )
        {
            self.command(6, &[tag], buf).await?;
            self.command(0x24, &original, buf).await?;
        }
        result
    }
}

impl<E> Controller<E> {
    /// Request one full sample while ordinary input is quiesced. The
    /// selected report must initially be disabled. Intervening reports
    /// are consumed. Restore doze and disable the report on success,
    /// timeout or malformed samples. On any error or cancellation reset
    /// and resynchronize before resuming input.
    pub async fn capture<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        buf: &mut [u8],
        request: Request,
        samples: Samples<'_>,
    ) -> Result<()>
    where
        E: Endpoint<B>,
    {
        let info = self
            .info()
            .filter(|_| self.state == State::Running)
            .ok_or(Invalid::State)?;
        if !matches!(
            request.report,
            Report::Delta | Report::Raw | Report::Baseline
        ) {
            return Err(Invalid::Output.into());
        }
        if buf.len() < crate::ctrl::SCRATCH.max(samples.size(info.rows, info.cols)?) {
            return Err(Invalid::Buffer.into());
        }
        enter(h, &mut self.state, State::Handoff);
        let r = self.link(b, h).capture(buf, info, request, samples).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }
}
#[cfg(kani)]
#[kani::proof]
fn dimensions() {
    let (r, c): (u16, u16) = kani::any();
    if let Ok((cells, channels, n)) = sizes(r, c) {
        assert!(r != 0 && c != 0);
        assert_eq!(cells as u64, u64::from(r) * u64::from(c));
        assert_eq!(n / 2, cells + channels);
    }
}
