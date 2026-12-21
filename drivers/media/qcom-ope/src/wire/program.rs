//! Linux `cam_ope_dev_create_kmd_buf` and
//! `cam_ope_dev_create_kmd_buf_{batch,nrt}`. Bus register pairs are
//! emitted inline to avoid separate DMA allocations for each stripe.
use super::{Layout, Location, Stripe, Tuning};
use crate::regs as r;
use crate::{Invalid, Result, Unsupported};
use cdm::{Builder, Command, Composite};
use hw::Reg;

/// Composite register-update event, `OPE_WAIT_COMP_RUP`.
const RUP: u32 = 1;
/// Composite idle event, `OPE_WAIT_COMP_IDLE`.
const IDLE: u32 = 4;
/// Eight writes per output, seven per input, RD_SECURITY and GO.
const MAX_PAIRS: usize = 8 * 8 + 2 * 7 + 2;

fn event(op: Composite, bits: u32) -> Command<'static> {
    Command::Composite {
        op,
        id: 0,
        masks: [bits, 0],
    }
}

/// One input image split horizontally into as many as 48 stripes.
/// The processing parameters are issued in double-, single- and
/// stripe-buffered order.
#[derive(Debug, Clone, Copy)]
pub struct Frame<'a> {
    /// Global stripes in left-to-right order.
    pub stripes: &'a [Stripe<'a>],
    /// Double-buffered processing parameters.
    pub double: &'a [Tuning<'a>],
    /// Single-buffered processing parameters.
    pub single: &'a [Tuning<'a>],
}
impl<'a> Frame<'a> {
    /// No frame-global tuning writes.
    #[must_use]
    pub const fn new(stripes: &'a [Stripe<'a>]) -> Self {
        Self {
            stripes,
            double: &[],
            single: &[],
        }
    }

    /// Number of independently dispatchable groups for the requested
    /// non-real-time arbitration interval.
    pub fn groups(self, interval: u8) -> Result<usize> {
        if self.stripes.is_empty() || self.stripes.len() > 48 || !(1..=32).contains(&interval) {
            return Err(Invalid::Stripes.into());
        }
        Ok(self.stripes.len().div_ceil(usize::from(interval)))
    }

    /// Non-real-time work for one group. Submit groups in order and
    /// allow arbitration after each one. Frame-level parameters repeat
    /// at the beginning of each group.
    #[must_use]
    pub const fn group(self, interval: u8, index: usize) -> Work<'a> {
        Work::Group {
            frame: self,
            interval,
            index,
        }
    }

    pub(crate) fn direct(self, layout: Layout) -> Result<&'a Stripe<'a>> {
        let [stripe] = self.stripes else {
            return Err(Invalid::Stripes.into());
        };
        stripe.validate(layout)?;
        for p in self.double.iter().chain(self.single).chain(stripe.tuning) {
            if !matches!(p.command()?, Command::Continuous { .. }) {
                return Err(Unsupported::Dmi.into());
            }
        }
        Ok(stripe)
    }

    pub(crate) fn write(
        self,
        layout: Layout,
        stripe: &Stripe<'_>,
        mut set: impl FnMut(Reg<u32>, u32),
    ) {
        for p in self.double.iter().chain(self.single).chain(stripe.tuning) {
            if let Tuning::Registers { first, values } = p {
                let at = first.offset() as usize - r::PP_BANK.offset;
                for (i, &value) in values.iter().enumerate() {
                    set(r::PP_BANK.at(at / 4 + i, 4), value);
                }
            }
        }
        stripe.registers(layout, Location::Full, Some((1, 1)), set);
    }
}

/// One CDM submission bounded by an idle barrier.
#[derive(Debug, Clone, Copy)]
pub enum Work<'a> {
    /// One to sixteen frames of at most 32 stripes each.
    Batch(&'a [Frame<'a>]),
    /// Up to 32 stripes selected from a frame of at most 48 stripes.
    Group {
        /// Whole image. Location metadata uses global indices.
        frame: Frame<'a>,
        /// Arbitration interval in stripes.
        interval: u8,
        /// Zero-based arbitration group.
        index: usize,
    },
}

impl Work<'_> {
    /// Completion subsampling for one arbitration group. Reject overlong
    /// groups before constructing the 32-bit pattern.
    pub fn sampling(count: usize) -> Result<(u32, u32)> {
        if !(1..=32).contains(&count) {
            return Err(Invalid::Stripes.into());
        }
        Ok((count as u32, 1u32 << (count - 1)))
    }

    fn group_commands(
        frame: Frame<'_>,
        layout: Layout,
        first: usize,
        count: usize,
        emit: &mut impl FnMut(Command<'_>) -> Result<()>,
    ) -> Result<()> {
        let sampling = Self::sampling(count)?;
        for p in frame.double.iter().chain(frame.single) {
            emit(p.command()?)?;
        }
        for i in first..first + count {
            let stripe = &frame.stripes[i];
            stripe.validate(layout)?;
            let position = Location::at(i, frame.stripes.len())?;
            for p in stripe.tuning {
                emit(p.command()?)?;
            }
            let mut pairs = [[0; 2]; MAX_PAIRS];
            let mut n = 0;
            stripe.registers(
                layout,
                position,
                (i == first).then_some(sampling),
                |reg, value| {
                    pairs[n] = [reg.offset as u32, value];
                    n += 1;
                },
            );
            emit(Command::Random(&pairs[..n]))?;
            emit(event(Composite::Wait, RUP))?;
        }
        Ok(())
    }

    fn commands(
        self,
        layout: Layout,
        base: Option<u32>,
        mut emit: impl FnMut(Command<'_>) -> Result<()>,
    ) -> Result<()> {
        if let Some(addr) = base {
            if addr
                .checked_add(r::WM_PATTERN.at(7, 0x100).offset as u32)
                .is_none_or(|v| v >= 0x0100_0000)
            {
                return Err(Invalid::Command.into());
            }
            emit(Command::Base(addr))?;
        }
        emit(event(Composite::Clear, IDLE | RUP))?;
        match self {
            Self::Batch(frames) => {
                if !(1..=16).contains(&frames.len()) {
                    return Err(Invalid::Batch.into());
                }
                for (i, &frame) in frames.iter().enumerate() {
                    if i != 0 {
                        emit(event(Composite::PrefetchDisable, IDLE))?;
                    }
                    Self::group_commands(frame, layout, 0, frame.stripes.len(), &mut emit)?;
                }
            }
            Self::Group {
                frame,
                interval,
                index,
            } => {
                if index >= frame.groups(interval)? {
                    return Err(Invalid::Stripes.into());
                }
                let interval = usize::from(interval);
                let first = interval * index;
                let count = interval.min(frame.stripes.len() - first);
                Self::group_commands(frame, layout, first, count, &mut emit)?;
            }
        }
        emit(event(Composite::Wait, IDLE))
    }

    /// Preflight all rectangles, tuning spans and dispatcher commands.
    /// The optional base selects the camera-relative dispatcher aperture.
    pub fn words(self, layout: Layout, base: Option<u32>) -> Result<usize> {
        let mut total = 0usize;
        self.commands(layout, base, |c| {
            total = total
                .checked_add(c.words().map_err(|_| Invalid::Command)?)
                .ok_or(Invalid::Command)?;
            Ok(())
        })?;
        Ok(total)
    }
    /// Emit an entire list, leaving the destination unchanged on error.
    pub fn encode(self, layout: Layout, base: Option<u32>, dst: &mut [u32]) -> Result<usize> {
        let n = self.words(layout, base)?;
        if n > dst.len() {
            return Err(Invalid::Capacity(n).into());
        }
        let mut builder = Builder::new(dst);
        self.commands(layout, base, |c| {
            builder.push(c).map_err(|_| Invalid::Command.into())
        })?;
        Ok(builder.len())
    }
}
