//! Current of the AMOLED panel, sampled by the firmware of PMD802x.
//! linux: drivers/hwmon/qti_amoled_ecm.c.
use crate::{Fault, Invalid, Result, State, Unsupported, error::bus, read, set};
use hw::{Diag, Sleep, lifecycle::enter, time::ms, wait::delay};
use spmi::{Peripheral, Spmi};

const SUBTYPE: u8 = 0x05;
const PMD802X: u8 = 7;
const STATUS: u8 = 0x50;
const CLEAR: u8 = 0x51;
const POSITIONS: [u8; 3] = [0x52, 0x53, 0x61];
const MODE: u8 = 0x54;
const FRAMES: u8 = 0x55;
const INTERRUPTS: u8 = 0x5f;
const WRITES: u8 = 0x60;
const ALL: u8 = 7;
const ABORT: u8 = 4;
/// Last sample of a page.
pub const LAST: u8 = 0xbf;
/// First sample of each page.
pub const FIRST: [u8; 3] = [0x6c, 0x46, 0x46];
/// Linux multiplies the mean PMD802x code by this and calls it
/// milliamperes. linux: get_ecm_gain.
pub const GAIN: u32 = 50;
/// linux: ecm_reset_config.
const RESET: [(u8, u8); 10] = [
    (0x48, 0),
    (0x49, 0),
    (0x4d, 1),
    (0x4e, 0),
    (0x4f, 0),
    (STATUS, 0),
    (POSITIONS[0], FIRST[0]),
    (POSITIONS[1], FIRST[1]),
    (POSITIONS[2], FIRST[2]),
    (MODE, 0),
];

/// When the firmware samples.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Until `stop`.
    Continuous,
    /// For a number of frames.
    Frames(u16),
}
/// Samples of one page.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Batch {
    /// Sum of the codes.
    pub sum: u32,
    /// Number of samples.
    pub count: u16,
}
impl Batch {
    /// Both batches together.
    #[must_use]
    pub const fn join(self, other: Self) -> Self {
        Self {
            sum: self.sum.saturating_add(other.sum),
            count: self.count.saturating_add(other.count),
        }
    }
    /// Mean current in the unit of Linux, see [`GAIN`].
    #[must_use]
    pub const fn mean(self) -> Option<u32> {
        if self.count == 0 {
            return None;
        }
        Some((self.sum as u64 * GAIN as u64 / self.count as u64) as u32)
    }
}
/// What an interrupt brought.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// Samples of the page.
    pub batch: Batch,
    /// The firmware gave up. Call `stop`.
    pub aborted: bool,
}
/// Samples between the start of a page and the last written position.
pub fn count(page: usize, position: u8) -> Result<usize> {
    let first = *FIRST.get(page).ok_or(Invalid::Page(page as u8))?;
    if position < first || position > LAST {
        return Err(Fault::Position(position).into());
    }
    Ok(usize::from(position - first) + 1)
}
/// The panel current record. Its supply and its three pages are on
/// different SPMI buses of the OnePlus 15.
pub struct Panel {
    supply: Peripheral,
    pages: [Peripheral; 3],
    state: State,
}
impl Panel {
    /// The `reg` page and `amoled-ecm-sdam0` to 2. No transfer.
    #[must_use]
    pub const fn new(supply: Peripheral, pages: [Peripheral; 3]) -> Self {
        Self {
            supply,
            pages,
            state: State::New,
        }
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Identify the supply on its own bus. Call once before `start`.
    /// linux: qti_amoled_ecm_probe.
    pub async fn identify<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        match self.supply.byte(b, h, SUBTYPE).await.map_err(bus)? {
            PMD802X => Ok(()),
            other => Err(Unsupported::Subtype(other).into()),
        }
    }
    /// Reset the record and start to sample. The panel must be on.
    /// linux: amoled_ecm_enable, ecm_reset_sdam_config.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: Mode,
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        if mode == Mode::Frames(0) {
            return Err(Invalid::Frames.into());
        }
        enter(h, &mut self.state, State::Changing);
        let page = self.pages[0];
        let mut select = 0;
        if let Mode::Frames(frames) = mode {
            let [low, high] = frames.to_le_bytes();
            set(b, h, page, FRAMES, low).await?;
            set(b, h, page, FRAMES + 1, high).await?;
            select = 1;
        }
        for (register, value) in RESET {
            set(b, h, page, register, value).await?;
        }
        page.write(b, h, CLEAR, &[0xff]).await.map_err(bus)?;
        set(b, h, page, INTERRUPTS, ALL).await?;
        set(b, h, page, WRITES, ALL).await?;
        delay(h, ms(10)).await;
        set(b, h, page, MODE, select).await?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Take the samples of a page on its interrupt. The firmware does not
    /// overwrite the page meanwhile. After an error or a dropped call only
    /// `stop` is accepted.
    /// linux: sdam_full_irq_handler, get_ecm_cumulative.
    pub async fn collect<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        index: usize,
    ) -> Result<Event> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let samples = *self.pages.get(index).ok_or(Invalid::Page(index as u8))?;
        let page = self.pages[0];
        let status = page.byte(b, h, STATUS).await.map_err(bus)?;
        let position = page.byte(b, h, POSITIONS[index]).await.map_err(bus)?;
        let count = count(index, position)?;
        enter(h, &mut self.state, State::Changing);
        let overwrite = 0x10 << index;
        let writes = page.byte(b, h, WRITES).await.map_err(bus)?;
        set(b, h, page, WRITES, writes & !overwrite).await?;
        let mut raw = [0; (LAST - FIRST[1]) as usize + 1];
        let raw = &mut raw[..count];
        read(b, h, samples, FIRST[index], raw).await?;
        set(b, h, page, WRITES, writes | overwrite).await?;
        page.write(b, h, CLEAR, &[8 << index]).await.map_err(bus)?;
        enter(h, &mut self.state, State::Running);
        Ok(Event {
            batch: Batch {
                sum: raw.iter().map(|&code| u32::from(code)).sum(),
                count: count as u16,
            },
            aborted: status & ABORT != 0,
        })
    }
    /// Stop sampling, also after a failed or dropped call. Call before the
    /// panel turns off. linux: amoled_ecm_disable.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::New {
            enter(h, &mut self.state, State::Changing);
            set(b, h, self.pages[0], WRITES, 0).await?;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
