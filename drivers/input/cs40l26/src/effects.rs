//! Effect preparation and execution. linux: cs40l26_input_init,
//! cs40l26_vibe_start_worker, cs40l26_sine_upload, cs40l26_owt_upload,
//! cs40l26_map_gpi_to_haptic and cs40l26-sysfs.c calibration controls.
use crate::{
    Controller, Error, Fault, Invalid, Result, Revision, State, Unsupported,
    ctrl::{BAD_CONTROL, BAD_STATE, Runtime, live, mailbox, set},
    error::image,
    regs::{DSP1_XMEM_UNPACKED24_0, GLOBAL_SAMPLE_RATE},
    wave,
    wire::{
        self, CALIBRATION,
        algorithm::{BUZZGEN, DVL, F0_EST, SVC, VIBEGEN},
    },
};
use cirrus_dsp::{Coefficients, Space, Transport};
use hw::{Diag, Sleep, lifecycle::enter, wait::delay};
const BAD: Error = Error::Invalid(Invalid::Effect);
pub(crate) const STOP: u32 = 0x0500_0000;
/// Waveform by bank and zero-based index.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wave {
    /// Resident waveform, 0 to 38.
    Rom(u8),
    /// Loaded RAM wavetable.
    Ram(u8),
    /// Open wavetable, indices shift down after deletion.
    Open(u8),
    /// Host-prepared buzz generator slot, 0 to 4.
    Buzz(u8),
}

impl Wave {
    /// Encode a trigger. RAM and open-table counts still need verification
    /// against the running firmware.
    pub const fn command(self) -> Option<u32> {
        match self {
            Self::Rom(i) if i < wave::ROM_COUNT => Some(0x0180_0000 | i as u32),
            Self::Ram(i) if i < 128 => Some(0x0100_0000 | i as u32),
            Self::Open(i) if i < 17 => Some(0x0140_0000 | i as u32),
            Self::Buzz(i) if i < 5 => Some(0x0180_0081 + i as u32),
            _ => None,
        }
    }
    /// Event-handler encoding for GP1.
    pub const fn mapping(self) -> Option<u32> {
        let Some(cmd) = self.command() else {
            return None;
        };
        Some(
            cmd & 255
                | match self {
                    Self::Rom(_) => 0,
                    Self::Ram(_) | Self::Buzz(_) => 1 << 8,
                    Self::Open(_) => (1 << 8) | (1 << 16),
                },
        )
    }
    /// Translate a retained effect after deleting an open-table entry.
    pub const fn after_delete(self, removed: u8) -> Option<Self> {
        match self {
            Self::Open(i) if i == removed => None,
            Self::Open(i) if i > removed => Some(Self::Open(i - 1)),
            _ => Some(self),
        }
    }
}
/// Replay request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Effect {
    /// Source waveform.
    pub wave: Wave,
    /// Host duration cap, zero for native duration.
    pub duration_ms: u16,
    /// Invert drive polarity.
    pub inverted: bool,
}

/// Buzz generator parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sine {
    /// Oscillation period, 4 to 10 ms.
    pub period_ms: u8,
    /// Amplitude in firmware units.
    pub level: u8,
    /// Length rounded up to 4 ms quanta.
    pub duration_ms: u16,
}

impl Sine {
    /// Buzz duration, frequency in Hz and magnitude.
    pub const fn codes(self) -> Option<[u32; 3]> {
        if self.period_ms < 4 || self.period_ms > 10 || self.duration_ms == 0 {
            return None;
        }
        Some([
            (self.duration_ms as u32).div_ceil(4),
            1000 / self.period_ms as u32,
            self.level as u32,
        ])
    }
}
/// GP1 trigger.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Edge {
    /// Press.
    Press = 0,
    /// Release.
    Release = 1,
}

/// Calibration command payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Calibration {
    /// Estimate F0 and Q.
    Resonance = 1,
    /// Estimate DC resistance.
    Resistance = 2,
    /// SVC inductance estimate.
    Inductance = 4,
    /// Calculate DVL PEQ coefficients.
    Equalizer = 8,
    /// Characterize load.
    Load = 16,
}

/// Q9.14 F0 to Q1.23 normalized frequency for the DVL algorithm.
pub const fn normalize(raw: u32, rate: u32) -> Option<u32> {
    if raw < 0x000c_8000 || raw > 0x007f_c000 || !matches!(rate, 48_000 | 96_000) {
        return None;
    }
    Some((raw << 9) / rate)
}
const BUZZ: [[&[u8]; 3]; 5] = [
    [
        b"BUZZ_EFFECTS2_BUZZ_DURATION",
        b"BUZZ_EFFECTS2_BUZZ_FREQ",
        b"BUZZ_EFFECTS2_BUZZ_LEVEL",
    ],
    [
        b"BUZZ_EFFECTS3_BUZZ_DURATION",
        b"BUZZ_EFFECTS3_BUZZ_FREQ",
        b"BUZZ_EFFECTS3_BUZZ_LEVEL",
    ],
    [
        b"BUZZ_EFFECTS4_BUZZ_DURATION",
        b"BUZZ_EFFECTS4_BUZZ_FREQ",
        b"BUZZ_EFFECTS4_BUZZ_LEVEL",
    ],
    [
        b"BUZZ_EFFECTS5_BUZZ_DURATION",
        b"BUZZ_EFFECTS5_BUZZ_FREQ",
        b"BUZZ_EFFECTS5_BUZZ_LEVEL",
    ],
    [
        b"BUZZ_EFFECTS6_BUZZ_DURATION",
        b"BUZZ_EFFECTS6_BUZZ_FREQ",
        b"BUZZ_EFFECTS6_BUZZ_LEVEL",
    ],
];

async fn count<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    rt: Runtime<'_>,
    open: bool,
) -> Result<u8> {
    let name: &[u8] = if open {
        b"OWT_NUM_OF_WAVES_XM"
    } else {
        b"NUM_OF_WAVES"
    };
    let n = live(io.read(h, rt.program.reg(VIBEGEN, name)?).await?)?;
    if n > if open { 17 } else { 128 } {
        return Err(Error::Device(Fault::Count(n)));
    }
    Ok(n as u8)
}
/// Live open-table occupancy in the DSP's unpacked representation.
/// Refresh after each upload, deletion, reset or table replacement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OpenSpace {
    /// Entries currently available for playback.
    pub entries: u8,
    /// Bytes required by [`Controller::read_open`].
    pub used_bytes: usize,
    /// Remaining bytes including the header of the next waveform.
    pub free_bytes: usize,
}
impl OpenSpace {
    /// The hardware also limits the number of open-table triggers.
    pub const fn fits(self, bytes: usize) -> bool {
        self.entries < 17 && bytes > 0 && bytes.is_multiple_of(4) && bytes <= self.free_bytes
    }
}

struct OpenRegion {
    base: Option<cirrus_dsp::Register>,
    space: OpenSpace,
}
async fn open_region<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    rt: Runtime<'_>,
) -> Result<OpenRegion> {
    let entries = count(io, h, rt, true).await?;
    let p = rt.program;
    let base = live(io.read(h, p.reg(VIBEGEN, b"OWT_BASE_XM")?).await?)?;
    let next = live(io.read(h, p.reg(VIBEGEN, b"OWT_NEXT_XM")?).await?)?;
    let free = live(io.read(h, p.reg(VIBEGEN, b"OWT_SIZE_XM")?).await?)?;
    let used = next.checked_sub(base).ok_or(BAD_CONTROL)?;
    if entries != 0 && used == 0 {
        return Err(BAD_CONTROL);
    }
    let words = used.checked_add(free).ok_or(BAD_CONTROL)?;
    let base = if words == 0 {
        None
    } else {
        Some(p.span(VIBEGEN, b"WAVE_XM_TABLE", base, words)?)
    };
    // The whole span fits the 8192-word X RAM window.
    let space = OpenSpace {
        entries,
        used_bytes: used as usize * 4,
        free_bytes: free as usize * 4,
    };
    Ok(OpenRegion { base, space })
}
async fn verify<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    rt: Runtime<'_>,
    buzz: u8,
    wave: Wave,
) -> Result<u32> {
    let cmd = wave.command().ok_or(BAD)?;
    match wave {
        Wave::Ram(i) if i >= count(io, h, rt, false).await? => Err(BAD),
        Wave::Open(i) if i >= count(io, h, rt, true).await? => Err(BAD),
        Wave::Buzz(i) if buzz & (1 << i) == 0 => Err(BAD),
        _ => Ok(cmd),
    }
}
impl Controller<'_> {
    /// Active command-port waveform, including playback awaiting completion.
    pub const fn playing(&self) -> Option<Wave> {
        self.playing
    }
    /// An event-triggered waveform is active.
    pub const fn gpio_playing(&self) -> bool {
        self.gpio_playing
    }
    /// Host gain percentage before any ASP scaling.
    /// Last committed request, even if the subsequent write was interrupted.
    pub const fn gain_percent(&self) -> u8 {
        self.gain
    }
    /// A live gain write has not been verified. Retry [Self::gain] before
    /// starting an effect. Stopping and servicing events remain possible.
    pub const fn gain_pending(&self) -> bool {
        self.gain_pending
    }
    pub(crate) async fn set_gain<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
        rt: Runtime<'_>,
        percent: u8,
        asp: bool,
    ) -> Result<()> {
        if percent > 100 {
            return Err(BAD);
        }
        let effective = if asp && self.part.ok_or(BAD_STATE)?.revision != Revision::B2 {
            (u16::from(percent) * u16::from(self.cfg.asp_scale) / 100) as u8
        } else {
            percent
        };
        let v = u32::from(wire::attenuation(effective).ok_or(BAD)?);
        set(io, h, rt.gain, v).await
    }
    /// Set source gain from 0 (mute) to 100 percent.
    pub async fn gain<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        percent: u8,
    ) -> Result<()> {
        let rt = self.active()?;
        if percent > 100 {
            return Err(BAD);
        }
        self.gain_pending = true;
        self.set_gain(io, h, rt, percent, self.state == State::Streaming)
            .await?;
        self.gain = percent;
        self.gain_pending = false;
        Ok(())
    }
    /// Program one of the five user buzz slots. Unmap a GP1 binding
    /// before reusing its slot.
    pub async fn sine<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        slot: u8,
        sine: Sine,
    ) -> Result<Wave> {
        let rt = self.ready()?;
        let wave = Wave::Buzz(slot);
        if self.gpio.contains(&Some(wave)) {
            return Err(Error::Invalid(Invalid::Mapping));
        }
        let names = BUZZ.get(usize::from(slot)).ok_or(BAD)?;
        let codes = sine.codes().ok_or(BAD)?;
        let [duration, freq, level] = names.map(|name| rt.program.reg(BUZZGEN, name));
        let regs = [duration?, freq?, level?];
        self.buzz &= !(1 << slot);
        for (r, value) in regs.into_iter().zip(codes) {
            set(io, h, r, value).await?;
        }
        self.buzz |= 1 << slot;
        Ok(wave)
    }
    /// Return the loaded RAM and open-table counts, respectively.
    pub async fn counts<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<(u8, u8)> {
        let rt = self.active()?;
        Ok((
            count(io, h, rt, false).await?,
            count(io, h, rt, true).await?,
        ))
    }
    /// Fetch the resident waveform directory and data. Use
    /// [`wave::Table::rom`] to inspect the result.
    pub async fn read_rom<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
        bytes: &mut [u8],
    ) -> Result<()> {
        self.active()?;
        if bytes.len() != wave::ROM_BYTES {
            return Err(Error::Invalid(Invalid::Space));
        }
        let pointer = self.part.ok_or(BAD_STATE)?.rom().vibegen;
        let base = live(io.read(h, pointer).await?)? as usize;
        let end = base.checked_add(wave::ROM_BYTES / 4).ok_or(BAD_CONTROL)?;
        // HALO X RAM is followed by a 6142-word X ROM window.
        if end > 8192 + 6142 {
            return Err(BAD_CONTROL);
        }
        io.read_block(h, DSP1_XMEM_UNPACKED24_0.at(base, 4), bytes)
            .await
    }
    /// Locate a complete RAM table in one WMDR tuning block, using the
    /// running firmware's algorithm map. Use the same file supplied at boot
    /// or to [`Controller::replace_table`]. Later overlays must leave the table intact.
    pub fn ram_table<'a>(&self, file: Coefficients<'a>, space: Space) -> Result<wave::Table<'a>> {
        let p = self.active()?.program;
        let name = match space {
            Space::X => b"WAVE_XM_TABLE",
            Space::Y => b"WAVE_YM_TABLE",
            _ => return Err(BAD_CONTROL),
        };
        p.dir.validate(file).map_err(image)?;
        let layout = p.dir.layout();
        let symbol = p
            .dir
            .symbol(p.metadata, VIBEGEN, space, name)
            .map_err(image)?;
        let alg = p.dir.algorithm(VIBEGEN).map_err(image)?;
        let mut found = None;
        for result in file.blocks() {
            let block = result.map_err(image)?;
            if block.space != space || (block.id ^ VIBEGEN) & layout.id_mask() != 0 {
                continue;
            }
            if alg.block(layout, block).map_err(image)? == symbol.register {
                if found.is_some() {
                    return Err(BAD_CONTROL);
                }
                found = Some(block.bytes);
            }
        }
        wave::Table::ram(found.ok_or(BAD_CONTROL)?)
    }
    /// Fetch checked free space and trigger occupancy before composing
    /// a waveform or choosing a scratch buffer.
    pub async fn open_space<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<OpenSpace> {
        Ok(open_region(io, h, self.active()?).await?.space)
    }
    /// Fetch a bounded snapshot of the live open table for inspection
    /// or SVC braking times. The snapshot becomes stale on upload, deletion
    /// or firmware reset. A short buffer has no effect on the device.
    pub async fn read_open<'b, T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
        bytes: &'b mut [u8],
    ) -> Result<wave::Open<'b>> {
        let region = open_region(io, h, self.active()?).await?;
        let count = region.space.entries;
        if region.space.used_bytes == 0 {
            return wave::Open::parse(&[], count);
        }
        let reg = region.base.ok_or(BAD_CONTROL)?;
        let out = bytes
            .get_mut(..region.space.used_bytes)
            .ok_or(Error::Invalid(Invalid::Space))?;
        io.read_block(h, reg, out).await?;
        if out.as_chunks::<4>().0.contains(&[255; 4]) {
            return Err(Error::Gone);
        }
        wave::Open::parse(out, count)
    }
    /// Upload a complete type-10 or type-12 waveform and check the
    /// firmware count after the push. Caller retains the returned index.
    pub async fn upload<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        bytes: &[u8],
    ) -> Result<Wave> {
        let rt = self.ready()?;
        wave::validate(bytes)?;
        let region = open_region(io, h, rt).await?;
        if !region.space.fits(bytes.len()) {
            return Err(Error::Invalid(Invalid::Space));
        }
        let before = region.space.entries;
        let reg = region
            .base
            .ok_or(BAD_CONTROL)?
            .at(region.space.used_bytes / 4, 4);
        io.write_block(h, reg, bytes).await?;
        // The staging area is unreferenced until OWT_PUSH. Never
        // publish a partial envelope after a silent bus write loss.
        if let Some(bad) = io.mismatch(h, reg, Space::X, bytes).await? {
            return Err(Error::Device(Fault::Readback(bad.offset)));
        }
        enter(h, &mut self.state, State::Starting);
        let r = async {
            mailbox(io, h, 0x0300_0008, self.cfg.timeouts.mailbox).await?;
            let after = count(io, h, rt, true).await?;
            if after != before + 1 {
                return Err(Error::Device(Fault::Count(u32::from(after))));
            }
            Ok(Wave::Open(before))
        }
        .await;
        self.finish(h, State::Ready, r)
    }
    /// Erase an open-table waveform. Later entries move down by one.
    /// Clear affected GP1 bindings first. Update other host references
    /// with [`Wave::after_delete`].
    pub async fn erase<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        index: u8,
    ) -> Result<()> {
        let rt = self.ready()?;
        if self
            .gpio
            .iter()
            .any(|w| matches!(w,Some(Wave::Open(i)) if *i>=index))
        {
            return Err(Error::Invalid(Invalid::Mapping));
        }
        let before = count(io, h, rt, true).await?;
        if index >= before {
            return Err(BAD);
        }
        enter(h, &mut self.state, State::Starting);
        let r = async {
            mailbox(
                io,
                h,
                0x0d00_0000 | u32::from(index),
                self.cfg.timeouts.mailbox,
            )
            .await?;
            let after = count(io, h, rt, true).await?;
            if after != before - 1 {
                return Err(Error::Device(Fault::Count(u32::from(after))));
            }
            Ok(())
        }
        .await;
        self.finish(h, State::Ready, r)
    }
    /// Map a GP1 edge or disable it with None. Firmware shares one
    /// timeout between both edges, set on each nonempty mapping. Quiesce
    /// GP1 at the source until this operation completes. Drain pending
    /// events with [Self::wait]. Reset after an ambiguous remap.
    pub async fn map_gpio<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        edge: Edge,
        wave: Option<Wave>,
        timeout_ms: u16,
    ) -> Result<()> {
        let rt = self.ready()?;
        if self.cfg.monitor_pin {
            return Err(Error::Invalid(Invalid::Mapping));
        }
        let slot = edge as usize;
        let (timer, value) = if let Some(w) = wave {
            verify(io, h, rt, self.buzz, w).await?;
            (
                Some(rt.program.reg(VIBEGEN, b"TIMEOUT_GPI_MS")?),
                w.mapping().ok_or(BAD)?,
            )
        } else {
            (None, 0x1ff)
        };
        self.before_request(io, h, rt).await?;
        enter(h, &mut self.state, State::Starting);
        let r = async {
            if let Some(reg) = timer {
                set(io, h, reg, u32::from(timeout_ms)).await?;
            }
            set(io, h, rt.events.at(slot, 4), value).await?;
            self.gpio[slot] = wave;
            Ok(())
        }
        .await;
        self.finish(h, State::Ready, r)
    }
    /// Start one host-triggered effect, leaving completion to the
    /// event worker or [`Controller::wait`].
    /// On [Invalid::Pending], drain prior notifications with [Self::wait] first.
    pub async fn play<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        effect: Effect,
    ) -> Result<()> {
        let rt = self.ready()?;
        let cmd = verify(io, h, rt, self.buzz, effect.wave).await?;
        self.before_request(io, h, rt).await?;
        enter(h, &mut self.state, State::Starting);
        let r = async {
            set(io, h, rt.timeout, u32::from(effect.duration_ms)).await?;
            set(io, h, rt.invert, u32::from(effect.inverted)).await?;
            mailbox(io, h, cmd, self.cfg.timeouts.mailbox).await
        }
        .await;
        if r.is_ok() {
            self.playing = Some(effect.wave);
        }
        self.finish(h, State::Playing, r)
    }
    /// Request a host effect stop. The completion event releases the
    /// slot for reuse. A natural completion may already be queued.
    pub async fn stop<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Playing {
            return Err(BAD_STATE);
        }
        enter(h, &mut self.state, State::Starting);
        delay(h, self.cfg.timeouts.stop_delay).await;
        let r = mailbox(io, h, STOP, self.cfg.timeouts.mailbox).await;
        self.finish(h, State::Stopping, r)
    }
    /// Start a calibration. F0/Q, resistance, PEQ and load measurements
    /// require the calibration image. Use `wait` with an appropriate
    /// deadline for the load. Linux budgets five seconds.
    /// On [Invalid::Pending], drain prior notifications with [Self::wait] first.
    pub async fn calibrate<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        request: Calibration,
    ) -> Result<()> {
        let rt = self.ready()?;
        if rt.program.info.id != CALIBRATION && request != Calibration::Inductance {
            return Err(Error::Unsupported(Unsupported::Calibration));
        }
        self.before_request(io, h, rt).await?;
        enter(h, &mut self.state, State::Starting);
        let r = mailbox(
            io,
            h,
            0x0700_0000 | u32::from(request as u8),
            self.cfg.timeouts.mailbox,
        )
        .await;
        if r.is_ok() {
            self.calibration = Some(request);
        }
        self.finish(h, State::Calibrating, r)
    }
    /// Read measured F0, Q and DC resistance in HALO fixed-point units.
    pub async fn measured<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<wire::Trim> {
        let p = self.ready()?.program;
        let f0 = live(io.read(h, p.reg(F0_EST, b"F0_EST")?).await?)?;
        let q = live(io.read(h, p.reg(F0_EST, b"Q_EST")?).await?)?;
        let redc_reg = p
            .dir
            .symbol(p.metadata, SVC, Space::Y, b"RE_EST_STATUS")
            .map_err(image)?
            .register;
        let redc = live(io.read(h, redc_reg).await?)?;
        let trim = wire::Trim {
            f0: Some(f0),
            q: Some(q),
            redc: Some(redc),
        };
        if !trim.valid() {
            return Err(Error::Device(Fault::Calibration));
        }
        Ok(trim)
    }
    /// Copy measured F0 to DVL after successful resonance calibration.
    pub async fn update_dvl<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<u32> {
        let p = self.ready()?.program;
        let rate = match live(io.read(h, GLOBAL_SAMPLE_RATE).await?)? & 31 {
            3 => 48_000,
            4 => 96_000,
            _ => return Err(BAD_CONTROL),
        };
        let f0 = live(io.read(h, p.reg(F0_EST, b"F0_EST")?).await?)?;
        let value = normalize(f0, rate).ok_or(Error::Device(Fault::Calibration))?;
        set(io, h, p.reg(DVL, b"LRA_NORM_F0")?, value).await?;
        Ok(value)
    }
}
