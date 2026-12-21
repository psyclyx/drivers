//! Sidetone and echo references. linux: rx_macro_set_iir_band_coeff,
//! rx_macro_set_iir_gain, rx_macro_enable_echo, rx_macro_get_channel_map.
use crate::{
    Bank, Channel, Controller, Decimator, Error, Invalid, Result, Source,
    ctrl::gain,
    error::{BUSY, INPUT, LINK, PATH_ERROR},
    regs::{
        PATH, RX_EC_REF_HQ0_EC_REF_HQ_CFG0, RX_EC_REF_HQ0_EC_REF_HQ_PATH_CTL,
        RX_IIR_INP_MUX_IIR0_MIX_CFG0, RX_INP_MUX_RX_MIX_CFG4, RX_SIDETONE_IIR0_IIR_COEF_B1_CTL,
        RX_SIDETONE_IIR0_IIR_COEF_B2_CTL, RX_SIDETONE_IIR0_IIR_CTL,
        RX_SIDETONE_IIR0_IIR_GAIN_B1_CTL, RX_SIDETONE_IIR0_IIR_PATH_CTL,
    },
};
use hw::Mmio;
/// Sidetone filter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Iir {
    /// IIR0.
    First,
    /// IIR1.
    Second,
}

impl Iir {
    pub(crate) const BOTH: [Self; 2] = [Self::First, Self::Second];
    pub(crate) const fn index(self) -> usize {
        self as usize
    }
}
/// One sidetone mixer input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tap {
    /// Receive 0 to 5 or transmit decimator 0 to 3.
    pub source: Source,
    /// Digital gain, -84 through +40.
    pub gain: i8,
}

impl Tap {
    fn selector(self) -> Result<u8> {
        gain(self.gain)?;
        match self.source {
            Source::Receive(n) if n < 6 => Ok(10 + n),
            Source::Tx(n) if n < 4 => Ok(1 + n),
            _ => Err(INPUT),
        }
    }
}
/// Four inputs and five optional biquad bands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Filter {
    /// Enabled sources.
    pub inputs: [Option<Tap>; 4],
    /// Signed 30-bit coefficients in device order.
    pub bands: [Option<[i32; 5]>; 5],
}

const FILTER: Error = Error::Invalid(Invalid::Filter);
impl Filter {
    /// Return the hardware band enable mask after checking every field.
    pub fn mask(&self) -> Result<u8> {
        if self.inputs.iter().all(Option::is_none) {
            return Err(INPUT);
        }
        for tap in self.inputs.iter().flatten() {
            tap.selector()?;
        }
        let mut mask = 0;
        for (index, band) in self.bands.iter().enumerate() {
            if let Some(band) = band {
                if band
                    .iter()
                    .any(|&value| !(-(1 << 29)..(1 << 29)).contains(&value))
                {
                    return Err(FILTER);
                }
                mask |= 1 << index;
            }
        }
        Ok(mask)
    }
}
/// Echo reference destination.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Echo {
    /// First echo stream.
    Tx0,
    /// Second echo stream.
    Tx1,
    /// Third echo stream.
    Tx2,
}

pub(crate) struct Routes {
    // Bit 0 enables the filter, 1..4 select TX decimators and 5..10
    // name DMA inputs feeding the four taps.
    paths: [u16; 2],
    echo: [Option<Channel>; 3],
}
impl Routes {
    pub(crate) const fn new() -> Self {
        Self {
            paths: [0; 2],
            echo: [None; 3],
        }
    }
    pub(crate) const fn receive_inputs(&self) -> u8 {
        ((self.paths[0] | self.paths[1]) >> 5) as u8
    }
    pub(crate) fn idle(&self) -> bool {
        self.paths == [0; 2] && self.echo == [None; 3]
    }
    pub(crate) fn active(&self, iir: Iir) -> bool {
        self.paths[iir.index()] != 0
    }
    pub(crate) fn reflects(&self, ch: Channel) -> bool {
        self.echo.contains(&Some(ch))
    }
}
impl<M: Mmio> Controller<M> {
    pub(crate) fn tx_source(&self, index: u8) -> Result<()> {
        self.recording(Decimator {
            bank: Bank::Tx,
            index,
        })
        .ok_or(INPUT)?;
        Ok(())
    }
    pub(crate) fn uses_decimator(&self, n: u8) -> bool {
        if n >= 4 {
            return false;
        }
        self.filters.paths.iter().any(|&p| p & (2 << n) != 0)
            || self
                .playback
                .iter()
                .flatten()
                .any(|a| a.settings.main.contains(&Source::Tx(n)))
    }
    /// Configure and start a filter. Program each band's byte pointer
    /// once and let the data register advance over its twenty bytes.
    pub fn filter(&mut self, id: Iir, f: &Filter) -> Result<()> {
        self.running()?;
        if self.demand.rx.is_none() {
            return Err(LINK);
        }
        if self.filters.active(id) {
            return Err(BUSY);
        }
        let mask = f.mask()?;
        let mut paths = 1;
        for tap in f.inputs.iter().flatten() {
            if let Source::Tx(n) = tap.source {
                self.tx_source(n)?;
                paths |= 2 << n;
            } else if let Source::Receive(n) = tap.source {
                paths |= 1 << (5 + n);
            }
        }
        let i = id.index();
        let control = RX_SIDETONE_IIR0_IIR_CTL.at(i, PATH);
        self.io.set(control, 0x1f, 0)?;
        for (index, band) in f.bands.iter().enumerate() {
            if let Some(band) = band {
                self.io.write(
                    RX_SIDETONE_IIR0_IIR_COEF_B1_CTL.at(i, PATH),
                    (index * 20) as u8,
                );
                for &v in band {
                    for byte in (v & 0x3fff_ffff).to_le_bytes() {
                        self.io
                            .write(RX_SIDETONE_IIR0_IIR_COEF_B2_CTL.at(i, PATH), byte);
                    }
                }
            }
        }
        for (n, tap) in f.inputs.iter().enumerate() {
            let code = match tap {
                Some(t) => t.selector()?,
                None => 0,
            };
            self.io
                .set(RX_IIR_INP_MUX_IIR0_MIX_CFG0.at(i * 4 + n, 4), 0x1f, code)?;
        }
        self.io.set(control, 0x1f, mask)?;
        self.io
            .bits(RX_SIDETONE_IIR0_IIR_PATH_CTL.at(i, PATH), 0x10, true)?;
        for (n, tap) in f.inputs.iter().enumerate() {
            self.io.write(
                RX_SIDETONE_IIR0_IIR_GAIN_B1_CTL.at(i, PATH).at(n, 4),
                tap.map_or(0, |t| t.gain.cast_unsigned()),
            );
        }
        self.filters.paths[i] = paths;
        Ok(())
    }
    /// Read a programmed band. Reads require a separate address write
    /// for every byte. Sign extension follows the thirty-bit field.
    pub fn read_band(&mut self, id: Iir, band: u8) -> Result<[i32; 5]> {
        self.running()?;
        if band >= 5 || !self.filters.active(id) {
            return Err(FILTER);
        }
        let i = id.index();
        let mut data = [0; 5];
        let mut address = band * 20;
        for v in &mut data {
            let mut bytes = [0; 4];
            for b in &mut bytes {
                self.io
                    .write(RX_SIDETONE_IIR0_IIR_COEF_B1_CTL.at(i, PATH), address);
                *b = self.io.read(RX_SIDETONE_IIR0_IIR_COEF_B2_CTL.at(i, PATH))?;
                address += 1;
            }
            *v = (i32::from_le_bytes(bytes) << 2) >> 2;
        }
        Ok(data)
    }
    /// Stop an unused sidetone filter.
    pub fn stop_filter(&mut self, id: Iir) -> Result<()> {
        self.running()?;
        if !self.filters.active(id) {
            return Err(PATH_ERROR);
        }
        if self.playback.iter().flatten().any(|a| a.settings.uses(id)) {
            return Err(BUSY);
        }
        let i = id.index();
        self.io
            .bits(RX_SIDETONE_IIR0_IIR_PATH_CTL.at(i, PATH), 0x10, false)?;
        self.io.set(RX_SIDETONE_IIR0_IIR_CTL.at(i, PATH), 0x1f, 0)?;
        for n in 0..4 {
            self.io
                .set(RX_IIR_INP_MUX_IIR0_MIX_CFG0.at(i * 4 + n, 4), 0x1f, 0)?;
        }
        self.filters.paths[i] = 0;
        Ok(())
    }
    /// Route a playing interpolator to an echo reference, or release
    /// with `None`. Multiple destinations may share one reference.
    pub fn echo(&mut self, dest: Echo, source: Option<Channel>) -> Result<()> {
        self.running()?;
        let index = dest as usize;
        let old = self.filters.echo[index];
        if old == source {
            return Ok(());
        }
        if let Some(ch) = source {
            if self.playback[ch.index()].is_none() {
                return Err(PATH_ERROR);
            }
            if !self.filters.reflects(ch) {
                self.io.bits(
                    RX_EC_REF_HQ0_EC_REF_HQ_PATH_CTL.at(ch.index(), 0x40),
                    1,
                    true,
                )?;
                self.io
                    .set(RX_EC_REF_HQ0_EC_REF_HQ_CFG0.at(ch.index(), 0x40), 0x1e, 8)?;
            }
        }
        let reg = RX_INP_MUX_RX_MIX_CFG4.at(usize::from(dest == Echo::Tx2), 4);
        let shift = if dest == Echo::Tx0 { 4 } else { 0 };
        self.io.set(
            reg,
            15 << shift,
            source.map_or(0, |ch| (1 + ch as u8) << shift),
        )?;
        self.filters.echo[index] = source;
        if let Some(ch) = old
            && !self.filters.reflects(ch)
        {
            self.io.bits(
                RX_EC_REF_HQ0_EC_REF_HQ_PATH_CTL.at(ch.index(), 0x40),
                1,
                false,
            )?;
        }
        Ok(())
    }
    /// Codec DMA transmit slot mask for active echo references.
    pub fn echo_mask(&self) -> u8 {
        self.filters
            .echo
            .iter()
            .enumerate()
            .fold(0, |m, (n, v)| m | (u8::from(v.is_some()) << n))
    }
}
