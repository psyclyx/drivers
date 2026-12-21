//! Logical codec signals and caller-provided assignments.
//! linux: wcd937x_set_port_params, wcd937x_tx_connect_port and
//! wcd937x_rx_connect_port.
use crate::{Error, Invalid, Links, Result, error::ROUTE};
use soundwire::{Direction, Number, Port, Request, Schedule};
hw::flags! {
    /// Signal names independent of the wiring.
    pub struct Signals(u16) {
        /// Left headphone or earpiece.
        LEFT = 0, "HPH_L";
        /// Right headphone.
        RIGHT = 1, "HPH_R";
        /// Auxiliary line.
        AUX = 2, "LO";
        /// Class H tracking.
        CLASS_H = 3, "CLSH";
        /// Left compander.
        COMP_L = 4, "COMP_L";
        /// Right compander.
        COMP_R = 5, "COMP_R";
        /// Analog converter one.
        ADC1 = 6, "ADC1";
        /// Analog converter two.
        ADC2 = 7, "ADC2";
        /// Analog converter three.
        ADC3 = 8, "ADC3";
        /// Headset button current source.
        MBHC = 9, "MBHC";
        /// Digital microphone zero.
        DMIC0 = 10, "DMIC0";
        /// Digital microphone one.
        DMIC1 = 11, "DMIC1";
        /// Digital microphone two.
        DMIC2 = 12, "DMIC2";
        /// Digital microphone three.
        DMIC3 = 13, "DMIC3";
        /// Digital microphone four.
        DMIC4 = 14, "DMIC4";
        /// Digital microphone five.
        DMIC5 = 15, "DMIC5";
    }
}

/// One logical signal on a peripheral data channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Binding {
    /// Exactly one signal.
    pub signal: Signals,
    /// One-based peripheral port.
    pub port: Port,
    /// Zero-based channel bit.
    pub channel: u8,
}

impl Binding {
    /// Spare caller-owned storage. Valid bindings use exactly one signal.
    pub const EMPTY: Self = Self {
        signal: Signals::NONE,
        port: Port::FIRST,
        channel: 0,
    };
}

impl Signals {
    /// Return the direction for one nonempty group of codec signals.
    pub const fn direction(self) -> Option<Direction> {
        const RX: u16 = Signals::LEFT.0
            | Signals::RIGHT.0
            | Signals::AUX.0
            | Signals::CLASS_H.0
            | Signals::COMP_L.0
            | Signals::COMP_R.0;
        match (self.0 & RX != 0, self.0 & !RX != 0) {
            (true, false) => Some(Direction::Playback),
            (false, true) => Some(Direction::Capture),
            _ => None,
        }
    }
}

/// Codec channel and its link-local manager assignment. To remap a
/// microphone change its target before building the next request set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Channel {
    /// Signal on a peripheral channel bit.
    pub binding: Binding,
    /// Routing key in the corresponding SoundWire manager map.
    pub target: u8,
    /// Contribution to the link clock rate in Hz, zero for fixed clocks.
    pub rate: u32,
}

impl Links {
    /// Resolve a nonempty playback or capture group to one peripheral
    /// request per signal. Supply a single direction's mapping or a
    /// combined map. Only entries for the requested signals are used.
    /// The return value is the initialized length of both outputs.
    /// On error neither output may be used.
    ///
    /// linux: wcd937x_set_port_params and wcd937x_tx_connect_port.
    pub fn requests(
        self,
        signals: Signals,
        channels: &[Channel],
        prepare: bool,
        requests: &mut [Request],
        bindings: &mut [Binding],
    ) -> Result<usize> {
        let direction = signals.direction().ok_or(ROUTE)?;
        let device = match direction {
            Direction::Capture => self.tx,
            Direction::Playback => self.rx,
        };
        let count = signals.0.count_ones() as usize;
        if requests.len() < count || bindings.len() < count {
            return Err(ROUTE);
        }
        let mut seen = Signals::NONE;
        let mut n = 0;
        for ch in channels {
            let b = ch.binding;
            if !signals.intersects(b.signal) {
                continue;
            }
            if !b.signal.0.is_power_of_two()
                || seen.intersects(b.signal)
                || b.channel >= 8
                || bindings[..n]
                    .iter()
                    .any(|prev| prev.port == b.port && prev.channel == b.channel)
            {
                return Err(ROUTE);
            }
            seen |= b.signal;
            bindings[n] = b;
            requests[n] = Request {
                device,
                port: b.port,
                channels: 1 << b.channel,
                target: ch.target,
                rate: ch.rate,
                direction,
                prepare,
            };
            n += 1;
        }
        if seen != signals {
            return Err(ROUTE);
        }
        Ok(n)
    }
}

/// A checked transport schedule and the bindings of this codec's
/// active signals. May include other devices on the same bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Routes<'a> {
    /// New complete manager configuration.
    pub schedule: Schedule<'a>,
    /// One binding per active codec channel.
    pub bindings: &'a [Binding],
}
impl Routes<'_> {
    /// Find the digital codec input or output connected to one
    /// signal. Call [`Self::check`] first. The channel bit is zero-based.
    pub fn manager(self, device: Number, signal: Signals) -> Option<(Port, u8)> {
        let b = self.bindings.iter().find(|b| b.signal == signal)?;
        self.schedule.peer(device, b.port, b.channel)
    }
    /// Verify the expected set of signals, the direction and the exact
    /// physical channels consumed by this codec.
    pub fn check(self, n: Number, dir: Direction, signals: Signals) -> Result<()> {
        let mut seen = Signals::NONE;
        let mut assigned = 0;
        for path in self.schedule.paths().iter().filter(|p| p.device == n) {
            if path.direction != dir {
                return Err(ROUTE);
            }
            assigned += path.peripheral.channels.count_ones();
        }
        if assigned != signals.0.count_ones() {
            return Err(ROUTE);
        }
        for (i, b) in self.bindings.iter().enumerate() {
            if !b.signal.0.is_power_of_two() || b.channel >= 8 || seen.intersects(b.signal) {
                return Err(ROUTE);
            }
            if self.bindings[..i]
                .iter()
                .any(|other| other.port == b.port && other.channel == b.channel)
            {
                return Err(ROUTE);
            }
            if !self.schedule.paths().iter().any(|p| {
                p.device == n
                    && p.peripheral.port == b.port
                    && p.peripheral.channels & (1 << b.channel) != 0
            }) {
                return Err(ROUTE);
            }
            seen |= b.signal;
        }
        if seen != signals {
            return Err(ROUTE);
        }
        Ok(())
    }
}
pub(crate) fn detached(schedule: Schedule<'_>, device: Number) -> Result<()> {
    if schedule.paths().iter().any(|p| p.device == device) {
        return Err(ROUTE);
    }
    Ok(())
}
/// DAI format check. Use the number of audio channels before
/// compander, current source or tracking channels are added.
pub const fn pcm(direction: Direction, hz: u32, bits: u8, channels: u8) -> Result<()> {
    let playback = matches!(direction, Direction::Playback);
    let rate = matches!(hz, 8000 | 16_000 | 32_000 | 48_000 | 96_000 | 192_000)
        || (playback && matches!(hz, 44_100 | 88_200 | 176_400 | 352_800 | 384_000));
    if !rate || !matches!(bits, 16 | 24 | 32) || channels == 0 || channels > 4 {
        return Err(Error::Invalid(Invalid::Clock));
    }
    Ok(())
}
