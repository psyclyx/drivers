//! Logical codec signals and caller-provided assignments.
//! linux: wcd939x_set_port_params, wcd939x_tx_connect_port and
//! wcd939x_rx_connect_port.
use crate::{Result, error::ROUTE};
use soundwire::{Direction, Number, Port, Protocol, Schedule};
hw::flags! {
    /// Signal names independent of the wiring.
    pub struct Signals(u32) {
        /// Left headphone pulse density stream.
        LEFT = 0, "HPH_L";
        /// Right headphone pulse density stream.
        RIGHT = 1, "HPH_R";
        /// Class H tracking.
        CLASS_H = 2, "CLSH";
        /// Left compander.
        COMP_L = 3, "COMP_L";
        /// Right compander.
        COMP_R = 4, "COMP_R";
        /// Earpiece stream.
        EAR = 5, "LO";
        /// Left headphone pulse code stream.
        PCM_L = 6, "HIFI_PCM_L";
        /// Right headphone pulse code stream.
        PCM_R = 7, "HIFI_PCM_R";
        /// Analog converter one.
        ADC1 = 8, "ADC1";
        /// Analog converter two.
        ADC2 = 9, "ADC2";
        /// Analog converter three.
        ADC3 = 10, "ADC3";
        /// Analog converter four.
        ADC4 = 11, "ADC4";
        /// Digital microphone zero.
        DMIC0 = 12, "DMIC0";
        /// Digital microphone one.
        DMIC1 = 13, "DMIC1";
        /// Digital microphone two.
        DMIC2 = 14, "DMIC2";
        /// Digital microphone three.
        DMIC3 = 15, "DMIC3";
        /// Digital microphone four.
        DMIC4 = 16, "DMIC4";
        /// Digital microphone five.
        DMIC5 = 17, "DMIC5";
        /// Digital microphone six.
        DMIC6 = 18, "DMIC6";
        /// Digital microphone seven.
        DMIC7 = 19, "DMIC7";
        /// Headset button current source.
        MBHC = 20, "MBHC";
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
impl Signals {
    /// Port and channel bit fixed by the peripheral for one signal.
    /// `None` for an empty set or more than one signal.
    ///
    /// The four converters use two ports of two channels. This is the
    /// vendor device tree layout (`qcom,tx_swr_ch_map`). Mainline Linux
    /// describes one port of four channels instead.
    pub const fn place(self) -> Option<(u8, u8)> {
        Some(match self {
            Self::LEFT | Self::ADC1 => (1, 0),
            Self::RIGHT | Self::ADC2 => (1, 1),
            Self::CLASS_H | Self::ADC3 => (2, 0),
            Self::ADC4 => (2, 1),
            Self::COMP_L | Self::DMIC0 => (3, 0),
            Self::COMP_R | Self::DMIC1 => (3, 1),
            Self::DMIC2 | Self::MBHC => (3, 2),
            Self::DMIC3 => (3, 3),
            Self::EAR | Self::DMIC4 => (4, 0),
            Self::DMIC5 => (4, 1),
            Self::DMIC6 => (4, 2),
            Self::DMIC7 => (4, 3),
            Self::PCM_L => (6, 0),
            Self::PCM_R => (6, 1),
            _ => return None,
        })
    }
    /// The binding for one signal.
    pub const fn binding(self) -> Option<Binding> {
        let Some((port, channel)) = self.place() else {
            return None;
        };
        let Some(port) = Port::new(port) else {
            return None;
        };
        Some(Binding {
            signal: self,
            port,
            channel,
        })
    }
    const PCM: Self = Self::PCM_L.with(Self::PCM_R);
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
    /// Verify the expected set of signals, the direction, the encoding
    /// and the exact physical channels consumed by this codec.
    pub fn check(self, n: Number, dir: Direction, signals: Signals) -> Result<()> {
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
        let mut seen = Signals::NONE;
        for b in self.bindings {
            if b.signal.binding() != Some(*b) || seen.intersects(b.signal) {
                return Err(ROUTE);
            }
            let path = self.schedule.paths().iter().find(|p| {
                p.device == n
                    && p.peripheral.port == b.port
                    && p.peripheral.channels & (1 << b.channel) != 0
            });
            let pcm = Signals::PCM.contains(b.signal);
            if path.is_none_or(|p| pcm && p.protocol != Protocol::Pcm) {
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
