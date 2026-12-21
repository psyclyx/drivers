//! Join peripheral requests to a caller-supplied manager channel map.
//!
//! A target identifies one group of manager channels on this link.
//! The two ends can have different port numbers and masks. Only the
//! channel enable registers reach hardware. Within one pair of ports,
//! enabled bits at each end must therefore occur in the same order.
//! linux: sdw_enable_disable_master_ports and sdw_enable_disable_slave_ports.
use crate::{Direction, Endpoint, Invalid, Number, Path, Port, Protocol, Schedule, Timing};

/// One manager channel group. Several alternatives can share a port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mapping {
    /// Link-local routing key.
    pub target: u8,
    /// Manager port number.
    pub port: Port,
    /// Enabled manager channels.
    pub channels: u8,
}

/// One peripheral's request before timing and manager port selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Current logical device number.
    pub device: Number,
    /// Peripheral port.
    pub port: Port,
    /// Enabled peripheral channels.
    pub channels: u8,
    /// Key into a manager's channel map.
    pub target: u8,
    /// Requested link clock contribution in Hz for the whole group.
    /// Zero for fixed clock assignments.
    pub rate: u32,
    /// Active direction.
    pub direction: Direction,
    /// Peripheral port uses channel preparation.
    pub prepare: bool,
}

impl Request {
    /// Spare caller-owned storage, never a valid request.
    pub const EMPTY: Self = Self {
        device: Number::FIRST,
        port: Port::FIRST,
        channels: 0,
        target: 0,
        rate: 0,
        direction: Direction::Playback,
        prepare: false,
    };

    /// Find the unique assignment of this group. The number of
    /// enabled channels must match on both sides.
    pub fn resolve(self, map: &[Mapping]) -> Result<Mapping, Invalid> {
        let mut matches = map.iter().filter(|m| m.target == self.target);
        let entry = *matches.next().ok_or(Invalid::Manager)?;
        if matches.next().is_some() {
            return Err(Invalid::Manager);
        }
        if self.channels == 0 || self.channels.count_ones() != entry.channels.count_ones() {
            return Err(Invalid::Channels);
        }
        Ok(entry)
    }

    /// Bind one resolved request to its transport parameters. Validate
    /// the complete set with [`Schedule::new`] before using it.
    pub fn connect(
        self,
        mapping: Mapping,
        protocol: Protocol,
        manager: Timing,
        peripheral: Timing,
    ) -> Result<Path, Invalid> {
        if mapping.target != self.target {
            return Err(Invalid::Manager);
        }
        if !manager.valid() || !peripheral.valid() {
            return Err(Invalid::Timing);
        }
        if self.channels == 0 || self.channels.count_ones() != mapping.channels.count_ones() {
            return Err(Invalid::Channels);
        }
        Ok(Path {
            device: self.device,
            manager: Endpoint {
                port: mapping.port,
                channels: mapping.channels,
                timing: manager,
            },
            peripheral: Endpoint {
                port: self.port,
                channels: self.channels,
                timing: peripheral,
            },
            direction: self.direction,
            protocol,
            prepare: self.prepare,
        })
    }
}

impl Path {
    /// Spare caller-owned storage. Zero channels make this invalid in
    /// a schedule until replaced.
    pub const EMPTY: Self = {
        let endpoint = Endpoint {
            port: Port::FIRST,
            channels: 0,
            timing: Timing::new(1, 0),
        };
        Self {
            device: Number::FIRST,
            manager: endpoint,
            peripheral: endpoint,
            direction: Direction::Playback,
            protocol: Protocol::Pdm,
            prepare: false,
        }
    };
}

// Test relative order after validating paired popcounts and disjointness.
// Dropping the same pair from both sides must consume the same group.
pub(crate) const fn ordered(mut a: u8, mut b: u8, mut x: u8, mut y: u8) -> bool {
    while a != 0 && x != 0 {
        let first = a.trailing_zeros() < x.trailing_zeros();
        if first != (b.trailing_zeros() < y.trailing_zeros()) {
            return false;
        }
        if first {
            a &= a - 1;
            b &= b.wrapping_sub(1);
        } else {
            x &= x - 1;
            y &= y.wrapping_sub(1);
        }
    }
    true
}

// Channel masks are in increasing bit order at both ends. Return the
// position of the manager bit corresponding to a peripheral channel.
pub(crate) const fn peer(channels: u8, mut manager: u8, bit: u8) -> Option<u8> {
    if bit >= 8 || channels & (1 << bit) == 0 {
        return None;
    }
    let mut rank = (channels & ((1 << bit) - 1)).count_ones();
    while rank != 0 && manager != 0 {
        manager &= manager - 1;
        rank -= 1;
    }
    if manager == 0 {
        None
    } else {
        Some(manager.trailing_zeros() as u8)
    }
}

impl Schedule<'_> {
    /// Resolve a zero-based peripheral channel bit to the corresponding
    /// manager port and zero-based channel bit.
    pub fn peer(self, device: Number, port: Port, bit: u8) -> Option<(Port, u8)> {
        self.paths().iter().find_map(|p| {
            if p.device != device || p.peripheral.port != port {
                return None;
            }
            peer(p.peripheral.channels, p.manager.channels, bit).map(|i| (p.manager.port, i))
        })
    }
}
