//! Generate test messages from host-order samples with all spare slots
//! explicitly populated. Pack the arrays before reversing each SPI word.

use camera_ctrl::vl53l8::{Fields, Layout};

/// One physical target slot, in the native fixed-point units.
#[derive(Debug, Default, Clone, Copy)]
pub struct Echo {
    /// Range, in quarter millimetres.
    pub distance: i16,
    /// Target status.
    pub status: u8,
    /// Signal per SPAD, with eleven fractional bits.
    pub signal: u32,
    /// Range uncertainty, with seven fractional bits.
    pub sigma: u16,
    /// Estimated reflectance, with one fractional bit.
    pub reflectance: u8,
}
/// Synthetic inputs for one zone.
#[derive(Debug, Default, Clone, Copy)]
pub struct Zone {
    /// Reported count. May exceed capacity in a malformed frame.
    pub count: u8,
    /// Ambient rate per SPAD with eleven fractional bits.
    pub ambient: u32,
    /// Enabled SPAD count.
    pub spads: u32,
    /// The configured prefix appears on the wire.
    pub echoes: [Echo; 4],
}

/// Mutable input for building a synthetic public-format frame.
#[derive(Debug, Clone)]
pub struct Report {
    layout: Layout,
    /// Stream count.
    pub count: u8,
    /// Header and footer identifier.
    pub id: u16,
    /// Degrees Celsius.
    pub temperature: i8,
    /// One set per active zone.
    pub zones: Vec<Zone>,
    /// Optional indicator block in SPI order.
    pub motion: [u8; 140],
}

fn block(raw: &mut Vec<u8>, index: u16, kind: u8, mut payload: Vec<u8>) {
    let count = payload.len() / usize::from(kind.max(1));
    raw.extend(index.to_be_bytes());
    raw.extend((((count as u16) << 4) | u16::from(kind)).to_be_bytes());
    for lane in payload.as_chunks_mut::<4>().0 {
        lane.reverse();
    }
    raw.extend(payload);
}

impl Report {
    /// Start with no targets in any zone.
    pub fn new(layout: Layout, count: u8, id: u16) -> Self {
        Self {
            layout,
            count,
            id,
            temperature: 0,
            zones: vec![Zone::default(); layout.zones()],
            motion: [0; 140],
        }
    }
    /// Create a complete SPI response.
    pub fn encode(&self) -> Vec<u8> {
        let [hi, lo] = self.id.to_be_bytes();
        let mut out = vec![self.count, 5, 5, 16, 0, 0, 0, 0, 0, 0, lo, hi, 0, 0, 0, 13];
        let mut meta = vec![0; 12];
        meta[8] = self.temperature.to_ne_bytes()[0];
        block(&mut out, 0x54b4, 0, meta);
        block(&mut out, 0x54c0, 0, vec![0; 4]);
        let by_zone = |field: fn(&Zone) -> u32| {
            self.zones
                .iter()
                .flat_map(|z| field(z).to_le_bytes())
                .collect()
        };
        let fields = self.layout.fields();
        if fields.contains(Fields::AMBIENT) {
            block(&mut out, 0x54d0, 4, by_zone(|z| z.ambient));
        }
        if fields.contains(Fields::SPADS) {
            block(&mut out, 0x55d0, 4, by_zone(|z| z.spads));
        }

        let capacity = usize::from(self.layout.targets());
        let [
            counts,
            signal,
            sigma,
            distances,
            reflectance,
            status,
            motion,
        ] = if capacity == 1 {
            [0xdb84, 0xdbc4, 0xdec4, 0xdf44, 0xe044, 0xe084, 0xd858]
        } else {
            [0x57d0, 0x5890, 0x6490, 0x6690, 0x6a90, 0x6b90, 0xcc50]
        };
        let echoes = || self.zones.iter().flat_map(|z| &z.echoes[..capacity]);
        block(
            &mut out,
            counts,
            1,
            self.zones.iter().map(|z| z.count).collect(),
        );
        if fields.contains(Fields::SIGNAL) {
            block(
                &mut out,
                signal,
                4,
                echoes().flat_map(|v| v.signal.to_le_bytes()).collect(),
            );
        }
        if fields.contains(Fields::SIGMA) {
            block(
                &mut out,
                sigma,
                2,
                echoes().flat_map(|v| v.sigma.to_le_bytes()).collect(),
            );
        }
        block(
            &mut out,
            distances,
            2,
            echoes().flat_map(|v| v.distance.to_le_bytes()).collect(),
        );
        if fields.contains(Fields::REFLECTANCE) {
            block(
                &mut out,
                reflectance,
                1,
                echoes().map(|v| v.reflectance).collect(),
            );
        }
        block(&mut out, status, 1, echoes().map(|v| v.status).collect());
        if fields.contains(Fields::MOTION) {
            out.extend(u16::to_be_bytes(motion));
            out.extend([8, 0xc0]);
            out.extend(self.motion);
        }
        out.extend([0, 0, 0, 0, 0, 0, 0, 0, 0, 0, lo, hi]);
        out
    }
}
