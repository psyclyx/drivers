//! The virtio-input backend: the select/subsel configuration window of a
//! keyboard or tablet, the event queue the model fills on
//! `inject_input_event`, the status queue it records. Decodes with
//! `pure_virtio::input::wire`; behaves like QEMU's `virtio-keyboard` /
//! `virtio-tablet` (`hw/input/virtio-input-hid.c`).

use pure_sim::Bus;
use pure_virtio::input::wire::{
    AbsInfo, CFG_ABS_INFO, CFG_EV_BITS, CFG_ID_DEVIDS, CFG_ID_NAME, CFG_ID_SERIAL, CFG_PROP_BITS,
    DevIds, EVENT_LEN, Event, config, ev, set_bit,
};

use crate::Chain;

/// Static virtio-input properties.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct InputConfig {
    /// `ID_NAME`.
    pub name: String,
    /// `ID_SERIAL`.
    pub serial: String,
    /// `ID_DEVIDS`, or none (size 0).
    pub ids: Option<DevIds>,
    /// `PROP_BITS`.
    pub props: Vec<u16>,
    /// `EV_BITS`/`EV_KEY`.
    pub keys: Vec<u16>,
    /// `EV_BITS`/`EV_REL`.
    pub rel: Vec<u16>,
    /// `EV_BITS`/`EV_ABS` with each axis's `ABS_INFO`.
    pub abs: Vec<(u16, AbsInfo)>,
    /// `EV_BITS`/`EV_LED`.
    pub leds: Vec<u16>,
    /// `EV_BITS`/`EV_REP` present.
    pub rep: bool,
}

impl InputConfig {
    /// QEMU's `virtio-keyboard`: every key, the LEDs, repeat.
    #[must_use]
    pub fn keyboard() -> Self {
        Self {
            name: "QEMU Virtio Keyboard".into(),
            serial: "virtio-keyboard-0".into(),
            ids: Some(DevIds {
                bustype: ev::BUS_VIRTUAL,
                vendor: 0x0627,
                product: 0x0001,
                version: 0x0001,
            }),
            props: Vec::new(),
            keys: (1..=0x7f).chain([0xe3, 0x160]).collect(),
            rel: Vec::new(),
            abs: Vec::new(),
            leds: vec![ev::LED_NUML, ev::LED_CAPSL, 2],
            rep: true,
        }
    }
    /// QEMU's `virtio-tablet`: buttons, absolute X/Y to 32767, `DIRECT`.
    #[must_use]
    pub fn tablet() -> Self {
        let axis = AbsInfo {
            min: 0,
            max: 0x7fff,
            fuzz: 0,
            flat: 0,
            res: 0,
        };
        Self {
            name: "QEMU Virtio Tablet".into(),
            serial: "virtio-tablet-0".into(),
            ids: None,
            props: vec![1], // INPUT_PROP_DIRECT
            keys: vec![ev::BTN_LEFT, 0x111, 0x112],
            rel: vec![8], // REL_WHEEL
            abs: vec![(ev::ABS_X, axis), (ev::ABS_Y, axis)],
            leds: Vec::new(),
            rep: false,
        }
    }
}

impl Default for InputConfig {
    fn default() -> Self {
        Self::keyboard()
    }
}

/// The backend's state.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct InputState {
    /// `select` as the driver wrote it.
    pub select: u8,
    /// `subsel`.
    pub subsel: u8,
    /// Events received on the status queue, in order.
    pub statuses: Vec<Event>,
    /// Events delivered on the event queue.
    pub delivered: u64,
}

fn bitmap(codes: &[u16]) -> Vec<u8> {
    let Some(max) = codes.iter().max() else {
        return Vec::new();
    };
    let mut b = vec![0u8; usize::from(*max) / 8 + 1];
    for c in codes {
        set_bit(&mut b, usize::from(*c));
    }
    b
}

impl InputState {
    pub(crate) fn reset(&mut self) {
        *self = Self::default();
    }

    /// `virtio_input_config` as the device shows it for the current
    /// `select`/`subsel` (QEMU `virtio_input_get_config()`).
    pub(crate) fn config_image(&self, cfg: &InputConfig) -> Vec<u8> {
        let mut b = vec![0u8; config::LEN];
        b[config::SELECT] = self.select;
        b[config::SUBSEL] = self.subsel;
        let u: Vec<u8> = match (self.select, self.subsel) {
            (CFG_ID_NAME, 0) => cfg.name.as_bytes().to_vec(),
            (CFG_ID_SERIAL, 0) => cfg.serial.as_bytes().to_vec(),
            (CFG_ID_DEVIDS, 0) => cfg.ids.map(|i| i.encode().to_vec()).unwrap_or_default(),
            (CFG_PROP_BITS, 0) => bitmap(&cfg.props),
            (CFG_EV_BITS, s) if u16::from(s) == ev::KEY => bitmap(&cfg.keys),
            (CFG_EV_BITS, s) if u16::from(s) == ev::REL => bitmap(&cfg.rel),
            (CFG_EV_BITS, s) if u16::from(s) == ev::ABS => {
                bitmap(&cfg.abs.iter().map(|a| a.0).collect::<Vec<_>>())
            }
            (CFG_EV_BITS, s) if u16::from(s) == ev::LED => bitmap(&cfg.leds),
            (CFG_EV_BITS, s) if u16::from(s) == ev::REP => {
                if cfg.rep {
                    vec![0]
                } else {
                    Vec::new()
                }
            }
            (CFG_ABS_INFO, axis) => cfg
                .abs
                .iter()
                .find(|a| a.0 == u16::from(axis))
                .map(|a| a.1.encode().to_vec())
                .unwrap_or_default(),
            _ => Vec::new(),
        };
        let n = u.len().min(config::U_LEN);
        b[config::SIZE] = n as u8;
        b[config::U..config::U + n].copy_from_slice(&u[..n]);
        b
    }

    pub(crate) fn config_write(&mut self, off: usize, value: u64) {
        match off {
            config::SELECT => self.select = value as u8,
            config::SUBSEL => self.subsel = value as u8,
            _ => {}
        }
    }

    /// Handle one status-queue chain: record the event.
    pub(crate) fn handle_status(&mut self, bus: &mut Bus, chain: &Chain) -> u32 {
        let out = chain.out_bytes(bus);
        if out.len() >= EVENT_LEN {
            self.statuses.push(Event::decode(&out[..EVENT_LEN]));
        }
        0
    }
}
