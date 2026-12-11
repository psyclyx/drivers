//! The virtio-console backend: multiport, the control-queue conversation
//! (`DEVICE_READY` → `PORT_ADD`, `CONSOLE_PORT`, `PORT_NAME`, `PORT_OPEN`),
//! per-port output capture and input injection, the emergency write
//! register. Decodes with `pure_virtio::console::wire`; behaves like QEMU's
//! `virtio-serial-bus.c`.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use pure_sim::Bus;
use pure_virtio::console::wire::{
    self as cw, BAD_ID, CONSOLE_PORT, CONTROL_LEN, Control, DEVICE_READY, PORT_ADD, PORT_NAME,
    PORT_OPEN, PORT_READY, config,
};

use crate::Chain;

/// Static virtio-console properties.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConsoleConfig {
    /// `max_nr_ports` (`MULTIPORT`).
    pub max_nr_ports: u32,
    /// Ports that exist, with their name (empty: unnamed) and whether they
    /// are consoles (`virtconsole` vs `virtserialport`).
    pub ports: Vec<PortConfig>,
    /// `cols`/`rows` (`SIZE`, single-port only).
    pub cols: u16,
    /// Rows.
    pub rows: u16,
}

/// One port of the model.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PortConfig {
    /// The id.
    pub id: u32,
    /// `PORT_NAME`, if non-empty.
    pub name: String,
    /// `CONSOLE_PORT`.
    pub console: bool,
    /// The host side is connected (`PORT_OPEN 1` after `DEVICE_READY`).
    pub host_open: bool,
}

impl Default for ConsoleConfig {
    /// QEMU `-device virtio-serial-pci -device virtconsole,chardev=c0
    /// -device virtserialport,name=org.example.p1`: port 0 a console, port
    /// 1 a named serial port, 4 ports at most.
    fn default() -> Self {
        Self {
            max_nr_ports: 4,
            ports: vec![
                PortConfig {
                    id: 0,
                    name: String::new(),
                    console: true,
                    host_open: true,
                },
                PortConfig {
                    id: 1,
                    name: "org.example.p1".into(),
                    console: false,
                    host_open: true,
                },
            ],
            cols: 80,
            rows: 25,
        }
    }
}

/// The backend's state.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ConsoleState {
    /// `DEVICE_READY` received with value 1.
    pub ready: bool,
    /// Bytes the driver sent on each port's transmit queue.
    pub output: BTreeMap<u32, Vec<u8>>,
    /// Control messages received from the driver, in order.
    pub control_received: Vec<Control>,
    /// Ports the driver reported `PORT_READY 1` for.
    pub ports_ready: BTreeSet<u32>,
    /// Ports the driver has `PORT_OPEN 1`.
    pub guest_open: BTreeSet<u32>,
    /// Bytes written to `emerg_wr`.
    pub emergency: Vec<u8>,
    /// Control messages waiting for a control-receive buffer.
    pub pending_control: VecDeque<Vec<u8>>,
}

impl ConsoleState {
    pub(crate) fn reset(&mut self) {
        *self = Self::default();
    }

    pub(crate) fn config_image(cfg: &ConsoleConfig) -> Vec<u8> {
        let mut b = vec![0u8; config::LEN];
        b[0..2].copy_from_slice(&cfg.cols.to_le_bytes());
        b[2..4].copy_from_slice(&cfg.rows.to_le_bytes());
        b[4..8].copy_from_slice(&cfg.max_nr_ports.to_le_bytes());
        b
    }

    pub(crate) fn config_write(&mut self, off: usize, value: u64) {
        if off == config::EMERG_WR {
            self.emergency.push(value as u8);
        }
    }

    /// Queue a device-to-driver control message.
    pub(crate) fn send_control(&mut self, msg: Control, payload: &[u8]) {
        let mut b = msg.encode().to_vec();
        b.extend_from_slice(payload);
        self.pending_control.push_back(b);
    }

    /// Handle one control-transmit chain (`handle_control_message()` on the
    /// device side, QEMU `handle_control_message()` in virtio-serial-bus.c).
    pub(crate) fn handle_control(
        &mut self,
        bus: &mut Bus,
        chain: &Chain,
        cfg: &ConsoleConfig,
        multiport: bool,
    ) -> u32 {
        let out = chain.out_bytes(bus);
        if out.len() < CONTROL_LEN {
            return 0;
        }
        let c = Control::decode(&out[..]);
        self.control_received.push(c);
        match c.event {
            DEVICE_READY if c.id == BAD_ID => {
                self.ready = c.value != 0;
                if self.ready && multiport {
                    // QEMU: one PORT_ADD per port; the driver then answers PORT_READY.
                    for p in &cfg.ports {
                        self.send_control(Control::new(p.id, PORT_ADD, 0), &[]);
                    }
                }
            }
            PORT_READY => {
                if c.value != 0 {
                    self.ports_ready.insert(c.id);
                    // QEMU: on PORT_READY, send CONSOLE_PORT, PORT_NAME, then PORT_OPEN if the chardev is connected.
                    if let Some(p) = cfg.ports.iter().find(|p| p.id == c.id) {
                        if p.console {
                            self.send_control(Control::new(p.id, CONSOLE_PORT, 1), &[]);
                        }
                        if !p.name.is_empty() {
                            self.send_control(Control::new(p.id, PORT_NAME, 0), p.name.as_bytes());
                        }
                        if p.host_open {
                            self.send_control(Control::new(p.id, PORT_OPEN, 1), &[]);
                        }
                    }
                }
            }
            PORT_OPEN => {
                if c.value != 0 {
                    self.guest_open.insert(c.id);
                } else {
                    self.guest_open.remove(&c.id);
                }
            }
            _ => {}
        }
        0
    }

    /// Handle one port transmit chain: capture the bytes.
    pub(crate) fn handle_tx(&mut self, bus: &mut Bus, chain: &Chain, port: u32) -> u32 {
        let out = chain.out_bytes(bus);
        self.output.entry(port).or_default().extend_from_slice(&out);
        0
    }

    /// The device-side `RESIZE` message for `port`.
    pub(crate) fn resize(&mut self, port: u32, cols: u16, rows: u16) {
        let b = cw::encode_resize(port, cols, rows);
        self.pending_control.push_back(b.to_vec());
    }
}
