//! virtio-console on-the-wire structures
//! (`include/uapi/linux/virtio_console.h`): the configuration space, the
//! control message and its event codes. Pure codecs over bytes.

use pure_hw::ByteSource;

/// `VIRTIO_CONSOLE_F_SIZE`: `cols`/`rows` are valid.
pub const F_SIZE: u32 = 0;
/// `VIRTIO_CONSOLE_F_MULTIPORT`: control queues and `max_nr_ports`.
pub const F_MULTIPORT: u32 = 1;
/// `VIRTIO_CONSOLE_F_EMERG_WRITE`: `emerg_wr` is valid.
pub const F_EMERG_WRITE: u32 = 2;
/// `VIRTIO_CONSOLE_BAD_ID`: the port id of a device-wide message.
pub const BAD_ID: u32 = !0;
/// `VIRTCONS_MAX_PORTS` (`virtio_console.c`).
pub const MAX_PORTS: u32 = 0x8000;

/// `struct virtio_console_config` field offsets.
pub mod config {
    /// `cols` (u16, `VIRTIO_CONSOLE_F_SIZE`).
    pub const COLS: usize = 0;
    /// `rows` (u16).
    pub const ROWS: usize = 2;
    /// `max_nr_ports` (u32, `VIRTIO_CONSOLE_F_MULTIPORT`).
    pub const MAX_NR_PORTS: usize = 4;
    /// `emerg_wr` (u32, wo, `VIRTIO_CONSOLE_F_EMERG_WRITE`).
    pub const EMERG_WR: usize = 8;
    /// Bytes.
    pub const LEN: usize = 12;
}

/// `VIRTIO_CONSOLE_DEVICE_READY` (driver → device, `value` = success).
pub const DEVICE_READY: u16 = 0;
/// `VIRTIO_CONSOLE_PORT_ADD` (device → driver).
pub const PORT_ADD: u16 = 1;
/// `VIRTIO_CONSOLE_PORT_REMOVE` (device → driver).
pub const PORT_REMOVE: u16 = 2;
/// `VIRTIO_CONSOLE_PORT_READY` (driver → device, `value` = success).
pub const PORT_READY: u16 = 3;
/// `VIRTIO_CONSOLE_CONSOLE_PORT` (device → driver, `value` = 1).
pub const CONSOLE_PORT: u16 = 4;
/// `VIRTIO_CONSOLE_RESIZE` (device → driver, `cols`/`rows` follow).
pub const RESIZE: u16 = 5;
/// `VIRTIO_CONSOLE_PORT_OPEN` (both ways, `value` = open).
pub const PORT_OPEN: u16 = 6;
/// `VIRTIO_CONSOLE_PORT_NAME` (device → driver, the name follows).
pub const PORT_NAME: u16 = 7;
/// `sizeof(struct virtio_console_control)`.
pub const CONTROL_LEN: usize = 8;
/// Bytes of the `RESIZE` payload (`cols`, `rows`).
pub const RESIZE_LEN: usize = 4;

/// `struct virtio_console_control`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Control {
    /// Port number, or `BAD_ID`.
    pub id: u32,
    /// `VIRTIO_CONSOLE_*`.
    pub event: u16,
    /// Extra information for the event.
    pub value: u16,
}

impl Control {
    /// A message.
    #[must_use]
    pub const fn new(id: u32, event: u16, value: u16) -> Self {
        Self { id, event, value }
    }
    /// Encode little-endian.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; CONTROL_LEN] {
        let mut b = [0u8; CONTROL_LEN];
        b[0..4].copy_from_slice(&self.id.to_le_bytes());
        b[4..6].copy_from_slice(&self.event.to_le_bytes());
        b[6..8].copy_from_slice(&self.value.to_le_bytes());
        b
    }
    /// Decode from 8 bytes.
    #[inline]
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            id: b.u32_at(0),
            event: b.u16_at(4),
            value: b.u16_at(6),
        }
    }
}

/// A control message as the driver receives it (`handle_control_message()`),
/// with its payload decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControlEvent<'a> {
    /// `PORT_ADD`: the device has port `port`.
    PortAdd {
        /// The port.
        port: u32,
    },
    /// `PORT_REMOVE`.
    PortRemove {
        /// The port.
        port: u32,
    },
    /// `CONSOLE_PORT` with a non-zero value: `port` is a console.
    ConsolePort {
        /// The port.
        port: u32,
        /// `value != 0`.
        is_console: bool,
    },
    /// `RESIZE`: the console `port` is now `cols` × `rows`.
    Resize {
        /// The port.
        port: u32,
        /// Columns.
        cols: u16,
        /// Rows.
        rows: u16,
    },
    /// `PORT_OPEN`: the host side of `port` connected or disconnected.
    PortOpen {
        /// The port.
        port: u32,
        /// `value != 0`.
        open: bool,
    },
    /// `PORT_NAME`: the bytes after the header name `port`.
    PortName {
        /// The port.
        port: u32,
        /// The name bytes (not NUL-terminated).
        name: &'a [u8],
    },
    /// An event this driver does not know.
    Unknown(Control),
}

impl<'a> ControlEvent<'a> {
    /// Decode a received control buffer of `len` used bytes. `None` for a
    /// buffer shorter than the header.
    #[must_use]
    pub fn parse(bytes: &'a [u8]) -> Option<Self> {
        if bytes.len() < CONTROL_LEN {
            return None;
        }
        let c = Control::decode(bytes);
        let payload = &bytes[CONTROL_LEN..];
        Some(match c.event {
            PORT_ADD => Self::PortAdd { port: c.id },
            PORT_REMOVE => Self::PortRemove { port: c.id },
            CONSOLE_PORT => Self::ConsolePort {
                port: c.id,
                is_console: c.value != 0,
            },
            RESIZE if payload.len() >= RESIZE_LEN => Self::Resize {
                port: c.id,
                cols: u16::from_le_bytes([payload[0], payload[1]]),
                rows: u16::from_le_bytes([payload[2], payload[3]]),
            },
            PORT_OPEN => Self::PortOpen {
                port: c.id,
                open: c.value != 0,
            },
            PORT_NAME => Self::PortName {
                port: c.id,
                name: payload,
            },
            _ => Self::Unknown(c),
        })
    }
    /// The port the event concerns (`BAD_ID` for none).
    #[must_use]
    pub const fn port(&self) -> u32 {
        match self {
            Self::PortAdd { port }
            | Self::PortRemove { port }
            | Self::ConsolePort { port, .. }
            | Self::Resize { port, .. }
            | Self::PortOpen { port, .. }
            | Self::PortName { port, .. } => *port,
            Self::Unknown(c) => c.id,
        }
    }
}

/// Encode a `RESIZE` message for `port` with its payload (what a device
/// sends; `cols` then `rows` as `handle_control_message()` reads them).
#[must_use]
pub fn encode_resize(port: u32, cols: u16, rows: u16) -> [u8; CONTROL_LEN + RESIZE_LEN] {
    let mut b = [0u8; CONTROL_LEN + RESIZE_LEN];
    b[..CONTROL_LEN].copy_from_slice(&Control::new(port, RESIZE, 0).encode());
    b[8..10].copy_from_slice(&cols.to_le_bytes());
    b[10..12].copy_from_slice(&rows.to_le_bytes());
    b
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layouts_match_the_header() {
        assert_eq!(config::EMERG_WR, 8);
        let c = Control::new(BAD_ID, DEVICE_READY, 1);
        assert_eq!(c.encode(), [0xff, 0xff, 0xff, 0xff, 0, 0, 1, 0]);
        let r = encode_resize(0, 80, 25);
        assert_eq!(
            ControlEvent::parse(&r),
            Some(ControlEvent::Resize {
                port: 0,
                cols: 80,
                rows: 25
            })
        );
        let mut n = Control::new(2, PORT_NAME, 0).encode().to_vec();
        n.extend_from_slice(b"com.redhat.spice.0");
        assert_eq!(
            ControlEvent::parse(&n),
            Some(ControlEvent::PortName {
                port: 2,
                name: b"com.redhat.spice.0"
            })
        );
        assert_eq!(ControlEvent::parse(&n).unwrap().port(), 2);
        assert_eq!(ControlEvent::parse(&[0u8; 7]), None);
        assert_eq!(
            ControlEvent::parse(&Control::new(1, 99, 0).encode()),
            Some(ControlEvent::Unknown(Control::new(1, 99, 0)))
        );
        // A RESIZE without its payload is not a resize.
        assert!(matches!(
            ControlEvent::parse(&Control::new(0, RESIZE, 0).encode()),
            Some(ControlEvent::Unknown(_))
        ));
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn control_roundtrips(id: u32, event: u16, value: u16) {
            let c = Control::new(id, event, value);
            prop_assert_eq!(Control::decode(&c.encode()), c);
            let bytes = c.encode();
            let e = ControlEvent::parse(&bytes).unwrap();
            prop_assert_eq!(e.port(), id);
            match event {
                PORT_ADD => prop_assert_eq!(e, ControlEvent::PortAdd { port: id }),
                PORT_OPEN => prop_assert_eq!(e, ControlEvent::PortOpen { port: id, open: value != 0 }),
                PORT_NAME => prop_assert_eq!(e, ControlEvent::PortName { port: id, name: &[] }),
                _ => {}
            }
        }
    }
}
