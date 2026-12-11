//! virtio-console / virtio-serial (VIRTIO 1.2 §5.3; Linux
//! `drivers/char/virtio_console.c`): ports with a receive and a transmit
//! queue each, the control queues of `VIRTIO_CONSOLE_F_MULTIPORT`, the
//! console size, the emergency write register.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | `virtio_console_config` offsets, `virtio_console_control`, the event codes, `ControlEvent` |
//! | here | [`ConsoleDevice`] (probe, queue index arithmetic, size, emergency write), [`control`] (the control-queue messages and the synchronous send), [`port`] (receive buffers, writes) |
//!
//! Queue layout (`init_vqs()`): port 0's receive and transmit queues are
//! 0 and 1; with `MULTIPORT` the control receive and transmit queues are
//! 2 and 3 and port `n >= 1` has `2n + 2` and `2n + 3`. Without
//! `MULTIPORT` there is one port and no control queue (`add_port(0)` for
//! "older hosts").

pub mod wire;

use pure_hw::flags;

use crate::console::wire::{F_EMERG_WRITE, MAX_PORTS, config};
use crate::ctrl::Controller;
use crate::error::{Error, Invalid, Unsupported};
use crate::features::Features;
use crate::pci::{Kind, Transport};

flags! {
    /// `VIRTIO_CONSOLE_F_*` as a set.
    pub struct ConsoleFeatures(u64) {
        /// `cols`/`rows`.
        SIZE = 0, "VIRTIO_CONSOLE_F_SIZE";
        /// Several ports and the control queues.
        MULTIPORT = 1, "VIRTIO_CONSOLE_F_MULTIPORT";
        /// `emerg_wr`.
        EMERG_WRITE = 2, "VIRTIO_CONSOLE_F_EMERG_WRITE";
    }
}

impl From<ConsoleFeatures> for Features {
    fn from(f: ConsoleFeatures) -> Self {
        Features(f.0)
    }
}

impl From<Features> for ConsoleFeatures {
    fn from(f: Features) -> Self {
        ConsoleFeatures(f.device().0)
    }
}

impl ConsoleFeatures {
    /// `features[]` of `virtio_console.c`.
    pub const LINUX: Self = Self(Self::SIZE.0 | Self::MULTIPORT.0);
    /// What this crate implements: Linux's table plus `EMERG_WRITE`
    /// (VIRTIO 1.2 §5.3.6.3; Linux does not use it).
    pub const SUPPORTED: Self = Self(Self::LINUX.0 | Self::EMERG_WRITE.0);
}

/// The features to ask for.
#[must_use]
pub fn wanted(_kind: Kind) -> Features {
    ConsoleFeatures::SUPPORTED.into()
}

/// The control receive queue (`c_ivq`, `"control-i"`), with `MULTIPORT`.
pub const CTRL_RX_QUEUE: u16 = 2;
/// The control transmit queue (`c_ovq`, `"control-o"`), with `MULTIPORT`.
pub const CTRL_TX_QUEUE: u16 = 3;
/// Bytes of each receive buffer Linux posts (`fill_queue()`: `PAGE_SIZE`).
pub const RX_BUF_LEN: usize = 4096;

/// The pure state of a virtio-console after `virtcons_probe()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConsoleDevice {
    features: ConsoleFeatures,
    max_nr_ports: u32,
    cols: u16,
    rows: u16,
}

impl ConsoleDevice {
    /// `virtcons_probe()`: `max_nr_ports` with `MULTIPORT` (must be in
    /// `1..=VIRTCONS_MAX_PORTS`), else one port; the console size with
    /// `SIZE` and without `MULTIPORT` (`update_size_from_config()`:
    /// multiport devices resize through control messages).
    pub fn probe<X: Transport>(ctrl: &Controller<X>) -> Result<Self, Error> {
        let f = ConsoleFeatures::from(ctrl.features());
        let max_nr_ports = if f.contains(ConsoleFeatures::MULTIPORT) {
            let n = ctrl.read_config(|x| x.config_read32(config::MAX_NR_PORTS))?;
            if n == 0 || n > MAX_PORTS {
                return Err(Invalid::Port(n).into());
            }
            n
        } else {
            1
        };
        let mut dev = Self {
            features: f,
            max_nr_ports,
            cols: 0,
            rows: 0,
        };
        dev.update_size(ctrl)?;
        Ok(dev)
    }
    /// The negotiated device-type features.
    #[must_use]
    pub const fn features(&self) -> ConsoleFeatures {
        self.features
    }
    /// `use_multiport()`.
    #[must_use]
    pub const fn multiport(&self) -> bool {
        self.features.contains(ConsoleFeatures::MULTIPORT)
    }
    /// `portdev->max_nr_ports`.
    #[must_use]
    pub const fn max_nr_ports(&self) -> u32 {
        self.max_nr_ports
    }
    /// The console size from the configuration (`(cols, rows)`), when
    /// `SIZE` is negotiated on a single-port device.
    #[must_use]
    pub const fn size(&self) -> Option<(u16, u16)> {
        if self.features.contains(ConsoleFeatures::SIZE) && !self.multiport() {
            Some((self.cols, self.rows))
        } else {
            None
        }
    }
    /// `update_size_from_config()`: re-read `cols`/`rows` (after a
    /// configuration-change interrupt). A no-op on multiport devices.
    pub fn update_size<X: Transport>(&mut self, ctrl: &Controller<X>) -> Result<(), Error> {
        if self.features.contains(ConsoleFeatures::SIZE) && !self.multiport() {
            let (cols, rows) = ctrl
                .read_config(|x| (x.config_read16(config::COLS), x.config_read16(config::ROWS)))?;
            self.cols = cols;
            self.rows = rows;
        }
        Ok(())
    }
    /// Is `port` one of this device's?
    pub const fn check_port(&self, port: u32) -> Result<(), Invalid> {
        if port < self.max_nr_ports {
            Ok(())
        } else {
            Err(Invalid::Port(port))
        }
    }
    /// The receive queue of `port` (`in_vqs[port]`).
    pub const fn rx_queue(&self, port: u32) -> Result<u16, Invalid> {
        match self.check_port(port) {
            Ok(()) => Ok(rx_queue_index(port)),
            Err(e) => Err(e),
        }
    }
    /// The transmit queue of `port` (`out_vqs[port]`).
    pub const fn tx_queue(&self, port: u32) -> Result<u16, Invalid> {
        match self.check_port(port) {
            Ok(()) => Ok(tx_queue_index(port)),
            Err(e) => Err(e),
        }
    }
    /// The control receive queue, with `MULTIPORT`.
    #[must_use]
    pub const fn ctrl_rx_queue(&self) -> Option<u16> {
        if self.multiport() {
            Some(CTRL_RX_QUEUE)
        } else {
            None
        }
    }
    /// The control transmit queue, with `MULTIPORT`.
    #[must_use]
    pub const fn ctrl_tx_queue(&self) -> Option<u16> {
        if self.multiport() {
            Some(CTRL_TX_QUEUE)
        } else {
            None
        }
    }
    /// Virtqueues the device has (`init_vqs()`: `(max_nr_ports + 1) * 2`
    /// with `MULTIPORT`, else 2).
    #[must_use]
    pub const fn num_queues(&self) -> u32 {
        if self.multiport() {
            (self.max_nr_ports + 1) * 2
        } else {
            2
        }
    }
    /// VIRTIO 1.2 §5.3.6.3 "Emergency Write": write one character to
    /// `emerg_wr` (the low byte is the character), usable without any
    /// queue or even before `DRIVER_OK`. Requires `EMERG_WRITE`.
    pub fn emergency_write<X: Transport>(
        &self,
        ctrl: &Controller<X>,
        byte: u8,
    ) -> Result<(), Error> {
        if !self.features.contains(ConsoleFeatures::EMERG_WRITE) {
            return Err(Unsupported::Feature(F_EMERG_WRITE).into());
        }
        ctrl.transport()
            .config_write32(config::EMERG_WR, u32::from(byte));
        Ok(())
    }
}

/// `init_vqs()`'s receive queue index for `port`: 0 for port 0, `2n + 2`
/// otherwise (the control queues sit at 2 and 3).
#[inline]
#[must_use]
pub const fn rx_queue_index(port: u32) -> u16 {
    if port == 0 { 0 } else { (2 * port + 2) as u16 }
}

/// `init_vqs()`'s transmit queue index for `port`: the receive one plus 1.
#[inline]
#[must_use]
pub const fn tx_queue_index(port: u32) -> u16 {
    rx_queue_index(port) + 1
}

/// The port of queue `index`, and whether it is the receive (`false`) or
/// transmit (`true`) queue; `None` for the control queues 2 and 3.
#[must_use]
pub const fn queue_port(index: u16) -> Option<(u32, bool)> {
    match index {
        0 | 1 => Some((0, index == 1)),
        2 | 3 => None,
        i => Some(((i as u32 - 2) / 2, i % 2 == 1)),
    }
}

/// The control queues (`__send_control_msg()`, `handle_control_message()`).
pub mod control {
    use pure_hw::wait::wait_for;
    use pure_hw::{DmaBuffer, Hal, Segment};

    use crate::console::wire::{
        BAD_ID, CONTROL_LEN, Control, ControlEvent, DEVICE_READY, PORT_OPEN, PORT_READY,
    };
    use crate::ctrl::Timeouts;
    use crate::error::{Error, Invalid, Wait};
    use crate::ring::{AddError, Slot, Virtqueue};

    /// `VIRTIO_CONSOLE_DEVICE_READY` for the whole device (`BAD_ID`).
    #[must_use]
    pub const fn device_ready(ok: bool) -> Control {
        Control::new(BAD_ID, DEVICE_READY, ok as u16)
    }
    /// `VIRTIO_CONSOLE_PORT_READY` for `port` (`add_port()`).
    #[must_use]
    pub const fn port_ready(port: u32, ok: bool) -> Control {
        Control::new(port, PORT_READY, ok as u16)
    }
    /// `VIRTIO_CONSOLE_PORT_OPEN` for `port` (`port_fops_open()` /
    /// `port_fops_release()`, `init_port_console()`).
    #[must_use]
    pub const fn port_open(port: u32, open: bool) -> Control {
        Control::new(port, PORT_OPEN, open as u16)
    }
    /// Write `msg` at `offset` into `buf`, sync, and describe it as one
    /// out-segment (`portdev->cpkt`).
    pub fn stage<D: DmaBuffer>(
        buf: &mut D,
        offset: usize,
        msg: &Control,
    ) -> Result<Segment, Invalid> {
        if buf.len() < offset + CONTROL_LEN {
            return Err(Invalid::BufferTooSmall {
                need: offset + CONTROL_LEN,
                have: buf.len(),
            });
        }
        buf.write_bytes(offset, &msg.encode());
        buf.sync_for_device(offset, CONTROL_LEN);
        Ok(Segment::new(buf.bus_addr_at(offset), CONTROL_LEN as u32))
    }
    /// `__send_control_msg()`: stage `msg`, add it to the control transmit
    /// queue, kick, and spin for the used entry with `token` (bounded by
    /// `Timeouts::ctrl_cmd`; Linux spins unbounded). The queue must carry
    /// nothing else.
    pub async fn send<H: Hal, D: DmaBuffer, T: Copy + PartialEq, Q: Virtqueue<T>>(
        hal: &H,
        cvq: &mut Q,
        buf: &mut D,
        offset: usize,
        msg: &Control,
        token: T,
        timeouts: &Timeouts,
    ) -> Result<(), Error> {
        let seg = stage(buf, offset, msg)?;
        match cvq.add(hal, &[seg], &[], token) {
            Ok(_) => {}
            Err(AddError::Full { .. }) => {
                return Err(Error::QueueUnavailable { index: cvq.index() });
            }
            Err(AddError::Invalid(i)) => return Err(i.into()),
            Err(AddError::Broken(f)) => return Err(f.into()),
        }
        cvq.kick(hal);
        let r = wait_for(hal, timeouts.ctrl_cmd, timeouts.ctrl_cmd_poll, || {
            if let Some(f) = cvq.fault() {
                return Some(Err(Error::QueueBroken(f)));
            }
            match cvq.poll_used(hal) {
                Some(u) if u.token == token => Some(Ok(())),
                _ => None,
            }
        })
        .await;
        match r {
            Ok(Ok(())) => Ok(()),
            Ok(Err(e)) => Err(e),
            Err(t) => Err(Error::timed_out(Wait::CtrlCommand, t)),
        }
    }
    /// Post one receive buffer on the control receive queue or a port's
    /// receive queue (`add_inbuf()`). The caller kicks.
    #[inline]
    pub fn post_buf<H: Hal, T: Copy, Q: Virtqueue<T>>(
        vq: &mut Q,
        hal: &H,
        seg: Segment,
        token: T,
    ) -> Result<Slot, AddError> {
        vq.add(hal, &[], &[seg], token)
    }
    /// Decode the control message a used receive buffer holds: `len` is the
    /// used length, clamped to the buffer.
    pub fn received<'a, D: DmaBuffer>(
        buf: &D,
        offset: usize,
        len: u32,
        scratch: &'a mut [u8],
    ) -> Option<ControlEvent<'a>> {
        let n = (len as usize)
            .min(scratch.len())
            .min(buf.len().saturating_sub(offset));
        buf.sync_for_cpu(offset, n);
        buf.read_bytes(offset, &mut scratch[..n]);
        ControlEvent::parse(&scratch[..n])
    }
}

/// A port's receive and transmit queues (`add_inbuf()`, `__send_to_port()`,
/// `put_chars()`).
pub mod port {
    use pure_hw::wait::wait_for;
    use pure_hw::{Hal, Segment};

    use crate::ctrl::Timeouts;
    use crate::error::{Error, Wait};
    use crate::ring::{AddError, Slot, Virtqueue};

    /// `__send_to_port(.., nonblock = true)`: add `data` as out-buffers.
    /// The caller kicks (`virtqueue_kick(out_vq)`) and reclaims the token
    /// from a later `poll_used` (`reclaim_consumed_buffers()`).
    #[inline]
    pub fn write<H: Hal, T: Copy, Q: Virtqueue<T>>(
        vq: &mut Q,
        hal: &H,
        data: &[Segment],
        token: T,
    ) -> Result<Slot, AddError> {
        vq.add(hal, data, &[], token)
    }
    /// `put_chars()` → `__send_to_port(.., nonblock = false)`: add, kick,
    /// spin until the host has consumed the buffer (bounded by
    /// `Timeouts::request`; Linux spins unbounded). Returns the bytes
    /// sent. The queue must carry nothing else.
    pub async fn write_sync<H: Hal, T: Copy + PartialEq, Q: Virtqueue<T>>(
        hal: &H,
        vq: &mut Q,
        data: &[Segment],
        token: T,
        timeouts: &Timeouts,
    ) -> Result<u32, Error> {
        match vq.add(hal, data, &[], token) {
            Ok(_) => {}
            Err(AddError::Full { .. }) => {
                return Err(Error::QueueUnavailable { index: vq.index() });
            }
            Err(AddError::Invalid(i)) => return Err(i.into()),
            Err(AddError::Broken(f)) => return Err(f.into()),
        }
        vq.kick(hal);
        let r = wait_for(hal, timeouts.request, timeouts.request_poll, || {
            if let Some(f) = vq.fault() {
                return Some(Err(Error::QueueBroken(f)));
            }
            match vq.poll_used(hal) {
                Some(u) if u.token == token => Some(Ok(())),
                _ => None,
            }
        })
        .await;
        match r {
            Ok(Ok(())) => Ok(data.iter().map(|s| s.len).sum()),
            Ok(Err(e)) => Err(e),
            Err(t) => Err(Error::timed_out(Wait::Request, t)),
        }
    }
    /// `get_inbuf()`: the bytes a used receive buffer holds, `min(len,
    /// size)`.
    #[inline]
    #[must_use]
    pub const fn received_len(used_len: u32, buf_len: u32) -> u32 {
        if used_len < buf_len {
            used_len
        } else {
            buf_len
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn queue_indices_follow_init_vqs() {
        assert_eq!((rx_queue_index(0), tx_queue_index(0)), (0, 1));
        assert_eq!((rx_queue_index(1), tx_queue_index(1)), (4, 5));
        assert_eq!((rx_queue_index(7), tx_queue_index(7)), (16, 17));
        assert_eq!(queue_port(0), Some((0, false)));
        assert_eq!(queue_port(1), Some((0, true)));
        assert_eq!(queue_port(2), None);
        assert_eq!(queue_port(3), None);
        assert_eq!(queue_port(4), Some((1, false)));
        assert_eq!(queue_port(17), Some((7, true)));
        let d = ConsoleDevice {
            features: ConsoleFeatures::MULTIPORT | ConsoleFeatures::SIZE,
            max_nr_ports: 3,
            cols: 80,
            rows: 25,
        };
        assert_eq!(d.num_queues(), 8);
        assert_eq!(d.rx_queue(2), Ok(6));
        assert_eq!(d.tx_queue(3), Err(Invalid::Port(3)));
        assert_eq!(d.ctrl_rx_queue(), Some(2));
        assert_eq!(d.size(), None, "multiport resizes by control message");
        let s = ConsoleDevice {
            features: ConsoleFeatures::SIZE,
            max_nr_ports: 1,
            cols: 80,
            rows: 25,
        };
        assert_eq!(s.num_queues(), 2);
        assert_eq!(s.size(), Some((80, 25)));
        assert_eq!(s.ctrl_tx_queue(), None);
        assert_eq!(
            control::device_ready(true),
            wire::Control::new(wire::BAD_ID, 0, 1)
        );
        assert_eq!(control::port_ready(2, false).event, wire::PORT_READY);
        assert_eq!(control::port_open(1, true).value, 1);
        assert_eq!(port::received_len(5000, 4096), 4096);
        assert!(ConsoleFeatures::LINUX.contains(ConsoleFeatures::MULTIPORT));
        assert!(
            wanted(Kind::Modern).has(F_EMERG_WRITE)
                && wanted(Kind::Legacy).has(wire::F_SIZE)
                && wanted(Kind::Legacy).has(wire::F_MULTIPORT)
        );
    }
}
