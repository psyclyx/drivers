//! PS/2 mouse packets (`psmouse_process_byte`, `psmouse_report_standard_*`
//! in `drivers/input/mouse/psmouse-base.c`).
//!
//! A bare PS/2 mouse sends three bytes per report; an IntelliMouse adds a
//! wheel byte; an IntelliMouse Explorer adds a wheel nibble and two more
//! buttons in that byte.

/// Which packet format the mouse speaks (`enum psmouse_type`, the three
/// generic protocols).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MouseProtocol {
    /// `PSMOUSE_PS2`: 3-byte packets, 3 buttons.
    #[default]
    Ps2,
    /// `PSMOUSE_IMPS`: 4-byte packets, the fourth a signed wheel delta.
    IntelliMouse,
    /// `PSMOUSE_IMEX`: 4-byte packets, wheel in the low nibble and two
    /// extra buttons in bits 4 and 5 of the fourth byte.
    Explorer,
}

impl MouseProtocol {
    /// Bytes per packet (`psmouse->pktsize`).
    #[inline(always)]
    #[must_use]
    pub const fn packet_size(self) -> usize {
        match self {
            MouseProtocol::Ps2 => 3,
            MouseProtocol::IntelliMouse | MouseProtocol::Explorer => 4,
        }
    }
    /// The id byte `PSMOUSE_CMD_GETID` returns for this protocol.
    #[inline(always)]
    #[must_use]
    pub const fn id(self) -> u8 {
        match self {
            MouseProtocol::Ps2 => 0,
            MouseProtocol::IntelliMouse => 3,
            MouseProtocol::Explorer => 4,
        }
    }
}

/// One decoded report.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MouseEvent {
    /// Horizontal motion (`REL_X`).
    pub dx: i16,
    /// Vertical motion (`REL_Y`, up is positive after Linux's negation).
    pub dy: i16,
    /// Vertical wheel (`REL_WHEEL`, Linux's sign: away from the user is positive).
    pub dz: i8,
    /// Horizontal wheel (`REL_HWHEEL`, Explorer 4.0 only).
    pub dh: i8,
    /// Button bits: 0 left, 1 right, 2 middle (`BTN_LEFT/RIGHT/MIDDLE`),
    /// 3 side, 4 extra (`BTN_SIDE/EXTRA`).
    pub buttons: u8,
}

impl MouseEvent {
    /// Left button.
    pub const LEFT: u8 = 1 << 0;
    /// Right button.
    pub const RIGHT: u8 = 1 << 1;
    /// Middle button.
    pub const MIDDLE: u8 = 1 << 2;
    /// Side button (Explorer).
    pub const SIDE: u8 = 1 << 3;
    /// Extra button (Explorer).
    pub const EXTRA: u8 = 1 << 4;
}

/// Is `b0` a plausible first byte of a packet? The PS/2 protocol fixes bit
/// 3 of the first byte to 1; a clear bit means the stream is out of sync
/// (`psmouse_process_byte`'s callers check `packet[0] & 0x08`; the
/// generic handler itself does not, so this is the model-side check the
/// driver's resync logic uses).
#[inline(always)]
#[must_use]
pub const fn first_byte_plausible(b0: u8) -> bool {
    b0 & 0x08 != 0
}

/// `psmouse_report_standard_motion`: 9-bit signed deltas from the
/// overflow-free encoding (a zero byte means zero even if the sign bit
/// says otherwise, as Linux does).
#[inline]
#[must_use]
pub const fn standard_motion(packet: &[u8]) -> (i16, i16) {
    let x = if packet[1] != 0 {
        packet[1] as i16 - (((packet[0] as i16) << 4) & 0x100)
    } else {
        0
    };
    let y = if packet[2] != 0 {
        packet[2] as i16 - (((packet[0] as i16) << 3) & 0x100)
    } else {
        0
    };
    (x, -y)
}

/// `sign_extend32(v, index)`: the low `index + 1` bits as a signed value.
#[inline(always)]
#[must_use]
const fn sign_extend(v: u8, index: u32) -> i8 {
    let shift = 7 - index;
    (v << shift).cast_signed() >> shift
}

/// Decode one full packet of `protocol` (`packet.len() ==
/// protocol.packet_size()`).
///
/// This is the hardware half of `psmouse_process_byte` for the generic
/// protocols: button bits, the standard motion, and the fourth byte as the
/// IntelliMouse wheel or the Explorer wheel/buttons. A4Tech's two-wheel
/// quirk (`psmouse_a4tech_2wheels`) is not applied.
#[inline]
#[must_use]
pub fn decode_packet(protocol: MouseProtocol, packet: &[u8]) -> MouseEvent {
    debug_assert!(packet.len() >= protocol.packet_size());
    let (dx, dy) = standard_motion(packet);
    let mut e = MouseEvent {
        dx,
        dy,
        dz: 0,
        dh: 0,
        buttons: packet[0] & 0x07,
    };
    match protocol {
        MouseProtocol::Ps2 => {}
        MouseProtocol::IntelliMouse => e.dz = packet[3].cast_signed().wrapping_neg(),
        MouseProtocol::Explorer => match packet[3] & 0xc0 {
            0x80 => e.dz = sign_extend(packet[3], 5).wrapping_neg(),
            0x40 => e.dh = sign_extend(packet[3], 5).wrapping_neg(),
            _ => {
                e.dz = sign_extend(packet[3], 3).wrapping_neg();
                if packet[3] & 0x10 != 0 {
                    e.buttons |= MouseEvent::SIDE;
                }
                if packet[3] & 0x20 != 0 {
                    e.buttons |= MouseEvent::EXTRA;
                }
            }
        },
    }
    e
}

/// Build the packet a mouse of `protocol` would send for this motion (the
/// inverse of [`decode_packet`] for in-range values; used by models and
/// tests). Deltas are clamped to `-255..=255` (a zero byte with the sign
/// bit set decodes as 0 in Linux, so -256 has no encoding), wheels to
/// their fields.
#[must_use]
pub fn encode_packet(protocol: MouseProtocol, e: MouseEvent) -> [u8; 4] {
    let dx = e.dx.clamp(-255, 255);
    let dy = (-e.dy).clamp(-255, 255);
    let mut b0 = 0x08 | (e.buttons & 0x07);
    if dx < 0 {
        b0 |= 0x10;
    }
    if dy < 0 {
        b0 |= 0x20;
    }
    let mut p = [b0, dx.cast_unsigned() as u8, dy.cast_unsigned() as u8, 0];
    match protocol {
        MouseProtocol::Ps2 => {}
        MouseProtocol::IntelliMouse => p[3] = e.dz.wrapping_neg().cast_unsigned(),
        MouseProtocol::Explorer => {
            let z = (-i16::from(e.dz)).clamp(-8, 7).cast_unsigned() as u8 & 0x0f;
            p[3] = z;
            if e.buttons & MouseEvent::SIDE != 0 {
                p[3] |= 0x10;
            }
            if e.buttons & MouseEvent::EXTRA != 0 {
                p[3] |= 0x20;
            }
        }
    }
    p
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn standard_packet() {
        // Left button, dx = -3, dy = +5 (device sends y up as positive; Linux negates).
        let e = decode_packet(MouseProtocol::Ps2, &[0x19, 0xfd, 0x05]);
        assert_eq!(e.buttons, MouseEvent::LEFT);
        assert_eq!((e.dx, e.dy), (-3, -5));
        let e = decode_packet(MouseProtocol::IntelliMouse, &[0x08, 1, 0, 0xff]);
        assert_eq!((e.dx, e.dy, e.dz), (1, 0, 1));
        let e = decode_packet(MouseProtocol::Explorer, &[0x08, 0, 0, 0x31]);
        assert_eq!(e.dz, -1);
        assert_eq!(e.buttons, MouseEvent::SIDE | MouseEvent::EXTRA);
        let e = decode_packet(MouseProtocol::Explorer, &[0x08, 0, 0, 0x7e]);
        assert_eq!(e.dh, 2);
        assert_eq!(e.buttons, 0);
        assert!(first_byte_plausible(0x08) && !first_byte_plausible(0x07));
        assert_eq!(MouseProtocol::Explorer.id(), 4);
        assert_eq!(MouseProtocol::Ps2.packet_size(), 3);
    }

    proptest! {
        #[test]
        fn encode_decode_roundtrip(dx in -255i16..=255, dy in -255i16..=255, dz in -7i8..=7, buttons in 0u8..32, proto in 0u8..3) {
            let protocol = [MouseProtocol::Ps2, MouseProtocol::IntelliMouse, MouseProtocol::Explorer][usize::from(proto)];
            let buttons = if protocol == MouseProtocol::Explorer { buttons } else { buttons & 7 };
            let dz = if protocol == MouseProtocol::Ps2 { 0 } else { dz };
            let want = MouseEvent { dx, dy, dz, dh: 0, buttons };
            let p = encode_packet(protocol, want);
            let got = decode_packet(protocol, &p[..protocol.packet_size()]);
            prop_assert_eq!(got, want);
        }
    }
}
