//! virtio-input (VIRTIO 1.2 §5.8; Linux `drivers/virtio/virtio_input.c`):
//! the configuration-space queries of `virtinput_probe()` (name, serial,
//! device ids, property bits, the event-code bitmap of each event type,
//! absolute-axis info), the event queue the device fills with
//! `virtio_input_event`s and the status queue the driver sends LED and
//! similar events down.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | `virtio_input_config` offsets and select codes, `virtio_input_event`, `absinfo`, `devids`, the `EV_*` codes and counts, bitmap helpers |
//! | here | [`InputDevice`] (probe, the bitmaps, `abs_info`), [`post_event_buf`], [`send_status`], [`event_at`] |
//!
//! There is no feature bit and no control queue. Events arrive one per
//! 8-byte in-buffer; Linux posts 64 (`vi->evts[64]`) and re-posts each as
//! it is consumed (`virtinput_recv_events()`).

pub mod wire;

use hw::{Barrier, DmaBuffer, Segment};

use crate::ctrl::Controller;
use crate::error::{Invalid, Result, Unsupported};
use crate::features::Features;
use crate::input::wire::{
    AbsInfo, CFG_ABS_INFO, CFG_EV_BITS, CFG_ID_DEVIDS, CFG_ID_NAME, CFG_ID_SERIAL, CFG_PROP_BITS,
    DEVIDS_LEN, DevIds, EVENT_LEN, Event, bit_set, config, ev,
};
use crate::pci::{Kind, Transport};
use crate::ring::{AddError, Slot, Virtqueue};

/// The event queue (`vi->evt`, `"events"`): device to driver.
pub const EVENT_QUEUE: u16 = 0;
/// The status queue (`vi->sts`, `"status"`): driver to device.
pub const STATUS_QUEUE: u16 = 1;
/// Virtqueues a virtio-input has (`virtinput_init_vqs()`).
pub const NUM_QUEUES: u16 = 2;
/// Event buffers Linux keeps posted (`vi->evts[64]`).
pub const EVENT_BUFS: usize = 64;
/// Longest name or serial kept (`vi->name[64]`, `vi->serial[64]`).
pub const NAME_LEN: usize = 64;

/// The features to ask for: none (`features[]` is empty).
#[must_use]
pub fn wanted(_kind: Kind) -> Features {
    Features::NONE
}

/// A bitmap read from the configuration window: `N` bytes of room, of
/// which the device reported `len`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bitmap<const N: usize> {
    bytes: [u8; N],
    len: u8,
}

impl<const N: usize> Default for Bitmap<N> {
    fn default() -> Self {
        Self {
            bytes: [0; N],
            len: 0,
        }
    }
}

impl<const N: usize> Bitmap<N> {
    /// Is `bit` set (clear beyond what the device reported)?
    #[inline]
    #[must_use]
    pub fn is_set(&self, bit: usize) -> bool {
        bit_set(&self.bytes[..self.len as usize], bit)
    }
    /// The bytes the device reported.
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }
    /// Did the device report anything for this bitmap (`size != 0`)?
    #[must_use]
    pub const fn present(&self) -> bool {
        self.len != 0
    }
    /// Set bits, ascending.
    pub fn iter(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.len as usize * 8).filter(move |b| self.is_set(*b))
    }
}

/// A string from the configuration window (name or serial).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Str {
    bytes: [u8; NAME_LEN],
    len: u8,
}

impl Default for Str {
    fn default() -> Self {
        Self {
            bytes: [0; NAME_LEN],
            len: 0,
        }
    }
}

impl Str {
    /// The bytes (not NUL-terminated).
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }
    /// As text, if UTF-8.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        core::str::from_utf8(self.as_bytes()).ok()
    }
}

/// The pure state of a virtio-input device after `virtinput_probe()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct InputDevice {
    name: Str,
    serial: Str,
    ids: DevIds,
    props: Bitmap<4>,
    ev_types: u32,
    keys: Bitmap<96>,
    rel: Bitmap<2>,
    abs: Bitmap<8>,
    msc: Bitmap<1>,
    sw: Bitmap<3>,
    led: Bitmap<2>,
    snd: Bitmap<1>,
}

/// `virtinput_cfg_select()`: write `select`/`subsel`, read back `size`.
fn cfg_select<X: Transport>(x: &X, select: u8, subsel: u8) -> u8 {
    x.config_write8(config::SELECT, select);
    x.config_write8(config::SUBSEL, subsel);
    x.config_read8(config::SIZE)
}

/// `virtio_cread_bytes(.., u.string, ..)` after a select: up to `N` bytes.
fn cfg_string<X: Transport>(x: &X, select: u8) -> Str {
    let size = (cfg_select(x, select, 0) as usize).min(NAME_LEN);
    let mut s = Str::default();
    for (i, b) in s.bytes.iter_mut().enumerate().take(size) {
        *b = x.config_read8(config::U + i);
    }
    s.len = size as u8;
    s
}

/// `virtinput_cfg_bits()`: the bitmap for `select`/`subsel`, up to `N`
/// bytes.
fn cfg_bits<X: Transport, const N: usize>(x: &X, select: u8, subsel: u8) -> Bitmap<N> {
    let size = (cfg_select(x, select, subsel) as usize).min(N);
    let mut b = Bitmap::<N>::default();
    for (i, v) in b.bytes.iter_mut().enumerate().take(size) {
        *v = x.config_read8(config::U + i);
    }
    b.len = size as u8;
    b
}

impl InputDevice {
    /// `virtinput_probe()`'s configuration queries. Requires
    /// `VIRTIO_F_VERSION_1` (Linux refuses a legacy device with
    /// `-ENODEV`). The queries write `select`/`subsel`, so they go through
    /// the transport directly rather than the generation loop.
    pub fn identify<X: Transport>(ctrl: &Controller<X>) -> Result<Self> {
        if !ctrl.features().contains(Features::VERSION_1) {
            return Err(Unsupported::NoVersion1.into());
        }
        let x = ctrl.transport();
        let name = cfg_string(x, CFG_ID_NAME);
        let serial = cfg_string(x, CFG_ID_SERIAL);
        let ids = if usize::from(cfg_select(x, CFG_ID_DEVIDS, 0)) >= DEVIDS_LEN {
            let mut b = [0u8; DEVIDS_LEN];
            for (i, v) in b.iter_mut().enumerate() {
                *v = x.config_read8(config::U + i);
            }
            DevIds::decode(&b)
        } else {
            DevIds {
                bustype: ev::BUS_VIRTUAL,
                ..DevIds::default()
            }
        };
        let props = cfg_bits::<X, 4>(x, CFG_PROP_BITS, 0);
        let mut ev_types = 0u32;
        if cfg_select(x, CFG_EV_BITS, ev::REP as u8) != 0 {
            ev_types |= 1 << ev::REP;
        }
        let keys = cfg_bits::<X, 96>(x, CFG_EV_BITS, ev::KEY as u8);
        let rel = cfg_bits::<X, 2>(x, CFG_EV_BITS, ev::REL as u8);
        let abs = cfg_bits::<X, 8>(x, CFG_EV_BITS, ev::ABS as u8);
        let msc = cfg_bits::<X, 1>(x, CFG_EV_BITS, ev::MSC as u8);
        let sw = cfg_bits::<X, 3>(x, CFG_EV_BITS, ev::SW as u8);
        let led = cfg_bits::<X, 2>(x, CFG_EV_BITS, ev::LED as u8);
        let snd = cfg_bits::<X, 1>(x, CFG_EV_BITS, ev::SND as u8);
        // "if (select == VIRTIO_INPUT_CFG_EV_BITS) __set_bit(subsel, evbit)"
        // for every type whose bitmap had a size.
        for (t, present) in [
            (ev::KEY, keys.present()),
            (ev::REL, rel.present()),
            (ev::ABS, abs.present()),
            (ev::MSC, msc.present()),
            (ev::SW, sw.present()),
            (ev::LED, led.present()),
            (ev::SND, snd.present()),
        ] {
            if present {
                ev_types |= 1 << t;
            }
        }
        Ok(Self {
            name,
            serial,
            ids,
            props,
            ev_types,
            keys,
            rel,
            abs,
            msc,
            sw,
            led,
            snd,
        })
    }

    /// `vi->name`.
    #[must_use]
    pub const fn name(&self) -> &Str {
        &self.name
    }
    /// `vi->serial`.
    #[must_use]
    pub const fn serial(&self) -> &Str {
        &self.serial
    }
    /// `idev->id`.
    #[must_use]
    pub const fn ids(&self) -> DevIds {
        self.ids
    }
    /// `idev->propbit`.
    #[must_use]
    pub const fn props(&self) -> &Bitmap<4> {
        &self.props
    }
    /// `idev->evbit` as a mask: does the device emit events of `type_`?
    #[must_use]
    pub const fn has_type(&self, type_: u16) -> bool {
        type_ <= ev::MAX && self.ev_types & (1 << type_) != 0
    }
    /// `idev->keybit`.
    #[must_use]
    pub const fn keys(&self) -> &Bitmap<96> {
        &self.keys
    }
    /// `idev->relbit`.
    #[must_use]
    pub const fn rel(&self) -> &Bitmap<2> {
        &self.rel
    }
    /// `idev->absbit`.
    #[must_use]
    pub const fn abs(&self) -> &Bitmap<8> {
        &self.abs
    }
    /// `idev->mscbit`.
    #[must_use]
    pub const fn msc(&self) -> &Bitmap<1> {
        &self.msc
    }
    /// `idev->swbit`.
    #[must_use]
    pub const fn sw(&self) -> &Bitmap<3> {
        &self.sw
    }
    /// `idev->ledbit`.
    #[must_use]
    pub const fn led(&self) -> &Bitmap<2> {
        &self.led
    }
    /// `idev->sndbit`.
    #[must_use]
    pub const fn snd(&self) -> &Bitmap<1> {
        &self.snd
    }
    /// `virtinput_cfg_abs()`: the parameters of absolute axis `axis`, or
    /// `None` when the device does not report it.
    pub fn abs_info<X: Transport>(&self, ctrl: &Controller<X>, axis: u16) -> Option<AbsInfo> {
        if !self.abs.is_set(axis as usize) {
            return None;
        }
        let x = ctrl.transport();
        cfg_select(x, CFG_ABS_INFO, axis as u8);
        Some(AbsInfo {
            min: x.config_read32(config::ABS_MIN),
            max: x.config_read32(config::ABS_MAX),
            fuzz: x.config_read32(config::ABS_FUZZ),
            flat: x.config_read32(config::ABS_FLAT),
            res: x.config_read32(config::ABS_RES),
        })
    }
    /// Multi-touch slots (`input_mt_init_slots(.., abs_max(ABS_MT_SLOT) +
    /// 1, ..)`), if the device has `ABS_MT_SLOT`.
    pub fn mt_slots<X: Transport>(&self, ctrl: &Controller<X>) -> Option<u32> {
        self.abs_info(ctrl, ev::ABS_MT_SLOT)
            .map(|a| a.max.wrapping_add(1))
    }
}

/// `virtinput_queue_evtbuf()`: post one 8-byte in-buffer on the event
/// queue. `seg.len` must be [`EVENT_LEN`].
#[inline]
pub fn post_event_buf<B: Barrier + ?Sized, T: Copy, Q: Virtqueue<T>>(
    vq: &mut Q,
    hal: &B,
    seg: Segment,
    token: T,
) -> Result<Slot, AddError> {
    if seg.len != EVENT_LEN as u32 {
        return Err(Invalid::Length(seg.len).into());
    }
    vq.add(hal, &[], &[seg], token)
}

/// The event the device wrote into a buffer at `offset` (after its used
/// entry came back).
#[inline]
pub fn event_at<D: DmaBuffer>(buf: &D, offset: usize) -> Event {
    buf.sync_for_cpu(offset, EVENT_LEN);
    let mut b = [0u8; EVENT_LEN];
    buf.read_bytes(offset, &mut b);
    Event::decode(&b)
}

/// `virtinput_send_status()`: write `event` at `offset` into `buf`, sync,
/// add it as one out-buffer on the status queue. The caller kicks.
#[inline]
pub fn send_status<B: Barrier + ?Sized, D: DmaBuffer, T: Copy, Q: Virtqueue<T>>(
    vq: &mut Q,
    hal: &B,
    buf: &mut D,
    offset: usize,
    event: &Event,
    token: T,
) -> Result<Slot, AddError> {
    if buf.len() < offset + EVENT_LEN {
        return Err(Invalid::BufferTooSmall {
            need: offset + EVENT_LEN,
            have: buf.len(),
        }
        .into());
    }
    buf.write_bytes(offset, &event.encode());
    buf.sync_for_device(offset, EVENT_LEN);
    vq.add(
        hal,
        &[Segment::new(buf.bus_addr_at(offset), EVENT_LEN as u32)],
        &[],
        token,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use hw::dma::HostDma;
    use std::vec;

    #[test]
    fn bitmaps_and_strings() {
        let mut b = Bitmap::<4>::default();
        assert!(!b.present() && !b.is_set(0));
        b.bytes = [0x02, 0x80, 0xff, 0x01];
        b.len = 2;
        assert!(b.present());
        assert!(b.is_set(1) && b.is_set(15));
        assert!(!b.is_set(16), "beyond the reported size");
        assert_eq!(b.iter().collect::<std::vec::Vec<_>>(), [1, 15]);
        assert_eq!(b.bytes(), &[0x02, 0x80]);
        let mut s = Str::default();
        s.bytes[..5].copy_from_slice(b"hello");
        s.len = 5;
        assert_eq!(s.as_str(), Some("hello"));
        let d = InputDevice::default();
        assert!(!d.has_type(ev::KEY) && !d.has_type(0xffff));
        assert_eq!(wanted(Kind::Modern), Features::NONE);
        let mut buf = HostDma::new(vec![0u8; 16], BusAddr(0x100));
        buf.write_bytes(8, &Event::new(ev::KEY, ev::KEY_A, 1).encode());
        assert_eq!(event_at(&buf, 8), Event::new(ev::KEY, ev::KEY_A, 1));
    }
}
