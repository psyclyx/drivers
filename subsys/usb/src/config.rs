//! Configuration descriptor parsing with Linux's tolerant rules
//! (`drivers/usb/core/config.c`: `usb_parse_configuration`,
//! `usb_parse_interface`, `usb_parse_endpoint`,
//! `usb_parse_ss_endpoint_companion`).
//!
//! The blob a device returns to GET_DESCRIPTOR(CONFIGURATION) is treated
//! the way Linux treats it: nothing in it is trusted, every out-of-range
//! field is fixed up or the descriptor skipped, and each fix-up is
//! reported as a [`Notice`] (Linux's `dev_notice` lines) so a test can
//! assert exactly which rules fired.
//!
//! Because this crate does not allocate, parsing is an iterator over
//! [`ConfigItem`]s rather than a tree: the caller keeps what it needs (an
//! endpoint list, the extra-descriptor byte ranges of an interface) or uses
//! [`Configuration`], a fixed-capacity collector. Byte ranges into the
//! source are returned instead of slices so the same parser runs over a
//! DMA buffer the device wrote.

use core::ops::Range;

use hw::ByteSource;

use crate::quirks::{Quirks, endpoint_ignored};
use crate::wire::ch9::{
    ConfigDescriptor, EndpointDescriptor, InterfaceAssociation, InterfaceDescriptor, Speed,
    SsEndpointCompanion, TransferKind, descriptor,
};

/// `USB_MAXINTERFACES`.
pub const MAX_INTERFACES: usize = 32;
/// `USB_MAXALTSETTING`.
pub const MAX_ALTSETTING: u8 = 128;
/// `USB_MAXENDPOINTS`.
pub const MAX_ENDPOINTS: u8 = 30;
/// `USB_MAXIADS`.
pub const MAX_IADS: usize = MAX_INTERFACES / 2;
/// `USB_MAXCONFIG`: configurations a device may claim.
pub const MAX_CONFIG: u8 = 8;

/// What the parser needs to know about the device (`udev->speed`,
/// `udev->descriptor.bcdUSB`, `udev->quirks`, and the ids the
/// endpoint-ignore table is keyed on).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParseContext {
    /// Device speed (the max-packet and interval tables depend on it).
    pub speed: Speed,
    /// bcdUSB (eUSB2 devices report 0x0220 and may have zero max packets).
    pub bcd_usb: u16,
    /// Device quirks (`HONOR_BNUMINTERFACES`, `ENDPOINT_IGNORE`,
    /// `LINEAR_*_INTR_BINTERVAL`).
    pub quirks: Quirks,
    /// idVendor, for the endpoint-ignore table.
    pub vendor_id: u16,
    /// idProduct, for the endpoint-ignore table.
    pub product_id: u16,
}

impl ParseContext {
    /// A context with no quirks.
    #[must_use]
    pub const fn new(speed: Speed, bcd_usb: u16) -> Self {
        Self {
            speed,
            bcd_usb,
            quirks: Quirks::NONE,
            vendor_id: 0,
            product_id: 0,
        }
    }
}

/// Why the blob is unusable (`usb_parse_configuration` returns `-EINVAL`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConfigError {
    /// "invalid descriptor for config index": wrong type, `bLength < 9`
    /// or `bLength > size`.
    InvalidConfigDescriptor {
        /// bDescriptorType seen.
        desc_type: u8,
        /// bLength seen.
        length: u8,
    },
}

/// A `dev_notice` Linux would have logged: a rule fired and something was
/// fixed up or skipped. Offsets are into the parsed blob.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Notice {
    /// "config has too many interfaces: n, using maximum allowed".
    TooManyInterfaces(u8),
    /// "config descriptor has n excess bytes, ignoring".
    ExcessBytes(u8),
    /// "config has an invalid descriptor of length n, skipping remainder".
    InvalidDescriptor {
        /// Offset of the bad header.
        offset: usize,
        /// Its bLength.
        length: u8,
    },
    /// "config has an invalid interface descriptor of length n, skipping".
    InvalidInterfaceDescriptor {
        /// Offset.
        offset: usize,
        /// bLength.
        length: u8,
    },
    /// `USB_QUIRK_HONOR_BNUMINTERFACES`: "more interface descriptors than
    /// it declares in bNumInterfaces, ignoring interface number".
    ExtraInterfaceIgnored(u8),
    /// "config has an invalid interface number: n but max is m".
    InvalidInterfaceNumber {
        /// bInterfaceNumber.
        number: u8,
        /// bNumInterfaces - 1.
        max: u8,
    },
    /// "invalid interface association descriptor of length n, skipping".
    InvalidIad {
        /// Offset.
        offset: usize,
        /// bLength.
        length: u8,
    },
    /// "found more Interface Association Descriptors than allocated for".
    TooManyIads,
    /// "config contains an unexpected descriptor of type 0x%X, skipping".
    UnexpectedDescriptor(u8),
    /// "config has n interfaces, different from the descriptor's value: m".
    InterfaceCountMismatch {
        /// Interfaces found.
        found: u8,
        /// bNumInterfaces.
        declared: u8,
    },
    /// "config has no interfaces?".
    NoInterfaces,
    /// "config has no interface number n".
    MissingInterfaceNumber(u8),
    /// "too many alternate settings for config interface: n, using maximum".
    TooManyAltsettings {
        /// Interface.
        interface: u8,
        /// Count seen.
        count: u8,
    },
    /// "Duplicate descriptor for config interface altsetting, skipping".
    DuplicateAltsetting {
        /// Interface.
        interface: u8,
        /// bAlternateSetting.
        altsetting: u8,
    },
    /// "too many endpoints for config interface altsetting: n, using maximum".
    TooManyEndpoints {
        /// Interface.
        interface: u8,
        /// bNumEndpoints.
        count: u8,
    },
    /// "has n endpoint descriptors, different from the interface
    /// descriptor's value: m".
    EndpointCountMismatch {
        /// Interface.
        interface: u8,
        /// Endpoints found.
        found: u8,
        /// bNumEndpoints.
        declared: u8,
    },
    /// "has an invalid endpoint descriptor of length n, skipping".
    InvalidEndpointDescriptor {
        /// Offset.
        offset: usize,
        /// bLength.
        length: u8,
    },
    /// "has an invalid descriptor for endpoint zero, skipping".
    EndpointZero,
    /// "has an endpoint descriptor with address 0x%X, changing to 0x%X".
    EndpointAddressFixed {
        /// bEndpointAddress as sent.
        from: u8,
        /// With the reserved bits cleared.
        to: u8,
    },
    /// "has a duplicate endpoint with address 0x%X, skipping".
    DuplicateEndpoint(u8),
    /// `USB_QUIRK_ENDPOINT_IGNORE`: "has an ignored endpoint with address".
    IgnoredEndpoint(u8),
    /// "endpoint 0x%X has an invalid bInterval n, changing to m".
    InvalidInterval {
        /// Endpoint address.
        address: u8,
        /// bInterval as sent.
        from: u8,
        /// Replacement.
        to: u8,
    },
    /// "endpoint 0x%X is Bulk; changing to Interrupt" (low-speed device).
    BulkOnLowSpeed(u8),
    /// "endpoint 0x%X has invalid wMaxPacketSize 0".
    ZeroMaxPacket(u8),
    /// "endpoint 0x%X has invalid maxpacket n, setting to m".
    MaxPacketClamped {
        /// Endpoint address.
        address: u8,
        /// wMaxPacketSize bits 10:0 as sent.
        from: u16,
        /// The speed's limit.
        to: u16,
    },
    /// "bulk endpoint 0x%X has invalid maxpacket n" (high speed, not 512;
    /// a warning only).
    HighSpeedBulkMaxPacket {
        /// Endpoint address.
        address: u8,
        /// The value kept.
        maxp: u16,
    },
    /// "invalid SuperSpeed endpoint companion descriptor of length n,
    /// skipping".
    SsCompanionTooShort(u8),
    /// "No SuperSpeed endpoint companion ... using minimum values".
    SsCompanionMissing(u8),
    /// "Control endpoint with bMaxBurst = n ... setting to zero" or
    /// "Endpoint with bMaxBurst = n ... setting to 15".
    SsMaxBurstFixed {
        /// Endpoint address.
        address: u8,
        /// bMaxBurst as sent.
        from: u8,
        /// Replacement.
        to: u8,
    },
    /// "endpoint with bmAttributes = n ... setting to zero" / "more than
    /// 65536 streams ... setting to max" / "Mult of n ... setting to 3".
    SsAttributesFixed {
        /// Endpoint address.
        address: u8,
        /// bmAttributes as sent.
        from: u8,
        /// Replacement.
        to: u8,
    },
    /// "endpoint with wBytesPerInterval of n ... setting to m".
    SsBytesPerIntervalFixed {
        /// Endpoint address.
        address: u8,
        /// As sent.
        from: u16,
        /// Replacement.
        to: u16,
    },
    /// "Invalid SuperSpeedPlus isoc endpoint companion".
    SspIsocCompanionInvalid(u8),
    /// "config interface has no altsetting n" (the altsetting numbers
    /// present are not 0..count).
    MissingAltsetting {
        /// Interface.
        interface: u8,
        /// The absent bAlternateSetting.
        altsetting: u8,
    },
}

/// One thing the parser found, in blob order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ConfigItem {
    /// The configuration descriptor, with `total_length` reduced to the
    /// bytes the pre-scan accepted (Linux rewrites `wTotalLength`) and
    /// `num_interfaces` to the interfaces found. `extra` is the range of
    /// class/vendor descriptors between it and the first interface.
    Config {
        /// The header, fixed up.
        desc: ConfigDescriptor,
        /// Class-specific descriptors following the header.
        extra: Range<usize>,
    },
    /// An Interface Association descriptor. Like Linux's
    /// `config->intf_assoc[]` the first 16 are kept, in blob order, and
    /// reported right after [`ConfigItem::Config`].
    Iad(InterfaceAssociation),
    /// An interface altsetting that was accepted.
    Interface {
        /// The descriptor (`bNumEndpoints` as declared; the accepted
        /// count follows in `EndpointCountMismatch` if it differs).
        desc: InterfaceDescriptor,
        /// Class-specific descriptors between it and its first endpoint
        /// (`alt->extra`).
        extra: Range<usize>,
    },
    /// An endpoint that was accepted, after fix-ups.
    Endpoint {
        /// Interface it belongs to.
        interface: u8,
        /// Altsetting it belongs to.
        altsetting: u8,
        /// The descriptor, fixed up.
        desc: EndpointDescriptor,
        /// Its SuperSpeed companion (parsed or synthesised) on a SuperSpeed
        /// device, `None` otherwise.
        companion: Option<SsEndpointCompanion>,
        /// Class-specific descriptors following it (`endpoint->extra`).
        extra: Range<usize>,
    },
    /// A rule fired.
    Notice(Notice),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Config,
    Iads,
    Interfaces,
    Endpoints,
    Final,
    Done,
}

/// Highest legal wMaxPacketSize per transfer type and speed
/// (`low/full/high/super_speed_maxpacket_maxes[]`).
#[must_use]
pub const fn maxpacket_limit(speed: Speed, kind: TransferKind) -> u16 {
    match (speed, kind) {
        (Speed::Low, TransferKind::Control | TransferKind::Interrupt) => 8,
        (Speed::Low, _) => 0,
        (Speed::Full, TransferKind::Isochronous) => 1023,
        (Speed::Full, _) | (Speed::High, TransferKind::Control) => 64,
        (Speed::Super | Speed::SuperPlus, TransferKind::Control) => 512,
        // High speed: "Bulk should be 512, but some devices use 1024: we
        // will warn".
        (Speed::High | Speed::Super | Speed::SuperPlus, _) => 1024,
    }
}

/// Linux `fls()`: index of the highest set bit, 1-based; 0 for 0.
#[inline]
#[must_use]
pub const fn fls(v: u32) -> u8 {
    (32 - v.leading_zeros()) as u8
}

/// The bInterval fix-up of `usb_parse_endpoint`: `(min, max, default)`
/// for the endpoint's kind at the device speed, with the two
/// `LINEAR_*_INTR_BINTERVAL` quirks folded in. Returns the interval to
/// store and whether it changed.
#[must_use]
pub const fn fix_interval(
    kind: TransferKind,
    speed: Speed,
    b_interval: u8,
    quirks: Quirks,
) -> (u8, bool) {
    let (mut lo, mut hi, mut def) = (0u8, 255u8, b_interval);
    match kind {
        TransferKind::Interrupt => {
            lo = 1;
            match speed {
                Speed::SuperPlus | Speed::Super | Speed::High => {
                    // FS-style intervals on HS endpoints: fix them, else 8 ms.
                    def = fls(b_interval as u32 * 8);
                    if def == 0 {
                        def = 7;
                    }
                    hi = 16;
                    if quirks.contains(Quirks::LINEAR_FRAME_INTR_BINTERVAL) {
                        let n = fls(b_interval as u32) + 3;
                        def = if n < lo {
                            lo
                        } else if n > hi {
                            hi
                        } else {
                            n
                        };
                        lo = def;
                        hi = def;
                    }
                    if quirks.contains(Quirks::LINEAR_UFRAME_INTR_BINTERVAL) {
                        let n = fls(b_interval as u32);
                        def = if n < lo {
                            lo
                        } else if n > hi {
                            hi
                        } else {
                            n
                        };
                        lo = def;
                        hi = def;
                    }
                }
                Speed::Full | Speed::Low => def = 10,
            }
        }
        TransferKind::Isochronous => {
            lo = 1;
            hi = 16;
            def = match speed {
                Speed::High => 7,
                _ => 4,
            };
        }
        TransferKind::Control | TransferKind::Bulk => {}
    }
    if b_interval < lo || b_interval > hi {
        (def, true)
    } else {
        (b_interval, false)
    }
}

/// Bounded FIFO of notices awaiting delivery.
#[derive(Debug, Clone, Copy)]
struct Pending {
    items: [Option<Notice>; 8],
    head: u8,
    len: u8,
}

impl Pending {
    const fn new() -> Self {
        Self {
            items: [None; 8],
            head: 0,
            len: 0,
        }
    }
    fn push(&mut self, n: Notice) {
        if usize::from(self.len) < self.items.len() {
            let i = (usize::from(self.head) + usize::from(self.len)) % self.items.len();
            self.items[i] = Some(n);
            self.len += 1;
        }
    }
    fn pop(&mut self) -> Option<Notice> {
        if self.len == 0 {
            return None;
        }
        let n = self.items[usize::from(self.head)].take();
        self.head = ((usize::from(self.head) + 1) % self.items.len()) as u8;
        self.len -= 1;
        n
    }
}

/// The parser: an iterator over [`ConfigItem`]s.
pub struct ConfigParser<'a, B: ?Sized> {
    src: &'a B,
    ctx: ParseContext,
    /// Bytes accepted by the pre-scan (Linux `size` after the loop).
    end: usize,
    pos: usize,
    phase: Phase,
    pending: Pending,
    /// An endpoint item waiting behind the notices its fix-ups raised.
    stashed: Option<ConfigItem>,
    config: ConfigDescriptor,
    /// Interface numbers in order of first appearance.
    inums: [u8; MAX_INTERFACES],
    /// Altsettings counted per interface in the pre-scan.
    nalts: [u8; MAX_INTERFACES],
    /// Altsettings accepted per interface in the second pass.
    alts_done: [u8; MAX_INTERFACES],
    /// Which bAlternateSetting values each interface has (256 bits).
    alt_bits: [[u128; 2]; MAX_INTERFACES],
    /// Endpoint addresses used by each interface over all its altsettings:
    /// bit `n` OUT `n`, bit `16 + n` IN `n`.
    ep_mask: [u32; MAX_INTERFACES],
    /// Endpoint numbers of control endpoints per interface (bit `n`).
    ctrl_mask: [u16; MAX_INTERFACES],
    nintf: u8,
    /// Index into `inums` of the interface being parsed.
    cur_if: u8,
    cur_alt: u8,
    cur_alt_ep_mask: u32,
    cur_alt_ctrl_mask: u16,
    /// Endpoints to accept for the current altsetting and how many were.
    num_ep: u8,
    num_ep_orig: u8,
    ep_count: u8,
    /// Final-phase cursors.
    fin_if: u8,
    fin_alt: u16,
    /// Offsets of the IADs the pre-scan kept (`config->intf_assoc[]`).
    iads: [u16; MAX_IADS],
    iad_count: u8,
    iad_next: u8,
}

impl<'a, B: ByteSource + ?Sized> ConfigParser<'a, B> {
    /// Parse `src[..len]` (Linux `usb_parse_configuration`); the pre-scan
    /// runs here, the rest as the iterator is driven.
    pub fn new(src: &'a B, len: usize, ctx: ParseContext) -> Result<Self, ConfigError> {
        let len = len.min(src.len());
        let mut p = Self {
            src,
            ctx,
            end: len,
            pos: 0,
            phase: Phase::Config,
            pending: Pending::new(),
            stashed: None,
            config: ConfigDescriptor::default(),
            inums: [0; MAX_INTERFACES],
            nalts: [0; MAX_INTERFACES],
            alts_done: [0; MAX_INTERFACES],
            alt_bits: [[0; 2]; MAX_INTERFACES],
            ep_mask: [0; MAX_INTERFACES],
            ctrl_mask: [0; MAX_INTERFACES],
            nintf: 0,
            cur_if: 0,
            cur_alt: 0,
            cur_alt_ep_mask: 0,
            cur_alt_ctrl_mask: 0,
            num_ep: 0,
            num_ep_orig: 0,
            ep_count: 0,
            fin_if: 0,
            fin_alt: 0,
            iads: [0; MAX_IADS],
            iad_count: 0,
            iad_next: 0,
        };
        p.prescan()?;
        Ok(p)
    }

    fn at(&self, i: usize) -> u8 {
        if i < self.end { self.src.u8_at(i) } else { 0 }
    }

    fn prescan(&mut self) -> Result<(), ConfigError> {
        let size = self.end;
        let desc_type = self.at(1);
        let length = self.at(0);
        let Some(cfg) = (size >= ConfigDescriptor::SIZE)
            .then(|| ConfigDescriptor::parse(self.src))
            .flatten()
        else {
            return Err(ConfigError::InvalidConfigDescriptor { desc_type, length });
        };
        if length < ConfigDescriptor::SIZE as u8 || usize::from(length) > size {
            return Err(ConfigError::InvalidConfigDescriptor { desc_type, length });
        }
        self.config = cfg;
        let nintf_orig = cfg.num_interfaces;
        let mut nintf = nintf_orig;
        if usize::from(nintf) > MAX_INTERFACES {
            self.pending.push(Notice::TooManyInterfaces(nintf));
            nintf = MAX_INTERFACES as u8;
        }
        // Walk the headers, counting interfaces and altsettings.
        let mut pos = usize::from(length);
        let mut n = 0u8;
        let mut iad_num = 0usize;
        let honor = self.ctx.quirks.contains(Quirks::HONOR_BNUMINTERFACES);
        loop {
            let size2 = size - pos;
            if size2 == 0 {
                break;
            }
            if size2 < 2 {
                self.pending.push(Notice::ExcessBytes(size2 as u8));
                break;
            }
            let hlen = self.at(pos);
            if usize::from(hlen) > size2 || hlen < 2 {
                self.pending.push(Notice::InvalidDescriptor {
                    offset: pos,
                    length: hlen,
                });
                break;
            }
            let hty = self.at(pos + 1);
            if hty == descriptor::INTERFACE {
                if hlen < InterfaceDescriptor::SIZE as u8 {
                    self.pending.push(Notice::InvalidInterfaceDescriptor {
                        offset: pos,
                        length: hlen,
                    });
                } else {
                    let inum = self.at(pos + 2);
                    if honor && n >= nintf_orig {
                        self.pending.push(Notice::ExtraInterfaceIgnored(inum));
                    } else {
                        if inum >= nintf_orig {
                            self.pending.push(Notice::InvalidInterfaceNumber {
                                number: inum,
                                max: nintf_orig.wrapping_sub(1),
                            });
                        }
                        match self.inums[..usize::from(n)].iter().position(|&x| x == inum) {
                            Some(i) => {
                                self.nalts[i] = self.nalts[i].saturating_add(1);
                            }
                            None if usize::from(n) < MAX_INTERFACES => {
                                self.inums[usize::from(n)] = inum;
                                self.nalts[usize::from(n)] = 1;
                                n += 1;
                            }
                            None => {}
                        }
                    }
                }
            } else if hty == descriptor::INTERFACE_ASSOCIATION {
                if hlen < InterfaceAssociation::SIZE as u8 {
                    self.pending.push(Notice::InvalidIad {
                        offset: pos,
                        length: hlen,
                    });
                } else if iad_num == MAX_IADS {
                    self.pending.push(Notice::TooManyIads);
                } else {
                    self.iads[iad_num] = pos as u16;
                    iad_num += 1;
                    self.iad_count = iad_num as u8;
                }
            } else if hty == descriptor::DEVICE || hty == descriptor::CONFIG {
                self.pending.push(Notice::UnexpectedDescriptor(hty));
            }
            pos += usize::from(hlen);
        }
        self.end = pos;
        self.config.total_length = pos as u16;
        if n != nintf {
            self.pending.push(Notice::InterfaceCountMismatch {
                found: n,
                declared: nintf_orig,
            });
        } else if n == 0 {
            self.pending.push(Notice::NoInterfaces);
        }
        self.config.num_interfaces = n;
        self.nintf = n;
        for i in 0..n {
            if !self.inums[..usize::from(n)].contains(&i) {
                self.pending.push(Notice::MissingInterfaceNumber(i));
            }
        }
        for i in 0..usize::from(n) {
            if self.nalts[i] > MAX_ALTSETTING {
                self.pending.push(Notice::TooManyAltsettings {
                    interface: self.inums[i],
                    count: self.nalts[i],
                });
                self.nalts[i] = MAX_ALTSETTING;
            }
        }
        self.pos = usize::from(length);
        Ok(())
    }

    /// Linux `find_next_descriptor`: bytes from `pos` to the next
    /// descriptor of type `dt1` or `dt2` (or the end).
    fn find_next(&self, pos: usize, dt1: u8, dt2: u8) -> usize {
        let mut p = pos;
        while p < self.end {
            let t = self.at(p + 1);
            if t == dt1 || t == dt2 {
                break;
            }
            let l = self.at(p);
            if l == 0 {
                // Pre-scan guarantees we never see this; stay safe.
                return self.end;
            }
            p += usize::from(l);
        }
        p.min(self.end)
    }

    fn emit_config(&mut self) -> ConfigItem {
        let start = self.pos;
        let extra_end = self.find_next(start, descriptor::INTERFACE, descriptor::INTERFACE);
        self.pos = extra_end;
        self.phase = Phase::Iads;
        ConfigItem::Config {
            desc: self.config,
            extra: start..extra_end,
        }
    }

    /// The next IAD the pre-scan kept.
    fn next_iad(&mut self) -> Option<ConfigItem> {
        while self.iad_next < self.iad_count {
            let off = usize::from(self.iads[usize::from(self.iad_next)]);
            self.iad_next += 1;
            let mut b = [0u8; InterfaceAssociation::SIZE];
            for (i, x) in b.iter_mut().enumerate() {
                *x = self.at(off + i);
            }
            if let Some(iad) = InterfaceAssociation::parse(&b) {
                return Some(ConfigItem::Iad(iad));
            }
        }
        None
    }

    /// `usb_parse_interface` up to the endpoint loop.
    fn next_interface(&mut self) -> Option<ConfigItem> {
        while self.pos < self.end {
            let off = self.pos;
            let dlen = usize::from(self.at(off));
            let dty = self.at(off + 1);
            if dty == descriptor::INTERFACE_ASSOCIATION {
                // Reported from the pre-scan's list, after the config.
                self.pos = off + dlen.max(2);
                continue;
            }
            if dty != descriptor::INTERFACE {
                // Stray descriptor outside any interface: skip to the next
                // interface (the pre-scan only skipped the config extra).
                self.pos = self.find_next(
                    off + dlen.max(2),
                    descriptor::INTERFACE,
                    descriptor::INTERFACE,
                );
                continue;
            }
            self.pos = off + dlen;
            if dlen < InterfaceDescriptor::SIZE {
                self.pos = self.find_next(self.pos, descriptor::INTERFACE, descriptor::INTERFACE);
                continue;
            }
            let mut b = [0u8; 9];
            for (i, x) in b.iter_mut().enumerate() {
                *x = self.at(off + i);
            }
            let Some(desc) = InterfaceDescriptor::parse(&b) else {
                continue;
            };
            let inum = desc.interface_number;
            let Some(idx) = self.inums[..usize::from(self.nintf)]
                .iter()
                .position(|&x| x == inum)
            else {
                self.pos = self.find_next(self.pos, descriptor::INTERFACE, descriptor::INTERFACE);
                continue;
            };
            if self.alts_done[idx] >= self.nalts[idx] {
                self.pos = self.find_next(self.pos, descriptor::INTERFACE, descriptor::INTERFACE);
                continue;
            }
            let asnum = desc.alternate_setting;
            let (w, bit) = (usize::from(asnum >> 7), asnum & 0x7f);
            if self.alt_bits[idx][w] & (1u128 << bit) != 0 {
                self.pending.push(Notice::DuplicateAltsetting {
                    interface: inum,
                    altsetting: asnum,
                });
                self.pos = self.find_next(self.pos, descriptor::INTERFACE, descriptor::INTERFACE);
                return self.pending.pop().map(ConfigItem::Notice);
            }
            self.alt_bits[idx][w] |= 1u128 << bit;
            self.alts_done[idx] += 1;
            // Extra descriptors up to the first endpoint or interface.
            let extra_start = self.pos;
            let extra_end =
                self.find_next(extra_start, descriptor::ENDPOINT, descriptor::INTERFACE);
            self.pos = extra_end;
            let mut num_ep = desc.num_endpoints;
            if num_ep > MAX_ENDPOINTS {
                self.pending.push(Notice::TooManyEndpoints {
                    interface: inum,
                    count: num_ep,
                });
                num_ep = MAX_ENDPOINTS;
            }
            self.cur_if = idx as u8;
            self.cur_alt = asnum;
            self.cur_alt_ep_mask = 0;
            self.cur_alt_ctrl_mask = 0;
            self.num_ep = num_ep;
            self.num_ep_orig = desc.num_endpoints;
            self.ep_count = 0;
            self.phase = Phase::Endpoints;
            return Some(ConfigItem::Interface {
                desc,
                extra: extra_start..extra_end,
            });
        }
        self.phase = Phase::Final;
        None
    }

    fn ep_bit(address: u8) -> u32 {
        let n = u32::from(address & 0xf);
        if address & 0x80 != 0 {
            1 << (16 + n)
        } else {
            1 << n
        }
    }

    /// Linux `config_endpoint_is_duplicate` over the masks.
    fn endpoint_is_duplicate(&self, d: EndpointDescriptor) -> bool {
        let n = d.number();
        let is_ctrl = d.kind() == TransferKind::Control;
        let cur = usize::from(self.cur_if);
        let mut others_ep = self.cur_alt_ep_mask;
        let mut others_ctrl = self.cur_alt_ctrl_mask;
        for i in 0..usize::from(self.nintf) {
            if i != cur {
                others_ep |= self.ep_mask[i];
                others_ctrl |= self.ctrl_mask[i];
            }
        }
        if others_ep & Self::ep_bit(d.address) != 0 {
            return true;
        }
        let both = (others_ep | (others_ep >> 16)) & 0xffff;
        // Either side control: same number is a duplicate.
        if is_ctrl && both & (1 << n) != 0 {
            return true;
        }
        others_ctrl & (1 << n) != 0
    }

    /// One `usb_parse_endpoint`; returns the item to emit, or `None` when
    /// the altsetting's endpoint list ended.
    fn next_endpoint(&mut self) -> Option<ConfigItem> {
        loop {
            if self.pos >= self.end || self.at(self.pos + 1) == descriptor::INTERFACE {
                // End of this altsetting.
                let (found, declared) = (self.ep_count, self.num_ep_orig);
                let inum = self.inums[usize::from(self.cur_if)];
                self.ep_mask[usize::from(self.cur_if)] |= self.cur_alt_ep_mask;
                self.ctrl_mask[usize::from(self.cur_if)] |= self.cur_alt_ctrl_mask;
                self.phase = Phase::Interfaces;
                if found != declared {
                    return Some(ConfigItem::Notice(Notice::EndpointCountMismatch {
                        interface: inum,
                        found,
                        declared,
                    }));
                }
                return None;
            }
            let off = self.pos;
            let dlen = usize::from(self.at(off));
            let dty = self.at(off + 1);
            if dty != descriptor::ENDPOINT {
                // Something between endpoints the interface's extra did
                // not cover (cannot happen after find_next, but stay safe).
                self.pos = self.find_next(
                    off + dlen.max(2),
                    descriptor::ENDPOINT,
                    descriptor::INTERFACE,
                );
                continue;
            }
            let mut pos = off + dlen;
            let n = if dlen >= EndpointDescriptor::AUDIO_SIZE {
                EndpointDescriptor::AUDIO_SIZE
            } else if dlen >= EndpointDescriptor::SIZE {
                EndpointDescriptor::SIZE
            } else {
                self.pending.push(Notice::InvalidEndpointDescriptor {
                    offset: off,
                    length: dlen as u8,
                });
                self.pos = self.find_next(pos, descriptor::ENDPOINT, descriptor::INTERFACE);
                return self.pending.pop().map(ConfigItem::Notice);
            };
            let _ = n;
            let mut b = [0u8; 7];
            for (i, x) in b.iter_mut().enumerate() {
                *x = self.at(off + i);
            }
            let mut d = EndpointDescriptor::parse(&b).unwrap_or_default();
            let address = d.address;
            if d.number() == 0 {
                self.pending.push(Notice::EndpointZero);
                self.pos = self.find_next(pos, descriptor::ENDPOINT, descriptor::INTERFACE);
                return self.pending.pop().map(ConfigItem::Notice);
            }
            if self.ep_count >= self.num_ep {
                self.pos = self.find_next(pos, descriptor::ENDPOINT, descriptor::INTERFACE);
                continue;
            }
            // Clear the reserved bits in bEndpointAddress.
            let fixed = address & 0x8f;
            if fixed != address {
                self.pending.push(Notice::EndpointAddressFixed {
                    from: address,
                    to: fixed,
                });
                d.address = fixed;
            }
            if self.endpoint_is_duplicate(d) {
                self.pending.push(Notice::DuplicateEndpoint(d.address));
                self.pos = self.find_next(pos, descriptor::ENDPOINT, descriptor::INTERFACE);
                return self.pending.pop().map(ConfigItem::Notice);
            }
            let inum = self.inums[usize::from(self.cur_if)];
            if self.ctx.quirks.contains(Quirks::ENDPOINT_IGNORE)
                && endpoint_ignored(self.ctx.vendor_id, self.ctx.product_id, inum, d.address)
            {
                self.pending.push(Notice::IgnoredEndpoint(d.address));
                self.pos = self.find_next(pos, descriptor::ENDPOINT, descriptor::INTERFACE);
                return self.pending.pop().map(ConfigItem::Notice);
            }
            // Accept this endpoint.
            self.ep_count += 1;
            self.cur_alt_ep_mask |= Self::ep_bit(d.address);
            if d.kind() == TransferKind::Control {
                self.cur_alt_ctrl_mask |= 1 << d.number();
            }
            let speed = self.ctx.speed;
            let (interval, changed) = fix_interval(d.kind(), speed, d.interval, self.ctx.quirks);
            if changed {
                self.pending.push(Notice::InvalidInterval {
                    address: d.address,
                    from: d.interval,
                    to: interval,
                });
                d.interval = interval;
            }
            if speed == Speed::Low && d.kind() == TransferKind::Bulk {
                self.pending.push(Notice::BulkOnLowSpeed(d.address));
                d.attributes = TransferKind::Interrupt as u8;
                d.interval = 1;
                if d.maxp() > 8 {
                    d.max_packet_size = 8;
                }
            }
            let mut maxp = d.max_packet_size;
            if maxp == 0
                && self.ctx.bcd_usb != 0x0220
                && !(d.kind() == TransferKind::Isochronous && self.cur_alt == 0)
            {
                self.pending.push(Notice::ZeroMaxPacket(d.address));
            }
            let mut mult = 0u16;
            if speed == Speed::High && d.kind().is_periodic() {
                mult = maxp & 0x1800;
                maxp &= !mult;
            } else if speed == Speed::High || speed == Speed::Super || speed == Speed::SuperPlus {
                // Linux masks nothing for non-periodic HS and for SS, so the
                // comparison sees the whole 16-bit field.
            } else {
                // Low/full: likewise the whole field.
            }
            let limit = maxpacket_limit(speed, d.kind());
            if maxp > limit {
                self.pending.push(Notice::MaxPacketClamped {
                    address: d.address,
                    from: maxp,
                    to: limit,
                });
                maxp = limit;
                d.max_packet_size = mult | maxp;
            }
            if speed == Speed::High && d.kind() == TransferKind::Bulk && maxp != 512 {
                self.pending.push(Notice::HighSpeedBulkMaxPacket {
                    address: d.address,
                    maxp,
                });
            }
            // SuperSpeed companion.
            let mut companion = None;
            if speed.is_superspeed() {
                let (c, consumed) = self.parse_ss_companion(d, pos);
                companion = Some(c);
                pos += consumed;
            }
            let extra_start = pos;
            let extra_end = self.find_next(pos, descriptor::ENDPOINT, descriptor::INTERFACE);
            self.pos = extra_end;
            // Deliver the notices first, then the endpoint; stash the
            // endpoint as the item after the notices by pushing it last.
            let item = ConfigItem::Endpoint {
                interface: inum,
                altsetting: self.cur_alt,
                desc: d,
                companion,
                extra: extra_start..extra_end,
            };
            if self.pending.len > 0 {
                self.stashed = Some(item);
                return self.pending.pop().map(ConfigItem::Notice);
            }
            return Some(item);
        }
    }

    /// `usb_parse_ss_endpoint_companion`: returns the (possibly
    /// synthesised) companion and the bytes it consumed.
    fn parse_ss_companion(
        &mut self,
        ep: EndpointDescriptor,
        pos: usize,
    ) -> (SsEndpointCompanion, usize) {
        let size = self.end.saturating_sub(pos);
        let kind = ep.kind();
        if size < SsEndpointCompanion::SIZE {
            self.pending.push(Notice::SsCompanionTooShort(size as u8));
            return (SsEndpointCompanion::default(), 0);
        }
        let mut b = [0u8; 6];
        for (i, x) in b.iter_mut().enumerate() {
            *x = self.at(pos + i);
        }
        let Some(mut c) = SsEndpointCompanion::parse(&b) else {
            self.pending.push(Notice::SsCompanionMissing(ep.address));
            let mut c = SsEndpointCompanion::default();
            if kind.is_periodic() {
                c.bytes_per_interval = ep.max_packet_size;
            }
            return (c, 0);
        };
        let consumed = usize::from(b[0]);
        if kind == TransferKind::Control && c.max_burst != 0 {
            self.pending.push(Notice::SsMaxBurstFixed {
                address: ep.address,
                from: c.max_burst,
                to: 0,
            });
            c.max_burst = 0;
        } else if c.max_burst > 15 {
            self.pending.push(Notice::SsMaxBurstFixed {
                address: ep.address,
                from: c.max_burst,
                to: 15,
            });
            c.max_burst = 15;
        }
        if matches!(kind, TransferKind::Control | TransferKind::Interrupt) && c.attributes != 0 {
            self.pending.push(Notice::SsAttributesFixed {
                address: ep.address,
                from: c.attributes,
                to: 0,
            });
            c.attributes = 0;
        } else if kind == TransferKind::Bulk && c.attributes > 16 {
            self.pending.push(Notice::SsAttributesFixed {
                address: ep.address,
                from: c.attributes,
                to: 16,
            });
            c.attributes = 16;
        } else if kind == TransferKind::Isochronous && !c.ssp_isoc_comp() && c.ss_mult() > 3 {
            self.pending.push(Notice::SsAttributesFixed {
                address: ep.address,
                from: c.attributes,
                to: 2,
            });
            c.attributes = 2;
        }
        let maxp = u32::from(ep.maxp());
        let max_tx: u32 = match kind {
            TransferKind::Isochronous => {
                (u32::from(c.max_burst) + 1) * u32::from(c.ss_mult()) * maxp
            }
            TransferKind::Interrupt => maxp * (u32::from(c.max_burst) + 1),
            _ => 999_999,
        };
        let bpi = u32::from(c.bytes_per_interval);
        if bpi > max_tx || (bpi < maxp && ep.is_int_in()) {
            self.pending.push(Notice::SsBytesPerIntervalFixed {
                address: ep.address,
                from: c.bytes_per_interval,
                to: max_tx as u16,
            });
            c.bytes_per_interval = max_tx as u16;
        }
        let mut consumed_total = consumed;
        if kind == TransferKind::Isochronous && c.ssp_isoc_comp() {
            // The SuperSpeedPlus isoc companion follows immediately.
            let p = pos + consumed;
            if self.end.saturating_sub(p) < 8
                || self.at(p + 1) != descriptor::SSP_ISOC_ENDPOINT_COMP
            {
                self.pending
                    .push(Notice::SspIsocCompanionInvalid(ep.address));
            } else {
                consumed_total += usize::from(self.at(p));
            }
        }
        (c, consumed_total)
    }

    fn next_final(&mut self) -> Option<ConfigItem> {
        // Missing altsettings: every j below the accepted count must exist.
        while usize::from(self.fin_if) < usize::from(self.nintf) {
            let i = usize::from(self.fin_if);
            let count = u16::from(self.alts_done[i]);
            while self.fin_alt < count {
                let j = self.fin_alt as u8;
                self.fin_alt += 1;
                let (w, bit) = (usize::from(j >> 7), j & 0x7f);
                if self.alt_bits[i][w] & (1u128 << bit) == 0 {
                    return Some(ConfigItem::Notice(Notice::MissingAltsetting {
                        interface: self.inums[i],
                        altsetting: j,
                    }));
                }
            }
            self.fin_if += 1;
            self.fin_alt = 0;
        }
        self.phase = Phase::Done;
        None
    }
}

impl<B: ByteSource + ?Sized> Iterator for ConfigParser<'_, B> {
    type Item = ConfigItem;

    fn next(&mut self) -> Option<ConfigItem> {
        loop {
            if let Some(n) = self.pending.pop() {
                return Some(ConfigItem::Notice(n));
            }
            if let Some(item) = self.stashed.take() {
                return Some(item);
            }
            match self.phase {
                Phase::Config => return Some(self.emit_config()),
                Phase::Iads => {
                    if let Some(item) = self.next_iad() {
                        return Some(item);
                    }
                    self.phase = Phase::Interfaces;
                }
                Phase::Interfaces => {
                    if let Some(item) = self.next_interface() {
                        return Some(item);
                    }
                }
                Phase::Endpoints => {
                    if let Some(item) = self.next_endpoint() {
                        return Some(item);
                    }
                }
                Phase::Final => {
                    if let Some(item) = self.next_final() {
                        return Some(item);
                    }
                }
                Phase::Done => return None,
            }
        }
    }
}

/// One interface altsetting the collector kept.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct InterfaceInfo {
    /// The descriptor.
    pub desc: InterfaceDescriptor,
    /// Its class-specific descriptors.
    pub extra: Range<usize>,
    /// Endpoints accepted for it.
    pub endpoints: u8,
}

/// One endpoint the collector kept.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct EndpointInfo {
    /// Interface number.
    pub interface: u8,
    /// Altsetting.
    pub altsetting: u8,
    /// The descriptor, fixed up.
    pub desc: EndpointDescriptor,
    /// SuperSpeed companion when the device is SuperSpeed.
    pub companion: Option<SsEndpointCompanion>,
    /// Its class-specific descriptors.
    pub extra: Range<usize>,
}

/// Raw configuration bytes a [`Configuration`] keeps by default.
pub const RAW_DEFAULT: usize = 512;

/// A fixed-capacity view of a parsed configuration: up to `I` interface
/// altsettings and `E` endpoints in blob order, plus the notices counted,
/// and the first `R` raw bytes of the blob (Linux keeps the whole blob as
/// `udev->rawdescriptors[]`), so the class-specific descriptors the
/// `extra` ranges point at stay readable after the scratch buffer is
/// reused. Items beyond the capacity are dropped and counted in
/// `overflow`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Configuration<const I: usize = 8, const E: usize = 16, const R: usize = RAW_DEFAULT> {
    /// The configuration descriptor, fixed up.
    pub desc: ConfigDescriptor,
    /// Class-specific descriptors after the header.
    pub extra: Range<usize>,
    interfaces: [InterfaceInfo; I],
    n_interfaces: u8,
    endpoints: [EndpointInfo; E],
    n_endpoints: u8,
    iads: [InterfaceAssociation; 4],
    n_iads: u8,
    /// Notices raised.
    pub notices: u16,
    /// Items that did not fit.
    pub overflow: u16,
    raw: [u8; R],
    raw_len: u16,
    blob_len: u16,
}

impl<const I: usize, const E: usize, const R: usize> Configuration<I, E, R> {
    /// Parse and collect.
    pub fn parse<B: ByteSource + ?Sized>(
        src: &B,
        len: usize,
        ctx: ParseContext,
    ) -> Result<Self, ConfigError> {
        let mut c = Self {
            desc: ConfigDescriptor::default(),
            extra: 0..0,
            interfaces: core::array::from_fn(|_| InterfaceInfo::default()),
            n_interfaces: 0,
            endpoints: core::array::from_fn(|_| EndpointInfo::default()),
            n_endpoints: 0,
            iads: [InterfaceAssociation::default(); 4],
            n_iads: 0,
            notices: 0,
            overflow: 0,
            raw: [0; R],
            raw_len: 0,
            blob_len: 0,
        };
        let parser = ConfigParser::new(src, len, ctx)?;
        let blob = len.min(src.len()).min(usize::from(u16::MAX));
        let keep = blob.min(R);
        src.read_into(0, &mut c.raw[..keep]);
        c.raw_len = keep as u16;
        c.blob_len = blob as u16;
        for item in parser {
            match item {
                ConfigItem::Config { desc, extra } => {
                    c.desc = desc;
                    c.extra = extra;
                }
                ConfigItem::Iad(iad) => {
                    if usize::from(c.n_iads) < c.iads.len() {
                        c.iads[usize::from(c.n_iads)] = iad;
                        c.n_iads += 1;
                    } else {
                        c.overflow += 1;
                    }
                }
                ConfigItem::Interface { desc, extra } => {
                    if usize::from(c.n_interfaces) < I {
                        c.interfaces[usize::from(c.n_interfaces)] = InterfaceInfo {
                            desc,
                            extra,
                            endpoints: 0,
                        };
                        c.n_interfaces += 1;
                    } else {
                        c.overflow += 1;
                    }
                }
                ConfigItem::Endpoint {
                    interface,
                    altsetting,
                    desc,
                    companion,
                    extra,
                } => {
                    if usize::from(c.n_endpoints) < E {
                        c.endpoints[usize::from(c.n_endpoints)] = EndpointInfo {
                            interface,
                            altsetting,
                            desc,
                            companion,
                            extra,
                        };
                        c.n_endpoints += 1;
                        if let Some(i) = c.interfaces[..usize::from(c.n_interfaces)]
                            .iter_mut()
                            .find(|i| {
                                i.desc.interface_number == interface
                                    && i.desc.alternate_setting == altsetting
                            })
                        {
                            i.endpoints += 1;
                        }
                    } else {
                        c.overflow += 1;
                    }
                }
                ConfigItem::Notice(_) => c.notices += 1,
            }
        }
        Ok(c)
    }

    /// The raw configuration bytes kept (the first `R` of the blob): what
    /// the `extra` ranges index. Read a class descriptor with
    /// [`DescriptorHeaders`](crate::wire::ch9::DescriptorHeaders) over it.
    #[inline]
    #[must_use]
    pub fn raw(&self) -> &[u8] {
        &self.raw[..usize::from(self.raw_len)]
    }
    /// Every byte of the parsed blob is in [`raw`](Self::raw) (false when
    /// the blob was longer than `R`; pick a larger `R` for such devices).
    #[inline]
    #[must_use]
    pub const fn raw_complete(&self) -> bool {
        self.raw_len == self.blob_len
    }
    /// The interface altsettings kept, in blob order.
    #[must_use]
    pub fn interfaces(&self) -> &[InterfaceInfo] {
        &self.interfaces[..usize::from(self.n_interfaces)]
    }
    /// The endpoints kept, in blob order.
    #[must_use]
    pub fn endpoints(&self) -> &[EndpointInfo] {
        &self.endpoints[..usize::from(self.n_endpoints)]
    }
    /// The interface associations kept.
    #[must_use]
    pub fn iads(&self) -> &[InterfaceAssociation] {
        &self.iads[..usize::from(self.n_iads)]
    }
    /// Altsetting `alt` of interface `number`, if kept.
    #[must_use]
    pub fn interface(&self, number: u8, alt: u8) -> Option<&InterfaceInfo> {
        self.interfaces()
            .iter()
            .find(|i| i.desc.interface_number == number && i.desc.alternate_setting == alt)
    }
    /// Endpoints of altsetting `alt` of interface `number`.
    pub fn endpoints_of(&self, number: u8, alt: u8) -> impl Iterator<Item = &EndpointInfo> + '_ {
        self.endpoints()
            .iter()
            .filter(move |e| e.interface == number && e.altsetting == alt)
    }
    /// The first interface altsetting 0 whose class matches
    /// (`usb_match_one_id_intf` on class alone).
    #[must_use]
    pub fn find_class(&self, class: u8) -> Option<&InterfaceInfo> {
        self.interfaces()
            .iter()
            .find(|i| i.desc.alternate_setting == 0 && i.desc.class == class)
    }
    /// Linux `usb_find_common_endpoints` over one altsetting: the first
    /// bulk IN, bulk OUT, interrupt IN and interrupt OUT endpoints.
    #[must_use]
    pub fn common_endpoints(&self, number: u8, alt: u8) -> CommonEndpoints {
        common_endpoints(self.endpoints_of(number, alt).map(|e| &e.desc))
    }
}

/// `usb_find_common_endpoints`: the first endpoint of each kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CommonEndpoints {
    /// First bulk IN.
    pub bulk_in: Option<EndpointDescriptor>,
    /// First bulk OUT.
    pub bulk_out: Option<EndpointDescriptor>,
    /// First interrupt IN.
    pub int_in: Option<EndpointDescriptor>,
    /// First interrupt OUT.
    pub int_out: Option<EndpointDescriptor>,
}

/// Linux `usb_find_common_endpoints` over any endpoint list (an
/// altsetting's descriptors in order): the first bulk IN, bulk OUT,
/// interrupt IN and interrupt OUT.
pub fn common_endpoints<'a>(
    endpoints: impl IntoIterator<Item = &'a EndpointDescriptor>,
) -> CommonEndpoints {
    let mut c = CommonEndpoints::default();
    for d in endpoints {
        let slot = match (d.kind(), d.is_in()) {
            (TransferKind::Bulk, true) => &mut c.bulk_in,
            (TransferKind::Bulk, false) => &mut c.bulk_out,
            (TransferKind::Interrupt, true) => &mut c.int_in,
            (TransferKind::Interrupt, false) => &mut c.int_out,
            _ => continue,
        };
        if slot.is_none() {
            *slot = Some(*d);
        }
    }
    c
}

impl CommonEndpoints {
    /// Linux `usb_find_common_endpoints` succeeds only when every
    /// endpoint asked for is present; this is the same test for a bulk
    /// pair.
    #[inline]
    #[must_use]
    pub const fn bulk_pair(&self) -> Option<(EndpointDescriptor, EndpointDescriptor)> {
        match (self.bulk_in, self.bulk_out) {
            (Some(i), Some(o)) => Some((i, o)),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    fn blob(parts: &[&[u8]]) -> Vec<u8> {
        let mut v = Vec::new();
        for p in parts {
            v.extend_from_slice(p);
        }
        let total = (v.len() as u16).to_le_bytes();
        v[2] = total[0];
        v[3] = total[1];
        v
    }
    fn cfg(nintf: u8) -> [u8; 9] {
        ConfigDescriptor {
            total_length: 0,
            num_interfaces: nintf,
            configuration_value: 1,
            configuration: 0,
            attributes: 0x80,
            max_power: 50,
        }
        .to_bytes()
    }
    fn intf(num: u8, alt: u8, neps: u8, class: u8) -> [u8; 9] {
        InterfaceDescriptor {
            interface_number: num,
            alternate_setting: alt,
            num_endpoints: neps,
            class,
            sub_class: 0,
            protocol: 0,
            interface: 0,
        }
        .to_bytes()
    }
    fn ep(addr: u8, attr: u8, mps: u16, interval: u8) -> [u8; 7] {
        EndpointDescriptor {
            address: addr,
            attributes: attr,
            max_packet_size: mps,
            interval,
        }
        .to_bytes()
    }
    fn notices(items: &[ConfigItem]) -> Vec<Notice> {
        items
            .iter()
            .filter_map(|i| {
                if let ConfigItem::Notice(n) = i {
                    Some(*n)
                } else {
                    None
                }
            })
            .collect()
    }
    fn eps(items: &[ConfigItem]) -> Vec<EndpointDescriptor> {
        items
            .iter()
            .filter_map(|i| {
                if let ConfigItem::Endpoint { desc, .. } = i {
                    Some(*desc)
                } else {
                    None
                }
            })
            .collect()
    }
    fn parse(b: &[u8], speed: Speed) -> Vec<ConfigItem> {
        ConfigParser::new(b, b.len(), ParseContext::new(speed, 0x0200))
            .unwrap()
            .collect()
    }

    #[test]
    fn clean_high_speed_storage_config() {
        let b = blob(&[
            &cfg(1),
            &intf(0, 0, 2, 8),
            &ep(0x81, 2, 512, 0),
            &ep(0x02, 2, 512, 0),
        ]);
        let items = parse(&b, Speed::High);
        assert!(notices(&items).is_empty(), "{items:?}");
        let c: Configuration =
            Configuration::parse(&b[..], b.len(), ParseContext::new(Speed::High, 0x0200)).unwrap();
        assert_eq!(c.desc.total_length as usize, b.len());
        assert_eq!(c.interfaces().len(), 1);
        assert_eq!(c.endpoints().len(), 2);
        assert_eq!(c.interfaces()[0].endpoints, 2);
        let ce = c.common_endpoints(0, 0);
        assert_eq!(ce.bulk_in.unwrap().address, 0x81);
        assert_eq!(ce.bulk_out.unwrap().address, 0x02);
        assert!(ce.int_in.is_none());
        assert_eq!(c.find_class(8).unwrap().desc.interface_number, 0);
        assert_eq!(c.notices, 0);
    }

    #[test]
    fn fixups_fire_like_linux() {
        // Interrupt IN with a FS-style interval of 32 ms on a HS device
        // (legal range 1..=16): fls(32 * 8) = 9. Bulk with maxp 1024 at HS: kept, warned. Endpoint
        // zero skipped. Reserved address bits cleared. Duplicate skipped.
        let b = blob(&[
            &cfg(1),
            &intf(0, 0, 5, 3),
            &ep(0x81, 3, 8, 32),
            &ep(0x02, 2, 1024, 0),
            &ep(0x80, 3, 8, 1),
            &ep(0x73, 2, 512, 0),
            &ep(0x81, 3, 8, 1),
        ]);
        let items = parse(&b, Speed::High);
        assert_eq!(
            notices(&items),
            vec![
                Notice::InvalidInterval {
                    address: 0x81,
                    from: 32,
                    to: 9
                },
                Notice::HighSpeedBulkMaxPacket {
                    address: 0x02,
                    maxp: 1024
                },
                Notice::EndpointZero,
                Notice::EndpointAddressFixed {
                    from: 0x73,
                    to: 0x03
                },
                Notice::DuplicateEndpoint(0x81),
                Notice::EndpointCountMismatch {
                    interface: 0,
                    found: 3,
                    declared: 5
                },
            ]
        );
        let e = eps(&items);
        assert_eq!(e.len(), 3);
        assert_eq!(e[0].interval, 9);
        assert_eq!(e[2].address, 0x03);
    }

    #[test]
    fn low_speed_bulk_becomes_interrupt_and_maxp_clamps() {
        let b = blob(&[
            &cfg(1),
            &intf(0, 0, 2, 3),
            &ep(0x81, 2, 64, 0),
            &ep(0x82, 3, 100, 10),
        ]);
        let items = parse(&b, Speed::Low);
        let n = notices(&items);
        assert!(n.contains(&Notice::BulkOnLowSpeed(0x81)));
        assert!(n.contains(&Notice::MaxPacketClamped {
            address: 0x82,
            from: 100,
            to: 8
        }));
        let e = eps(&items);
        assert_eq!(e[0].kind(), TransferKind::Interrupt);
        assert_eq!(e[0].interval, 1);
        assert_eq!(e[0].maxp(), 8);
        assert_eq!(e[1].maxp(), 8);
        // Full speed: interrupt interval 0 -> 10, isoc 20 -> 4.
        let b = blob(&[
            &cfg(1),
            &intf(0, 0, 2, 3),
            &ep(0x81, 3, 64, 0),
            &ep(0x82, 1, 1023, 20),
        ]);
        assert_eq!(
            notices(&parse(&b, Speed::Full)),
            vec![
                Notice::InvalidInterval {
                    address: 0x81,
                    from: 0,
                    to: 10
                },
                Notice::InvalidInterval {
                    address: 0x82,
                    from: 20,
                    to: 4
                }
            ]
        );
        // HS periodic: the mult bits survive the clamp.
        let b = blob(&[&cfg(1), &intf(0, 0, 1, 3), &ep(0x81, 1, 0x0800 | 0x044c, 1)]);
        let e = eps(&parse(&b, Speed::High));
        assert_eq!(e[0].max_packet_size, 0x0800 | 1024);
        assert_eq!(e[0].maxp_mult(), 2);
    }

    #[test]
    fn superspeed_companions() {
        let comp = SsEndpointCompanion {
            max_burst: 20,
            attributes: 0,
            bytes_per_interval: 0,
        }
        .to_bytes();
        let int_comp = SsEndpointCompanion {
            max_burst: 0,
            attributes: 1,
            bytes_per_interval: 4,
        }
        .to_bytes();
        let b = blob(&[
            &cfg(1),
            &intf(0, 0, 3, 8),
            &ep(0x81, 2, 1024, 0),
            &comp,
            &ep(0x02, 2, 1024, 0),
            &ep(0x83, 3, 64, 4),
            &int_comp,
        ]);
        let items = parse(&b, Speed::Super);
        assert_eq!(
            notices(&items),
            vec![
                Notice::SsMaxBurstFixed {
                    address: 0x81,
                    from: 20,
                    to: 15
                },
                Notice::SsCompanionMissing(0x02),
                Notice::SsAttributesFixed {
                    address: 0x83,
                    from: 1,
                    to: 0
                },
                Notice::SsBytesPerIntervalFixed {
                    address: 0x83,
                    from: 4,
                    to: 64
                },
            ]
        );
        let comps: Vec<Option<SsEndpointCompanion>> = items
            .iter()
            .filter_map(|i| {
                if let ConfigItem::Endpoint { companion, .. } = i {
                    Some(*companion)
                } else {
                    None
                }
            })
            .collect();
        assert_eq!(comps[0].unwrap().max_burst, 15);
        assert_eq!(comps[1].unwrap(), SsEndpointCompanion::default());
        assert_eq!(comps[2].unwrap().bytes_per_interval, 64);
    }

    #[test]
    fn prescan_rules() {
        let iad = InterfaceAssociation {
            first_interface: 0,
            interface_count: 1,
            function_class: 2,
            function_sub_class: 6,
            function_protocol: 0,
            function: 0,
        }
        .to_bytes();
        let b = blob(&[
            &cfg(2),
            &iad,
            &intf(0, 0, 0, 2),
            &[18u8, 1, 0, 2, 0, 0, 0, 64, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
            &intf(0, 1, 1, 2),
            &ep(0x81, 3, 16, 8),
            &intf(0, 1, 0, 2),
            &[0u8],
        ]);
        let items = parse(&b, Speed::Full);
        let n = notices(&items);
        assert!(n.contains(&Notice::UnexpectedDescriptor(1)));
        assert!(n.contains(&Notice::ExcessBytes(1)));
        assert!(n.contains(&Notice::InterfaceCountMismatch {
            found: 1,
            declared: 2
        }));
        assert!(n.contains(&Notice::DuplicateAltsetting {
            interface: 0,
            altsetting: 1
        }));
        assert!(
            items
                .iter()
                .any(|i| matches!(i, ConfigItem::Iad(x) if x.interface_count == 1))
        );
        // Pre-scan notices come first (Linux logs them before parsing).
        let Some(ConfigItem::Config { desc, .. }) = items
            .iter()
            .find(|i| matches!(i, ConfigItem::Config { .. }))
        else {
            panic!("a config item")
        };
        assert_eq!(desc.num_interfaces, 1);
        assert_eq!(usize::from(desc.total_length), b.len() - 1);
        // Too-short config header is -EINVAL.
        assert!(ConfigParser::new(&b[..5], 5, ParseContext::new(Speed::Full, 0x0200)).is_err());
        let mut bad = b.clone();
        bad[1] = 4;
        assert!(
            ConfigParser::new(&bad[..], bad.len(), ParseContext::new(Speed::Full, 0x0200)).is_err()
        );
        // A bogus length mid-blob stops the walk there.
        let mut trunc = blob(&[
            &cfg(1),
            &intf(0, 0, 1, 3),
            &ep(0x81, 3, 8, 1),
            &intf(1, 0, 0, 3),
        ]);
        trunc[9 + 9 + 7] = 200;
        let items = parse(&trunc, Speed::Full);
        assert!(
            notices(&items)
                .iter()
                .any(|n| matches!(n, Notice::InvalidDescriptor { .. }))
        );
        assert_eq!(
            items
                .iter()
                .filter(|i| matches!(i, ConfigItem::Interface { .. }))
                .count(),
            1
        );
        // Missing altsetting 0.
        let b = blob(&[&cfg(1), &intf(0, 1, 0, 3), &intf(0, 2, 0, 3)]);
        assert!(
            notices(&parse(&b, Speed::Full)).contains(&Notice::MissingAltsetting {
                interface: 0,
                altsetting: 0
            })
        );
        // HONOR_BNUMINTERFACES drops the extra interface.
        let b = blob(&[&cfg(1), &intf(0, 0, 0, 3), &intf(1, 0, 0, 3)]);
        let mut ctx = ParseContext::new(Speed::Full, 0x0200);
        ctx.quirks = Quirks::HONOR_BNUMINTERFACES;
        let items: Vec<ConfigItem> = ConfigParser::new(&b[..], b.len(), ctx).unwrap().collect();
        assert!(notices(&items).contains(&Notice::ExtraInterfaceIgnored(1)));
        assert_eq!(
            items
                .iter()
                .filter(|i| matches!(i, ConfigItem::Interface { .. }))
                .count(),
            1
        );
    }

    #[test]
    fn extra_ranges_locate_class_descriptors() {
        let hid = [9u8, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0];
        let b = blob(&[
            &cfg(1),
            &intf(0, 0, 1, 3),
            &hid,
            &ep(0x81, 3, 8, 10),
            &[5u8, 0x25, 1, 2, 3],
        ]);
        let c: Configuration =
            Configuration::parse(&b[..], b.len(), ParseContext::new(Speed::Full, 0x0110)).unwrap();
        let i = c.interface(0, 0).unwrap();
        assert_eq!(&b[i.extra.clone()], &hid);
        let e = &c.endpoints()[0];
        assert_eq!(&b[e.extra.clone()], &[5u8, 0x25, 1, 2, 3]);
        assert_eq!(c.extra, 9..9);
    }

    proptest! {
        /// The parser never panics, every endpoint it accepts obeys the
        /// speed's limits, and the pre-scan's total length never exceeds
        /// the input.
        #[test]
        fn total_and_invariants(mut bytes in prop::collection::vec(any::<u8>(), 9..200), speed_i in 0u8..5, quirks: u32) {
            bytes[0] = 9;
            bytes[1] = 2;
            let speed = [Speed::Low, Speed::Full, Speed::High, Speed::Super, Speed::SuperPlus][speed_i as usize];
            let mut ctx = ParseContext::new(speed, 0x0200);
            ctx.quirks = Quirks(quirks);
            if let Ok(p) = ConfigParser::new(&bytes[..], bytes.len(), ctx) {
                for item in p {
                    match item {
                        ConfigItem::Config { desc, .. } => prop_assert!(usize::from(desc.total_length) <= bytes.len()),
                        ConfigItem::Endpoint { desc, .. } => {
                            prop_assert!(desc.number() != 0);
                            prop_assert_eq!(desc.address & 0x70, 0);
                            let limit = maxpacket_limit(speed, desc.kind());
                            let maxp = if speed == Speed::High && desc.kind().is_periodic() { desc.maxp() } else { desc.max_packet_size };
                            prop_assert!(maxp <= limit || (speed == Speed::Low && desc.kind() == TransferKind::Interrupt && maxp <= 8));
                            if desc.kind() == TransferKind::Interrupt { prop_assert!(desc.interval >= 1); }
                            if speed == Speed::Low { prop_assert!(desc.kind() != TransferKind::Bulk); }
                        }
                        _ => {}
                    }
                }
            }
            let _ = Configuration::<4, 8>::parse(&bytes[..], bytes.len(), ctx);
        }

        #[test]
        fn interval_fixup_in_range(kind_i in 0u8..4, speed_i in 0u8..5, b: u8, q: u32) {
            let kind = TransferKind::from_attributes(kind_i);
            let speed = [Speed::Low, Speed::Full, Speed::High, Speed::Super, Speed::SuperPlus][speed_i as usize];
            let (v, changed) = fix_interval(kind, speed, b, Quirks(q));
            prop_assert_eq!(changed, v != b);
            match kind {
                TransferKind::Interrupt => { prop_assert!(v >= 1); if speed >= Speed::High { prop_assert!(v <= 16); } }
                TransferKind::Isochronous => prop_assert!((1..=16).contains(&v)),
                _ => prop_assert_eq!(v, b),
            }
        }
    }
}
