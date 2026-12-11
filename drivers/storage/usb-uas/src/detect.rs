//! Detection and binding decisions (`drivers/usb/storage/uas-detect.h`,
//! `uas.c` `uas_probe`/`uas_switch_interface`): is this interface UAS,
//! which altsetting, which endpoint is which pipe, and does Linux use UAS
//! for it or leave it to the Bulk-Only transport.
//!
//! All pure: inputs are the parsed configuration (`usb::Configuration`)
//! (its raw bytes hold the class descriptors).

use usb::config::{Configuration, EndpointInfo, InterfaceInfo};
use usb::wire::ch9::{InterfaceDescriptor, Speed};

use crate::quirks::UasFlags;
use crate::wire::class;
use crate::wire::desc::{PipeId, pipe_usage_id};

/// One endpoint of a UAS altsetting.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Pipe {
    /// Endpoint address (number | direction).
    pub address: u8,
    /// `usb_ss_max_streams` of its SuperSpeed companion: `2^MaxStreams`,
    /// or 0 without a companion or without streams.
    pub max_streams: u32,
}

/// The four UAS pipes (`devinfo->cmd_pipe` ..).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Pipes {
    /// Command pipe (bulk OUT).
    pub command: Pipe,
    /// Status pipe (bulk IN).
    pub status: Pipe,
    /// Data-in pipe (bulk IN).
    pub data_in: Pipe,
    /// Data-out pipe (bulk OUT).
    pub data_out: Pipe,
}

impl Pipes {
    /// The pipe with id `p`.
    #[must_use]
    pub const fn get(&self, p: PipeId) -> Pipe {
        match p {
            PipeId::Command => self.command,
            PipeId::Status => self.status,
            PipeId::DataIn => self.data_in,
            PipeId::DataOut => self.data_out,
        }
    }
    /// The endpoints that get streams (`uas_configure_endpoints`:
    /// `eps + 1`, three of them).
    #[must_use]
    pub const fn stream_endpoints(&self) -> [u8; 3] {
        [
            self.status.address,
            self.data_in.address,
            self.data_out.address,
        ]
    }
    /// Every endpoint address, command pipe first.
    #[must_use]
    pub const fn addresses(&self) -> [u8; 4] {
        [
            self.command.address,
            self.status.address,
            self.data_in.address,
            self.data_out.address,
        ]
    }
}

/// Where the pipe assignment came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PipeSource {
    /// Pipe Usage descriptors (`uas_find_endpoints`).
    Descriptors,
    /// The fixed layout of early firmware ([`Config::fixed_order_fallback`](crate::Config::fixed_order_fallback)).
    FixedOrder,
}

/// A UAS altsetting found in a configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct UasInterface {
    /// `bInterfaceNumber`.
    pub interface: u8,
    /// `bAlternateSetting` of the UAS altsetting.
    pub alt: u8,
    /// The pipes.
    pub pipes: Pipes,
    /// How they were found.
    pub source: PipeSource,
}

/// Linux `uas_is_interface`: mass storage, SCSI transparent, UAS protocol.
#[inline]
#[must_use]
pub const fn is_uas_interface(d: &InterfaceDescriptor) -> bool {
    d.class == class::MASS_STORAGE
        && d.sub_class == class::SUBCLASS_SCSI
        && d.protocol == class::PROTOCOL_UAS
}

/// Does altsetting 0 of this interface match `uas_usb_ids[]`'s class
/// rows (mass storage, SCSI, Bulk-Only or UAS)?
#[inline]
#[must_use]
pub const fn matches_class(d: &InterfaceDescriptor) -> bool {
    d.class == class::MASS_STORAGE
        && d.sub_class == class::SUBCLASS_SCSI
        && (d.protocol == class::PROTOCOL_BULK || d.protocol == class::PROTOCOL_UAS)
}

/// Linux `uas_find_uas_alt_setting`: the first altsetting of `interface`
/// that is UAS.
#[must_use]
pub fn find_uas_alt_setting<const I: usize, const E: usize, const R: usize>(
    config: &Configuration<I, E, R>,
    interface: u8,
) -> Option<&InterfaceInfo> {
    config
        .interfaces()
        .iter()
        .find(|i| i.desc.interface_number == interface && is_uas_interface(&i.desc))
}

/// `usb_ss_max_streams`.
#[inline]
#[must_use]
pub const fn ss_max_streams(companion_attributes: Option<u8>) -> u32 {
    match companion_attributes {
        Some(a) if a & 0x1f != 0 => 1 << (a & 0x1f),
        _ => 0,
    }
}

fn pipe_of(e: &EndpointInfo) -> Pipe {
    Pipe {
        address: e.desc.address,
        max_streams: ss_max_streams(e.companion.map(|c| c.attributes)),
    }
}

/// Linux `uas_find_endpoints`: for each endpoint of the altsetting, the
/// first Pipe Usage descriptor among its class-specific descriptors
/// names its pipe (a later endpoint naming the same pipe wins). `None`
/// unless all four pipes are named. The class descriptors are read from
/// the configuration's raw bytes ([`Configuration::raw`]).
#[must_use]
pub fn find_endpoints<const I: usize, const E: usize, const R: usize>(
    config: &Configuration<I, E, R>,
    interface: u8,
    alt: u8,
) -> Option<Pipes> {
    let mut eps: [Option<Pipe>; 4] = [None; 4];
    for e in config.endpoints_of(interface, alt) {
        if let Some(p) = pipe_usage_id(config.raw(), e.extra.clone()).and_then(PipeId::from_raw) {
            eps[p.index()] = Some(pipe_of(e));
        }
    }
    Some(Pipes {
        command: eps[0]?,
        status: eps[1]?,
        data_in: eps[2]?,
        data_out: eps[3]?,
    })
}

/// The pre-v3.15 `uas.c` fallback for firmware without Pipe Usage
/// descriptors: command = EP1 OUT, status = EP1 IN, data-in = EP2 IN,
/// data-out = EP2 OUT, provided the altsetting has those endpoints.
#[must_use]
pub fn fixed_order_endpoints<const I: usize, const E: usize, const R: usize>(
    config: &Configuration<I, E, R>,
    interface: u8,
    alt: u8,
) -> Option<Pipes> {
    let find = |addr: u8| {
        config
            .endpoints_of(interface, alt)
            .find(|e| e.desc.address == addr && e.desc.is_bulk())
            .map(pipe_of)
    };
    Some(Pipes {
        command: find(0x01)?,
        status: find(0x81)?,
        data_in: find(0x82)?,
        data_out: find(0x02)?,
    })
}

/// What `uas_use_uas_driver` looks at besides the configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeviceInfo<'a> {
    /// `idVendor`.
    pub vendor: u16,
    /// `idProduct`.
    pub product: u16,
    /// Connection speed.
    pub speed: Speed,
    /// `bMaxPower` of the active configuration, raw.
    pub max_power: u8,
    /// `udev->manufacturer`, if read.
    pub manufacturer: Option<&'a str>,
    /// `udev->product`, if read.
    pub product_name: Option<&'a str>,
}

impl DeviceInfo<'_> {
    /// From an enumerated device and its configuration, without strings.
    #[must_use]
    pub fn of<const I: usize, const E: usize, const R: usize>(
        dev: &usb::Device,
        config: &Configuration<I, E, R>,
    ) -> Self {
        Self {
            vendor: dev.descriptor.vendor_id,
            product: dev.descriptor.product_id,
            speed: dev.speed,
            max_power: config.desc.max_power,
            manufacturer: None,
            product_name: None,
        }
    }
}

/// Why `uas_use_uas_driver` said no.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Decline {
    /// No UAS altsetting.
    NoUasAltsetting,
    /// The UAS altsetting does not name all four pipes.
    NoPipes,
    /// `US_FL_IGNORE_UAS`, from the table, the caller, or the ASMedia /
    /// HIKSEMI rules ("UAS is ignored for this device, using
    /// usb-storage instead").
    IgnoreUas,
    /// A SuperSpeed device on a host that cannot do streams ("USB
    /// controller does not support streams, which are required by the
    /// UAS driver").
    NoStreams,
}

/// Linux `uas_use_uas_driver` once the altsetting and pipes are known:
/// the ASMedia bridge rules, the Seagate ATA pass-through rule, the
/// HIKSEMI MD202 rule, `US_FL_IGNORE_UAS`, and the streams requirement on
/// SuperSpeed. Returns the flags to bind with. (`sg_tablesize == 0` has no
/// equivalent: the host trait takes one segment per transfer.)
pub fn use_uas_driver(
    intf: &UasInterface,
    dev: &DeviceInfo<'_>,
    flags: UasFlags,
    host_can_do_streams: bool,
) -> Result<UasFlags, Decline> {
    let mut flags = flags;
    // ASMedia ASM1051/1053/1153 share ids; tell them apart by bMaxPower and
    // the status pipe's stream count.
    if dev.vendor == 0x174c && (dev.product == 0x5106 || dev.product == 0x55aa) {
        if dev.max_power == 0 {
            // ASM1153: fine.
        } else if dev.speed < Speed::Super || intf.pipes.status.max_streams == 32 {
            // No stream info (assume ASM1051), or possibly an ASM1051.
            flags = flags.with(UasFlags::IGNORE_UAS);
        } else {
            // ASM1053: problems with large transfers.
            flags = flags.with(UasFlags::MAX_SECTORS_240);
        }
    }
    // All Seagate enclosures have broken ATA pass-through.
    if dev.vendor == 0x0bc2 {
        flags = flags.with(UasFlags::NO_ATA_1X);
    }
    // RTL9210 in the HIKSEMI MD202.
    if dev.vendor == 0x0bda
        && dev.product == 0x9210
        && dev.manufacturer == Some("HIKSEMI")
        && dev.product_name == Some("MD202")
    {
        flags = flags.with(UasFlags::IGNORE_UAS);
    }
    if flags.contains(UasFlags::IGNORE_UAS) {
        return Err(Decline::IgnoreUas);
    }
    if dev.speed >= Speed::Super && !host_can_do_streams {
        return Err(Decline::NoStreams);
    }
    Ok(flags)
}

/// What [`detect`] decided.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Detection {
    /// Bind UAS on this altsetting with these flags.
    Uas(UasInterface, UasFlags),
    /// Use the Bulk-Only transport on altsetting 0 of `interface`
    /// (`usb::BulkOnly::probe`); `why` says why UAS was not used.
    BulkOnly {
        /// The interface.
        interface: u8,
        /// Why not UAS.
        why: Decline,
    },
    /// Neither: no mass-storage interface, or a UAS-only interface that
    /// UAS declined.
    None(Option<Decline>),
}

/// `uas_probe` up to the decision, and `storage_probe`'s "uas would take
/// it" counterpart: the first interface whose altsetting 0 matches the
/// mass-storage class rows; its UAS altsetting and pipes
/// ([`find_endpoints`], or [`fixed_order_endpoints`] when
/// `fixed_order_fallback`); then [`use_uas_driver`]. When UAS is
/// declined and altsetting 0 speaks Bulk-Only, the answer is
/// [`Detection::BulkOnly`].
#[must_use]
pub fn detect<const I: usize, const E: usize, const R: usize>(
    config: &Configuration<I, E, R>,
    dev: &DeviceInfo<'_>,
    flags: UasFlags,
    fixed_order_fallback: bool,
    host_can_do_streams: bool,
) -> Detection {
    let Some(alt0) = config
        .interfaces()
        .iter()
        .find(|i| i.desc.alternate_setting == 0 && matches_class(&i.desc))
    else {
        return Detection::None(None);
    };
    let n = alt0.desc.interface_number;
    let bot = alt0.desc.protocol == class::PROTOCOL_BULK;
    let fallback = |why| {
        if bot {
            Detection::BulkOnly { interface: n, why }
        } else {
            Detection::None(Some(why))
        }
    };
    let Some(alt) = find_uas_alt_setting(config, n) else {
        return fallback(Decline::NoUasAltsetting);
    };
    let a = alt.desc.alternate_setting;
    let (pipes, source) = match find_endpoints(config, n, a) {
        Some(p) => (p, PipeSource::Descriptors),
        None if fixed_order_fallback => match fixed_order_endpoints(config, n, a) {
            Some(p) => (p, PipeSource::FixedOrder),
            None => return fallback(Decline::NoPipes),
        },
        None => return fallback(Decline::NoPipes),
    };
    let intf = UasInterface {
        interface: n,
        alt: a,
        pipes,
        source,
    };
    match use_uas_driver(&intf, dev, flags, host_can_do_streams) {
        Ok(f) => Detection::Uas(intf, f),
        Err(why) => fallback(why),
    }
}

#[cfg(test)]
#[allow(clippy::many_single_char_names)]
mod tests {
    use super::*;
    use std::vec;
    use std::vec::Vec;
    use usb::config::ParseContext;

    /// Alt 0 BOT, alt 1 UAS with pipe usage descriptors (QEMU's endpoint
    /// numbering) and SuperSpeed companions with `MaxStreams = 5`.
    fn blob(pipe_usage: bool, ss: bool) -> Vec<u8> {
        let mut v = vec![9, 2, 0, 0, 1, 1, 0, 0x80, 50];
        let ep = |v: &mut Vec<u8>, addr: u8, streams: u8| {
            v.extend_from_slice(&[7, 5, addr, 2, 0, 4, 0]);
            if ss {
                v.extend_from_slice(&[6, 0x30, 15, streams, 0, 0]);
            }
        };
        v.extend_from_slice(&[9, 4, 0, 0, 2, 8, 6, 0x50, 0]);
        ep(&mut v, 0x81, 0);
        ep(&mut v, 0x02, 0);
        v.extend_from_slice(&[9, 4, 0, 1, 4, 8, 6, 0x62, 0]);
        let (eps, s): ([u8; 4], [u8; 4]) = if pipe_usage {
            ([0x01, 0x82, 0x83, 0x04], [0, 5, 5, 5])
        } else {
            ([0x01, 0x81, 0x82, 0x02], [0, 5, 5, 5])
        };
        for (i, (&a, &st)) in eps.iter().zip(s.iter()).enumerate() {
            ep(&mut v, a, st);
            if pipe_usage {
                v.extend_from_slice(&[4, 0x24, i as u8 + 1, 0]);
            }
        }
        let t = (v.len() as u16).to_le_bytes();
        v[2] = t[0];
        v[3] = t[1];
        v
    }

    fn parse(b: &[u8], speed: Speed) -> Configuration<8, 16> {
        Configuration::parse(b, b.len(), ParseContext::new(speed, 0x0300)).unwrap()
    }

    fn info(speed: Speed) -> DeviceInfo<'static> {
        DeviceInfo {
            vendor: 0x46f4,
            product: 0x0001,
            speed,
            max_power: 50,
            manufacturer: None,
            product_name: None,
        }
    }

    #[test]
    fn finds_uas_altsetting_and_pipes() {
        let b = blob(true, true);
        let c = parse(&b, Speed::Super);
        let p = detect(&c, &info(Speed::Super), UasFlags::NONE, false, true);
        let Detection::Uas(i, f) = p else {
            panic!("{p:?}")
        };
        assert_eq!(
            (i.interface, i.alt, i.source),
            (0, 1, PipeSource::Descriptors)
        );
        assert_eq!(i.pipes.addresses(), [0x01, 0x82, 0x83, 0x04]);
        assert_eq!(i.pipes.status.max_streams, 32);
        assert_eq!(f, UasFlags::NONE);
    }

    #[test]
    fn detection_takes_any_raw_size() {
        let b = blob(true, true);
        let ctx = ParseContext::new(Speed::Super, 0x0300);
        let big = Configuration::<8, 16, 1024>::parse(&b[..], b.len(), ctx).unwrap();
        assert_eq!(
            detect(&big, &info(Speed::Super), UasFlags::NONE, false, true),
            detect(
                &parse(&b, Speed::Super),
                &info(Speed::Super),
                UasFlags::NONE,
                false,
                true
            )
        );
    }

    #[test]
    fn no_streams_on_superspeed_falls_back_to_bot() {
        let b = blob(true, true);
        let c = parse(&b, Speed::Super);
        let p = detect(&c, &info(Speed::Super), UasFlags::NONE, false, false);
        assert_eq!(
            p,
            Detection::BulkOnly {
                interface: 0,
                why: Decline::NoStreams
            }
        );
        // High speed needs no streams.
        let b = blob(true, false);
        let c = parse(&b, Speed::High);
        assert!(matches!(
            detect(&c, &info(Speed::High), UasFlags::NONE, false, false),
            Detection::Uas(..)
        ));
    }

    #[test]
    fn missing_pipe_usage_declines_unless_fixed_order() {
        let b = blob(false, true);
        let c = parse(&b, Speed::Super);
        assert_eq!(
            detect(&c, &info(Speed::Super), UasFlags::NONE, false, true),
            Detection::BulkOnly {
                interface: 0,
                why: Decline::NoPipes
            }
        );
        let Detection::Uas(i, _) = detect(&c, &info(Speed::Super), UasFlags::NONE, true, true)
        else {
            panic!()
        };
        assert_eq!(i.source, PipeSource::FixedOrder);
        assert_eq!(i.pipes.addresses(), [0x01, 0x81, 0x82, 0x02]);
    }

    #[test]
    fn quirk_rules() {
        let b = blob(true, true);
        let c = parse(&b, Speed::Super);
        let Detection::Uas(intf, _) = detect(&c, &info(Speed::Super), UasFlags::NONE, false, true)
        else {
            panic!()
        };
        // IGNORE_UAS from the table.
        assert_eq!(
            use_uas_driver(&intf, &info(Speed::Super), UasFlags::IGNORE_UAS, true),
            Err(Decline::IgnoreUas)
        );
        // ASMedia: 32 streams on the status pipe and MaxPower != 0: ASM1051.
        let mut asm = info(Speed::Super);
        asm.vendor = 0x174c;
        asm.product = 0x55aa;
        assert_eq!(
            use_uas_driver(&intf, &asm, UasFlags::NONE, true),
            Err(Decline::IgnoreUas)
        );
        // MaxPower 0: ASM1153.
        asm.max_power = 0;
        assert_eq!(
            use_uas_driver(&intf, &asm, UasFlags::NONE, true),
            Ok(UasFlags::NONE)
        );
        // 16 streams: ASM1053 with MAX_SECTORS_240.
        asm.max_power = 36;
        let mut i16 = intf;
        i16.pipes.status.max_streams = 16;
        assert_eq!(
            use_uas_driver(&i16, &asm, UasFlags::NONE, true),
            Ok(UasFlags::MAX_SECTORS_240)
        );
        // High-speed ASMedia: no stream info, assume ASM1051.
        asm.speed = Speed::High;
        assert_eq!(
            use_uas_driver(&i16, &asm, UasFlags::NONE, true),
            Err(Decline::IgnoreUas)
        );
        // Seagate: NO_ATA_1X.
        let mut sg = info(Speed::Super);
        sg.vendor = 0x0bc2;
        assert_eq!(
            use_uas_driver(&intf, &sg, UasFlags::NONE, true),
            Ok(UasFlags::NO_ATA_1X)
        );
        // HIKSEMI MD202 by strings only.
        let mut hk = info(Speed::Super);
        hk.vendor = 0x0bda;
        hk.product = 0x9210;
        assert!(use_uas_driver(&intf, &hk, UasFlags::NONE, true).is_ok());
        hk.manufacturer = Some("HIKSEMI");
        hk.product_name = Some("MD202");
        assert_eq!(
            use_uas_driver(&intf, &hk, UasFlags::NONE, true),
            Err(Decline::IgnoreUas)
        );
    }

    #[test]
    fn uas_only_interface_has_no_bot_fallback() {
        // QEMU usb-uas: one altsetting, UAS at alt 0.
        let mut v = vec![9, 2, 0, 0, 1, 1, 0, 0x80, 50];
        v.extend_from_slice(&[9, 4, 0, 0, 4, 8, 6, 0x62, 0]);
        for (i, a) in [0x01u8, 0x82, 0x83, 0x04].into_iter().enumerate() {
            v.extend_from_slice(&[7, 5, a, 2, 0, 2, 0, 4, 0x24, i as u8 + 1, 0]);
        }
        let t = (v.len() as u16).to_le_bytes();
        v[2] = t[0];
        v[3] = t[1];
        let c = parse(&v, Speed::High);
        assert!(matches!(
            detect(&c, &info(Speed::High), UasFlags::NONE, false, true),
            Detection::Uas(UasInterface { alt: 0, .. }, _)
        ));
        assert_eq!(
            detect(&c, &info(Speed::High), UasFlags::IGNORE_UAS, false, true),
            Detection::None(Some(Decline::IgnoreUas))
        );
        // A HID-only configuration: nothing.
        let mut h = vec![9, 2, 25, 0, 1, 1, 0, 0x80, 50];
        h.extend_from_slice(&[9, 4, 0, 0, 1, 3, 1, 1, 0, 7, 5, 0x81, 3, 8, 0, 10]);
        let c = parse(&h, Speed::High);
        assert_eq!(
            detect(&c, &info(Speed::High), UasFlags::NONE, false, true),
            Detection::None(None)
        );
    }
}
