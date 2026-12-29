//! USB Audio Class devices for `halos-usb-audio`, plugged in through
//! [`ClassFunction`]:
//!
//! * [`Uac1Speaker`]: what QEMU's `usb-audio` is: a full-speed UAC1
//!   speaker, 48 kHz stereo S16, an AudioControl interface (header, USB
//!   streaming input terminal, feature unit with mute/volume, speaker
//!   output terminal) and one AudioStreaming interface with altsetting 0
//!   (no endpoint) and 1 (a synchronous isochronous OUT endpoint with a
//!   sampling-frequency control);
//! * [`Uac2Interface`]: a high-speed UAC2 two-channel I/O box: an internal
//!   programmable clock (44.1/48/96/192 kHz) and an external clock behind
//!   a clock selector, a playback interface with two altsettings (24-in-32
//!   and 16-bit) and an asynchronous OUT endpoint with an explicit
//!   feedback endpoint, and an asynchronous capture interface.
//!
//! Descriptor bytes are written here from the Audio 1.0 and 2.0
//! specifications (UAC1 4.3–4.6, UAC2 4.7–4.10, Frmts 2.0); class requests
//! are decoded with the driver's `wire::request` decoder, but the device
//! behaviour (rates, clocks, selector, data timing) is this module's own.

use usb::wire::ch9::{SetupPacket, Speed};
use usb_audio::wire::request::{ClassRequest, Target};

use crate::devices::{ClassFunction, Ctrl, Pkt, VirtualDevice};

fn le16(v: u16) -> [u8; 2] {
    v.to_le_bytes()
}

fn le32(v: u32) -> [u8; 4] {
    v.to_le_bytes()
}
/// Descriptor builders, one per table of the Audio 1.0 and 2.0
/// specifications (and USB 2.0 9.6 for the standard ones), so the
/// functions below read as the device's topology rather than as bytes.
/// The standard descriptors are `halos-usb`'s `ch9` types; the
/// class-specific ones are laid out here from the specifications, naming
/// their type and subtype codes with the driver's `wire` constants (the
/// driver's parsers, which decode what these encode, are not used).
mod desc {
    use usb::wire::ch9::{EndpointDescriptor, InterfaceAssociation, InterfaceDescriptor};
    use usb_audio::wire::stream::{AS_GENERAL, EP_GENERAL, FORMAT_TYPE, FORMAT_TYPE_I};
    use usb_audio::wire::{CLASS_AUDIO, DT_CS_ENDPOINT, DT_CS_INTERFACE};

    use usb_audio::wire::ac::{
        CLOCK_SELECTOR, CLOCK_SOURCE, FEATURE_UNIT, HEADER, INPUT_TERMINAL, OUTPUT_TERMINAL,
    };

    pub(super) use usb_audio::wire::ac::{
        INPUT_TERMINAL_MICROPHONE as MICROPHONE, OUTPUT_TERMINAL_SPEAKER as SPEAKER,
        TERMINAL_STREAMING as USB_STREAMING,
    };
    pub(super) use usb_audio::wire::stream::tag::PCM;
    pub(super) use usb_audio::wire::{
        SUBCLASS_AUDIOCONTROL as AUDIOCONTROL, SUBCLASS_AUDIOSTREAMING as AUDIOSTREAMING,
        UAC_VERSION_2 as IP_VERSION_02_00,
    };

    /// Isochronous endpoint `bmAttributes` (USB 2.0 Table 9-13): transfer
    /// type, synchronisation type (bits 3:2), usage (bits 5:4).
    pub(super) mod attr {
        /// Isochronous.
        pub(in super::super) const ISOC: u8 = 0x01;
        /// Asynchronous.
        pub(in super::super) const ASYNC: u8 = 0x04;
        /// Synchronous.
        pub(in super::super) const SYNC: u8 = 0x0c;
        /// Feedback endpoint.
        pub(in super::super) const FEEDBACK: u8 = 0x10;
    }

    fn le16(v: u16) -> [u8; 2] {
        v.to_le_bytes()
    }
    fn le32(v: u32) -> [u8; 4] {
        v.to_le_bytes()
    }

    /// A class-specific descriptor of `kind`: `bLength`, `bDescriptorType`,
    /// `bDescriptorSubtype`, then `fields` in order.
    fn cs(kind: u8, subtype: u8, fields: &[&[u8]]) -> Vec<u8> {
        let mut v = vec![0, kind, subtype];
        for f in fields {
            v.extend_from_slice(f);
        }
        v[0] = v.len() as u8;
        v
    }
    /// A `CS_INTERFACE` descriptor.
    fn cs_interface(subtype: u8, fields: &[&[u8]]) -> Vec<u8> {
        cs(DT_CS_INTERFACE, subtype, fields)
    }

    /// Standard interface descriptor (USB 2.0 9.6.5), class Audio.
    pub(super) fn interface(num: u8, alt: u8, endpoints: u8, sub: u8, protocol: u8) -> [u8; 9] {
        InterfaceDescriptor {
            interface_number: num,
            alternate_setting: alt,
            num_endpoints: endpoints,
            class: CLASS_AUDIO,
            sub_class: sub,
            protocol,
            interface: 0,
        }
        .to_bytes()
    }
    /// Interface association (USB IAD ECN), an audio function.
    pub(super) fn iad(first: u8, count: u8, protocol: u8) -> [u8; 8] {
        InterfaceAssociation {
            first_interface: first,
            interface_count: count,
            function_class: CLASS_AUDIO,
            function_sub_class: 0,
            function_protocol: protocol,
            function: 0,
        }
        .to_bytes()
    }
    /// Standard isochronous endpoint (USB 2.0 9.6.6).
    pub(super) fn endpoint(addr: u8, attributes: u8, max_packet: u16, interval: u8) -> [u8; 7] {
        EndpointDescriptor {
            address: addr,
            attributes,
            max_packet_size: max_packet,
            interval,
        }
        .to_bytes()
    }
    /// UAC1 standard AS isochronous endpoint (UAC1 4.6.1.1): the 9-byte
    /// form with `bRefresh` and `bSynchAddress`.
    pub(super) fn endpoint_v1(addr: u8, attributes: u8, max_packet: u16, interval: u8) -> [u8; 9] {
        let e = endpoint(addr, attributes, max_packet, interval);
        [9, e[1], e[2], e[3], e[4], e[5], e[6], 0, 0]
    }

    /// UAC1 class-specific AC header (4.3.2): bcdADC 1.00, the streaming
    /// interfaces in the collection.
    pub(super) fn ac_header_v1(total: u16, streaming: &[u8]) -> Vec<u8> {
        let count = [streaming.len() as u8];
        cs_interface(HEADER, &[&le16(0x0100), &le16(total), &count, streaming])
    }
    /// UAC1 input terminal (4.3.2.1): no associated terminal, no names.
    pub(super) fn input_terminal_v1(id: u8, kind: u16, channels: u8, config: u16) -> Vec<u8> {
        cs_interface(
            INPUT_TERMINAL,
            &[&[id], &le16(kind), &[0, channels], &le16(config), &[0, 0]],
        )
    }
    /// UAC1 output terminal (4.3.2.2).
    pub(super) fn output_terminal_v1(id: u8, kind: u16, source: u8) -> Vec<u8> {
        cs_interface(OUTPUT_TERMINAL, &[&[id], &le16(kind), &[0, source, 0]])
    }
    /// UAC1 feature unit (4.3.2.5) with 1-byte controls: `master`, then
    /// none per channel.
    pub(super) fn feature_unit_v1(id: u8, source: u8, master: u8, channels: u8) -> Vec<u8> {
        let per_channel = vec![0; usize::from(channels)];
        cs_interface(
            FEATURE_UNIT,
            &[&[id, source, 1, master], &per_channel, &[0]],
        )
    }
    /// UAC1 AS general (4.5.2).
    pub(super) fn as_general_v1(link: u8, delay: u8, format: u16) -> Vec<u8> {
        cs_interface(AS_GENERAL, &[&[link, delay], &le16(format)])
    }
    /// Type I format (Frmts 1.0 2.2.5) with discrete rates (3 bytes each).
    pub(super) fn format_type_i_v1(channels: u8, subframe: u8, bits: u8, rates: &[u32]) -> Vec<u8> {
        let mut v = cs_interface(
            FORMAT_TYPE,
            &[&[FORMAT_TYPE_I, channels, subframe, bits, rates.len() as u8]],
        );
        for r in rates {
            v.extend_from_slice(&le32(*r)[..3]);
        }
        v[0] = v.len() as u8;
        v
    }
    /// UAC1 class-specific isochronous endpoint (4.6.1.2): `attributes`
    /// (`UAC_EP_CS_ATTR_*`), no lock delay.
    pub(super) fn cs_endpoint_v1(attributes: u8) -> Vec<u8> {
        cs(DT_CS_ENDPOINT, EP_GENERAL, &[&[attributes, 0], &le16(0)])
    }

    /// UAC2 class-specific AC header (4.7.2): bcdADC 2.00, no controls.
    pub(super) fn ac_header_v2(category: u8, total: u16) -> Vec<u8> {
        cs_interface(HEADER, &[&le16(0x0200), &[category], &le16(total), &[0]])
    }
    /// UAC2 clock source (4.7.2.1): no associated terminal, no name.
    pub(super) fn clock_source(id: u8, attributes: u8, controls: u8) -> Vec<u8> {
        cs_interface(CLOCK_SOURCE, &[&[id, attributes, controls, 0, 0]])
    }
    /// UAC2 clock selector (4.7.2.2).
    pub(super) fn clock_selector(id: u8, pins: &[u8], controls: u8) -> Vec<u8> {
        cs_interface(
            CLOCK_SELECTOR,
            &[&[id, pins.len() as u8], pins, &[controls, 0]],
        )
    }
    /// UAC2 input terminal (4.7.2.4).
    pub(super) fn input_terminal_v2(
        id: u8,
        kind: u16,
        clock: u8,
        channels: u8,
        config: u32,
    ) -> Vec<u8> {
        cs_interface(
            INPUT_TERMINAL,
            &[
                &[id],
                &le16(kind),
                &[0, clock, channels],
                &le32(config),
                &[0, 0, 0, 0],
            ],
        )
    }
    /// UAC2 output terminal (4.7.2.5).
    pub(super) fn output_terminal_v2(id: u8, kind: u16, source: u8, clock: u8) -> Vec<u8> {
        cs_interface(
            OUTPUT_TERMINAL,
            &[&[id], &le16(kind), &[0, source, clock], &le16(0), &[0]],
        )
    }
    /// UAC2 feature unit (4.7.2.8) with 4-byte controls: `master`, then
    /// none per channel.
    pub(super) fn feature_unit_v2(id: u8, source: u8, master: u32, channels: u8) -> Vec<u8> {
        let per_channel = vec![0; 4 * usize::from(channels)];
        cs_interface(
            FEATURE_UNIT,
            &[&[id, source], &le32(master), &per_channel, &[0]],
        )
    }
    /// UAC2 AS general (4.9.2): type I, `formats` bits.
    pub(super) fn as_general_v2(link: u8, formats: u32, channels: u8, config: u32) -> Vec<u8> {
        cs_interface(
            AS_GENERAL,
            &[
                &[link, 0, FORMAT_TYPE_I],
                &le32(formats),
                &[channels],
                &le32(config),
                &[0],
            ],
        )
    }
    /// Type I format v2 (Frmts 2.0 4.1.1).
    pub(super) fn format_type_i_v2(subslot: u8, bits: u8) -> Vec<u8> {
        cs_interface(FORMAT_TYPE, &[&[FORMAT_TYPE_I, subslot, bits]])
    }
    /// UAC2 class-specific isochronous endpoint (4.10.1.2): no controls,
    /// no lock delay.
    pub(super) fn cs_endpoint_v2() -> Vec<u8> {
        cs(DT_CS_ENDPOINT, EP_GENERAL, &[&[0, 0, 0], &le16(0)])
    }
}

/// One isochronous OUT packet the device received.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Received {
    /// Virtual time it ran (ns).
    pub at_ns: u64,
    /// Its bytes.
    pub data: Vec<u8>,
}

/// A fault [`Uac1Speaker::inject`] arms.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Uac1Fault {
    /// STALL the next SET_CUR(SAMPLING_FREQ) (once).
    StallRateSet,
    /// Answer GET_CUR(SAMPLING_FREQ) with zeros from now on (a device
    /// that cannot read its rate).
    ZeroRateRead,
}

/// A fault [`Uac2Interface::inject`] arms; each stays until
/// [`Uac2Interface::heal`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Uac2Fault {
    /// STALL every SET_CUR.
    StallSetCur,
    /// STALL GET_RANGE.
    StallRange,
    /// STALL SET_CUR(SAM_FREQ) on the internal clock only.
    StallRateSet,
}

/// QEMU-style UAC1 speaker state.
#[derive(Debug, Clone)]
pub struct Uac1Speaker {
    /// The sampling frequency set on the endpoint.
    pub rate: u32,
    /// Altsetting of interface 1.
    pub alt: u8,
    /// Packets received on endpoint 0x01 while on altsetting 1.
    pub received: Vec<Received>,
    /// Every SET_CUR(SAMPLING_FREQ) value seen.
    pub rate_sets: Vec<u32>,
    /// Feature unit mute.
    pub mute: bool,
    /// Feature unit volume (1/256 dB).
    pub volume: i16,
    /// STALL the next SET_CUR(SAMPLING_FREQ) ([`Uac1Fault::StallRateSet`]).
    stall_rate_set: bool,
    /// Answer GET_CUR(SAMPLING_FREQ) with zeros (a device that cannot
    /// read its rate; [`Uac1Fault::ZeroRateRead`]).
    zero_rate_read: bool,
}

impl Default for Uac1Speaker {
    fn default() -> Self {
        Self {
            rate: 48000,
            alt: 0,
            received: Vec::new(),
            rate_sets: Vec::new(),
            mute: false,
            volume: 0,
            stall_rate_set: false,
            zero_rate_read: false,
        }
    }
}

impl Uac1Speaker {
    /// QEMU's `usb-audio` ids.
    pub const VENDOR: u16 = 0x46f4;
    /// Product id.
    pub const PRODUCT: u16 = 0x0002;
    /// wMaxPacketSize of the OUT endpoint: 48 stereo S16 frames per frame.
    pub const MAX_PACKET: u16 = 192;

    /// Arm a fault.
    pub fn inject(&mut self, fault: Uac1Fault) {
        match fault {
            Uac1Fault::StallRateSet => self.stall_rate_set = true,
            Uac1Fault::ZeroRateRead => self.zero_rate_read = true,
        }
    }

    /// A full-speed device carrying this function.
    #[must_use]
    pub fn device() -> VirtualDevice {
        VirtualDevice::with_class(
            Speed::Full,
            Self::VENDOR,
            Self::PRODUCT,
            Box::new(Self::default()),
        )
    }
}

impl ClassFunction for Uac1Speaker {
    fn descriptors(&self, _speed: Speed) -> (Vec<u8>, u8) {
        use desc::{
            AUDIOCONTROL, AUDIOSTREAMING, PCM, SPEAKER, USB_STREAMING, ac_header_v1, as_general_v1,
            attr, cs_endpoint_v1, endpoint_v1, feature_unit_v1, format_type_i_v1,
            input_terminal_v1, interface, output_terminal_v1,
        };
        use usb_audio::wire::stream::ep_attr::SAMPLE_RATE;
        let mut v = Vec::new();
        // Interface 0: AudioControl.
        v.extend_from_slice(&interface(0, 0, 0, AUDIOCONTROL, 0));
        let mut ac = Vec::new();
        // Input terminal 1: USB streaming, 2 channels, L+R.
        ac.extend_from_slice(&input_terminal_v1(1, USB_STREAMING, 2, 0x0003));
        // Feature unit 2 fed by 1: master mute+volume, no per-channel controls.
        ac.extend(feature_unit_v1(2, 1, 0x03, 2));
        // Output terminal 3: speaker, fed by 2.
        ac.extend_from_slice(&output_terminal_v1(3, SPEAKER, 2));
        // Header: one streaming interface (1).
        let header = ac_header_v1(0, &[1]);
        v.extend(ac_header_v1((header.len() + ac.len()) as u16, &[1]));
        v.extend(ac);
        // Interface 1 altsetting 0: AudioStreaming, no endpoint.
        v.extend_from_slice(&interface(1, 0, 0, AUDIOSTREAMING, 0));
        // Altsetting 1: one endpoint.
        v.extend_from_slice(&interface(1, 1, 1, AUDIOSTREAMING, 0));
        // AS general: terminal 1, delay 1, PCM.
        v.extend_from_slice(&as_general_v1(1, 1, PCM));
        // Format type I: 2 channels, 2-byte subframes, 16 bits, one rate.
        v.extend(format_type_i_v1(2, 2, 16, &[48000]));
        // Endpoint 0x01 OUT, isochronous synchronous, every frame.
        v.extend_from_slice(&endpoint_v1(
            0x01,
            attr::ISOC | attr::SYNC,
            Self::MAX_PACKET,
            1,
        ));
        // Class-specific endpoint: sampling frequency control, no lock delay.
        v.extend_from_slice(&cs_endpoint_v1(SAMPLE_RATE));
        (v, 2)
    }

    fn control(&mut self, setup: SetupPacket, out: &[u8], _now_ns: u64) -> Ctrl {
        let Some(r) = ClassRequest::decode(setup) else {
            return Ctrl::Stall;
        };
        match (r.target, r.is_in, r.request, r.control) {
            // Endpoint SAMPLING_FREQ_CONTROL.
            (Target::Endpoint(0x01), false, 0x01, 0x01) => {
                if std::mem::take(&mut self.stall_rate_set) || out.len() < 3 {
                    return Ctrl::Stall;
                }
                let rate = u32::from(out[0]) | u32::from(out[1]) << 8 | u32::from(out[2]) << 16;
                self.rate_sets.push(rate);
                // One discrete rate: the device keeps 48 kHz whatever is asked.
                if rate == 48000 {
                    self.rate = rate;
                }
                Ctrl::Ok(Vec::new())
            }
            (Target::Endpoint(0x01), true, 0x81, 0x01) => {
                if self.zero_rate_read {
                    Ctrl::Ok(vec![0, 0, 0])
                } else {
                    Ctrl::Ok(self.rate.to_le_bytes()[..3].to_vec())
                }
            }
            // Feature unit 2 on interface 0: mute and volume.
            (
                Target::Entity {
                    interface: 0,
                    entity: 2,
                },
                false,
                0x01,
                1,
            ) => {
                self.mute = out.first().is_some_and(|&b| b != 0);
                Ctrl::Ok(Vec::new())
            }
            (
                Target::Entity {
                    interface: 0,
                    entity: 2,
                },
                true,
                0x81,
                1,
            ) => Ctrl::Ok(vec![u8::from(self.mute)]),
            (
                Target::Entity {
                    interface: 0,
                    entity: 2,
                },
                false,
                0x01,
                2,
            ) if out.len() >= 2 => {
                self.volume = i16::from_le_bytes([out[0], out[1]]);
                Ctrl::Ok(Vec::new())
            }
            (
                Target::Entity {
                    interface: 0,
                    entity: 2,
                },
                true,
                0x81..=0x84,
                2,
            ) => {
                let v: i16 = match r.request {
                    0x81 => self.volume,
                    0x82 => -0x8000 + 1,
                    0x83 => 0,
                    _ => 0x100,
                };
                Ctrl::Ok(v.to_le_bytes().to_vec())
            }
            _ => Ctrl::Stall,
        }
    }

    fn set_interface(&mut self, interface: u8, alt: u8) -> bool {
        match (interface, alt) {
            (0, 0) => true,
            (1, 0 | 1) => {
                self.alt = alt;
                true
            }
            _ => false,
        }
    }

    fn transfer(&mut self, ep: u8, _stream: u16, data: &[u8], _max: usize, now_ns: u64) -> Pkt {
        if ep != 0x01 || self.alt != 1 {
            return Pkt::Stall;
        }
        self.received.push(Received {
            at_ns: now_ns,
            data: data.to_vec(),
        });
        Pkt::Data(Vec::new())
    }

    fn bus_reset(&mut self) {
        self.alt = 0;
    }

    fn clone_box(&self) -> Box<dyn ClassFunction> {
        Box::new(self.clone())
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

/// The UAC2 I/O box's state.
#[derive(Debug, Clone)]
pub struct Uac2Interface {
    /// Internal clock (id 10) rate.
    pub internal_rate: u32,
    /// External clock (id 11) rate (read-only).
    pub external_rate: u32,
    /// Whether the external clock has a signal (its CLOCK_VALID).
    pub external_valid: bool,
    /// Clock selector (id 9) position: 1 internal, 2 external.
    pub selector: u8,
    /// Playback interface (1) altsetting.
    pub playback_alt: u8,
    /// Capture interface (2) altsetting.
    pub capture_alt: u8,
    /// Packets received on 0x01.
    pub received: Vec<Received>,
    /// The device's clock error against nominal, in parts per million:
    /// feedback reports `rate * (1 + ppm / 1e6)`, capture produces at it.
    pub ppm: i32,
    /// Feedback values sent.
    pub feedback_sent: u32,
    /// Bytes produced on the capture endpoint so far (the sample bytes are
    /// this running counter, modulo 256).
    pub captured_bytes: u64,
    /// Capture frames owed, in units of 1/8000 frame times 1e6 (an
    /// accumulator of `rate * (1e6 + ppm)` per microframe).
    capture_acc: u64,
    /// [`Uac2Fault::StallSetCur`].
    stall_set_cur: bool,
    /// [`Uac2Fault::StallRange`].
    stall_range: bool,
    /// [`Uac2Fault::StallRateSet`].
    stall_rate_set: bool,
    /// Every class request decoded, in order.
    pub log: Vec<ClassRequest>,
}

impl Default for Uac2Interface {
    fn default() -> Self {
        Self {
            internal_rate: 48000,
            external_rate: 48000,
            external_valid: false,
            selector: 1,
            playback_alt: 0,
            capture_alt: 0,
            received: Vec::new(),
            ppm: 0,
            feedback_sent: 0,
            captured_bytes: 0,
            capture_acc: 0,
            stall_set_cur: false,
            stall_range: false,
            stall_rate_set: false,
            log: Vec::new(),
        }
    }
}

impl Uac2Interface {
    /// Vendor id (pid.codes test range).
    pub const VENDOR: u16 = 0x1209;
    /// Product id.
    pub const PRODUCT: u16 = 0x0002;
    /// wMaxPacketSize of the data endpoints: 36 frames of 8 bytes.
    pub const MAX_PACKET: u16 = 288;
    /// Internal clock id.
    pub const INTERNAL: u8 = 10;
    /// External clock id.
    pub const EXTERNAL: u8 = 11;
    /// Selector id.
    pub const SELECTOR: u8 = 9;

    /// Arm a fault.
    pub fn inject(&mut self, fault: Uac2Fault) {
        match fault {
            Uac2Fault::StallSetCur => self.stall_set_cur = true,
            Uac2Fault::StallRange => self.stall_range = true,
            Uac2Fault::StallRateSet => self.stall_rate_set = true,
        }
    }

    /// Disarm every fault.
    pub fn heal(&mut self) {
        self.stall_set_cur = false;
        self.stall_range = false;
        self.stall_rate_set = false;
    }

    /// A high-speed device carrying this function.
    #[must_use]
    pub fn device() -> VirtualDevice {
        VirtualDevice::with_class(
            Speed::High,
            Self::VENDOR,
            Self::PRODUCT,
            Box::new(Self::default()),
        )
    }

    /// The rate the selected clock runs at.
    #[must_use]
    pub fn current_rate(&self) -> u32 {
        if self.selector == 2 {
            self.external_rate
        } else {
            self.internal_rate
        }
    }

    fn actual_millihz(&self) -> u64 {
        (u64::from(self.current_rate()) * 1000)
            .saturating_mul((1_000_000i64 + i64::from(self.ppm)).max(0).cast_unsigned())
            / 1_000_000
    }

    fn range_block(&self, clock: u8) -> Vec<u8> {
        let ranges: &[(u32, u32, u32)] = if clock == Self::INTERNAL {
            &[
                (44100, 44100, 0),
                (48000, 96000, 48000),
                (192_000, 192_000, 0),
            ]
        } else {
            &[(self.external_rate, self.external_rate, 0)]
        };
        let mut v = le16(ranges.len() as u16).to_vec();
        for &(a, b, c) in ranges {
            v.extend_from_slice(&le32(a));
            v.extend_from_slice(&le32(b));
            v.extend_from_slice(&le32(c));
        }
        v
    }

    fn as_interface(
        v: &mut Vec<u8>,
        ifnum: u8,
        link: u8,
        alts: &[(u8, u8)],
        ep: u8,
        feedback: bool,
    ) {
        use desc::{
            AUDIOSTREAMING, IP_VERSION_02_00, PCM, as_general_v2, attr, cs_endpoint_v2, endpoint,
            format_type_i_v2, interface,
        };
        v.extend_from_slice(&interface(ifnum, 0, 0, AUDIOSTREAMING, IP_VERSION_02_00));
        for (i, &(subslot, bits)) in alts.iter().enumerate() {
            let neps = if feedback { 2 } else { 1 };
            v.extend_from_slice(&interface(
                ifnum,
                i as u8 + 1,
                neps,
                AUDIOSTREAMING,
                IP_VERSION_02_00,
            ));
            // AS general v2: terminal link, no controls, type I PCM, 2 ch, L+R.
            v.extend_from_slice(&as_general_v2(link, u32::from(PCM), 2, 3));
            // Format type I v2: subslot, bit resolution.
            v.extend_from_slice(&format_type_i_v2(subslot, bits));
            // Data endpoint: isochronous asynchronous, every microframe.
            v.extend_from_slice(&endpoint(ep, attr::ISOC | attr::ASYNC, Self::MAX_PACKET, 1));
            v.extend_from_slice(&cs_endpoint_v2());
            if feedback {
                // Explicit feedback endpoint: isochronous, usage feedback,
                // 4 bytes, every 8 microframes.
                v.extend_from_slice(&endpoint(0x81, attr::ISOC | attr::FEEDBACK, 4, 4));
            }
        }
    }
}

impl ClassFunction for Uac2Interface {
    fn device_class(&self) -> (u8, u8, u8) {
        (0xef, 2, 1)
    }

    fn descriptors(&self, _speed: Speed) -> (Vec<u8>, u8) {
        use desc::{
            AUDIOCONTROL, IP_VERSION_02_00, MICROPHONE, SPEAKER, USB_STREAMING, ac_header_v2,
            clock_selector, clock_source, feature_unit_v2, iad, input_terminal_v2, interface,
            output_terminal_v2,
        };
        use usb_audio::wire::ac::{CLOCK_SOURCE_TYPE_EXT, CLOCK_SOURCE_TYPE_INT_PROG};
        let mut v = Vec::new();
        // IAD: interfaces 0..=2, audio function, UAC2.
        v.extend_from_slice(&iad(0, 3, IP_VERSION_02_00));
        // Interface 0: AudioControl, UAC2.
        v.extend_from_slice(&interface(0, 0, 0, AUDIOCONTROL, IP_VERSION_02_00));
        let mut ac = Vec::new();
        // Clock source 10: internal programmable, freq r/w, valid r.
        ac.extend_from_slice(&clock_source(
            Self::INTERNAL,
            CLOCK_SOURCE_TYPE_INT_PROG,
            0x07,
        ));
        // Clock source 11: external, freq r, valid r.
        ac.extend_from_slice(&clock_source(Self::EXTERNAL, CLOCK_SOURCE_TYPE_EXT, 0x05));
        // Clock selector 9: pins 10, 11; selector r/w.
        ac.extend(clock_selector(
            Self::SELECTOR,
            &[Self::INTERNAL, Self::EXTERNAL],
            0x03,
        ));
        // Input terminal 1: USB streaming, clock 9, 2 channels, L+R.
        ac.extend_from_slice(&input_terminal_v2(1, USB_STREAMING, Self::SELECTOR, 2, 3));
        // Feature unit 2 fed by 1: master mute r/w + volume r/w, two channels none.
        ac.extend(feature_unit_v2(2, 1, 0x0f, 2));
        // Output terminal 3: speaker, fed by 2, clock 9.
        ac.extend_from_slice(&output_terminal_v2(3, SPEAKER, 2, Self::SELECTOR));
        // Input terminal 4: microphone, clock 9.
        ac.extend_from_slice(&input_terminal_v2(4, MICROPHONE, Self::SELECTOR, 2, 3));
        // Output terminal 5: USB streaming, fed by 4, clock 9.
        ac.extend_from_slice(&output_terminal_v2(5, USB_STREAMING, 4, Self::SELECTOR));
        // AC header v2: I/O box (category 0x08), no controls.
        v.extend_from_slice(&ac_header_v2(0x08, 9 + ac.len() as u16));
        v.extend_from_slice(&ac);
        // Interface 1: playback, alt 1 = 24 bits in 4 bytes, alt 2 = 16 bits.
        Self::as_interface(&mut v, 1, 1, &[(4, 24), (2, 16)], 0x01, true);
        // Interface 2: capture, alt 1 = 24 bits in 4 bytes, from terminal 5.
        Self::as_interface(&mut v, 2, 5, &[(4, 24)], 0x82, false);
        (v, 3)
    }

    fn control(&mut self, setup: SetupPacket, out: &[u8], _now_ns: u64) -> Ctrl {
        let Some(r) = ClassRequest::decode(setup) else {
            return Ctrl::Stall;
        };
        self.log.push(r);
        let Target::Entity {
            interface: 0,
            entity,
        } = r.target
        else {
            // UAC2 pitch on an endpoint: not offered.
            return Ctrl::Stall;
        };
        if !r.is_in && self.stall_set_cur {
            return Ctrl::Stall;
        }
        match (entity, r.is_in, r.request, r.control) {
            // SAM_FREQ CUR.
            (Self::INTERNAL, true, 0x01, 0x01) => Ctrl::Ok(le32(self.internal_rate).to_vec()),
            (Self::EXTERNAL, true, 0x01, 0x01) => Ctrl::Ok(le32(self.external_rate).to_vec()),
            (Self::INTERNAL, false, 0x01, 0x01) if self.stall_rate_set => Ctrl::Stall,
            (Self::INTERNAL, false, 0x01, 0x01) if out.len() >= 4 => {
                let rate = u32::from_le_bytes([out[0], out[1], out[2], out[3]]);
                if matches!(rate, 44100 | 48000 | 96000 | 192_000) {
                    self.internal_rate = rate;
                    self.capture_acc = 0;
                    Ctrl::Ok(Vec::new())
                } else {
                    Ctrl::Stall
                }
            }
            // SAM_FREQ RANGE.
            (Self::INTERNAL | Self::EXTERNAL, true, 0x02, 0x01) => {
                if self.stall_range {
                    Ctrl::Stall
                } else {
                    Ctrl::Ok(self.range_block(entity))
                }
            }
            // CLOCK_VALID CUR.
            (Self::INTERNAL, true, 0x01, 0x02) => Ctrl::Ok(vec![1]),
            (Self::EXTERNAL, true, 0x01, 0x02) => Ctrl::Ok(vec![u8::from(self.external_valid)]),
            // Clock selector CUR.
            (Self::SELECTOR, true, 0x01, 0x01) => Ctrl::Ok(vec![self.selector]),
            (Self::SELECTOR, false, 0x01, 0x01) => match out.first() {
                Some(&p @ 1..=2) => {
                    self.selector = p;
                    Ctrl::Ok(Vec::new())
                }
                _ => Ctrl::Stall,
            },
            _ => Ctrl::Stall,
        }
    }

    fn set_interface(&mut self, interface: u8, alt: u8) -> bool {
        match (interface, alt) {
            (0, 0) => true,
            (1, 0..=2) => {
                self.playback_alt = alt;
                true
            }
            (2, 0 | 1) => {
                self.capture_alt = alt;
                self.capture_acc = 0;
                true
            }
            _ => false,
        }
    }

    fn transfer(&mut self, ep: u8, _stream: u16, data: &[u8], max: usize, now_ns: u64) -> Pkt {
        match ep {
            0x01 if self.playback_alt != 0 => {
                self.received.push(Received {
                    at_ns: now_ns,
                    data: data.to_vec(),
                });
                Pkt::Data(Vec::new())
            }
            0x81 if self.playback_alt != 0 => {
                // 16.16 frames per microframe at the device's actual rate.
                let v = (self.actual_millihz() << 16) / 8_000_000;
                self.feedback_sent += 1;
                Pkt::Data(le32(v as u32)[..max.min(4)].to_vec())
            }
            0x82 if self.capture_alt != 0 => {
                // Frames due this microframe at the actual rate.
                self.capture_acc += self.actual_millihz();
                let frames = self.capture_acc / 8_000_000;
                self.capture_acc %= 8_000_000;
                let bytes = (frames as usize * 8).min(max / 8 * 8);
                let v = (0..bytes)
                    .map(|i| (self.captured_bytes + i as u64) as u8)
                    .collect();
                self.captured_bytes += bytes as u64;
                Pkt::Data(v)
            }
            _ => Pkt::Stall,
        }
    }

    fn bus_reset(&mut self) {
        self.playback_alt = 0;
        self.capture_alt = 0;
    }

    fn clone_box(&self) -> Box<dyn ClassFunction> {
        Box::new(self.clone())
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}
