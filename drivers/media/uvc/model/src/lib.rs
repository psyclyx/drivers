//! # halos-uvc-model
//!
//! A USB Video Class camera for `halos-usb-model`'s bus, plugged in
//! through [`usb_model::ClassFunction`]:
//!
//! * interface 0, VideoControl: header, a camera terminal (auto-exposure
//!   mode, exposure, focus, zoom, auto focus), a processing unit
//!   (brightness, contrast, saturation, sharpness, white balance, gain,
//!   power-line frequency, auto white balance), a vendor extension unit
//!   with two controls, a streaming output terminal, and an interrupt
//!   status endpoint (`0x83`);
//! * interface 1, VideoStreaming: an input header, then the formats of
//!   [`ModelConfig::formats`] (by default uncompressed YUY2 at 640×480
//!   and 320×240, NV12 at 320×240, MJPEG at 640×480 and 320×240 with a
//!   still image frame descriptor, and frame-based H.264 at 320×240) with
//!   a color matching descriptor, and the streaming endpoint `0x81`:
//!   isochronous on altsettings 1.. (128 to 3072 bytes per microframe at
//!   high speed) or bulk on altsetting 0.
//!
//! The camera answers the probe/commit controls in the 26/34/48-byte form
//! of its `bcdUVC` (adjusting the interval, computing the frame size and
//! the bandwidth it needs), the unit and terminal controls with
//! `GET_CUR/MIN/MAX/RES/DEF/INFO/LEN` and `SET_CUR` (range-checked, with
//! `VC_REQUEST_ERROR_CODE_CONTROL` after a stall), and once streaming it
//! cuts frames ([`frame_bytes`]) into payloads with a header (FID, EOF,
//! optional PTS and SCR). Faults ([`Fault`]) and device bugs
//! ([`ModelConfig`]: no FID toggle, no EOF, sign-extended bandwidth,
//! GET_MIN/MAX answering two bytes, no GET_DEF) make Linux's workarounds
//! testable.
//!
//! Descriptors are laid out here from the UVC 1.5 specification (3.7–3.9
//! and the payload specifications); the driver's `wire` module provides
//! the subtype constants, decodes the host's class requests and encodes
//! the probe control and payload headers. The camera's behaviour is this
//! module's own.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
#![allow(clippy::cast_possible_truncation, clippy::missing_panics_doc)]

use std::collections::VecDeque;

use sim::Presence;
use usb::wire::ch9::{
    EndpointDescriptor, InterfaceAssociation, InterfaceDescriptor, SetupPacket, Speed,
};
use usb_model::{ClassFunction, Ctrl, Pkt, VirtualDevice};
use uvc::wire::payload::{self, MAX_HEADER, Scr, bfh};
use uvc::wire::probe::{StreamingControl, ctrl_size};
use uvc::wire::request::{ClassRequest, Query, cap, ct, pu, vc as vc_cs, vs as vs_cs};
use uvc::wire::{
    CLASS_VIDEO, DT_CS_ENDPOINT, DT_CS_INTERFACE, Guid, SC_VIDEO_INTERFACE_COLLECTION,
    SC_VIDEOCONTROL, SC_VIDEOSTREAMING, guid, vc, vs,
};

/// The VideoControl interface.
pub const VC_INTERFACE: u8 = 0;
/// The VideoStreaming interface.
pub const VS_INTERFACE: u8 = 1;
/// The streaming endpoint.
pub const STREAM_EP: u8 = 0x81;
/// The status endpoint.
pub const STATUS_EP: u8 = 0x83;
/// Camera terminal id.
pub const CAMERA_ID: u8 = 1;
/// Processing unit id.
pub const PROCESSING_ID: u8 = 2;
/// Extension unit id.
pub const EXTENSION_ID: u8 = 3;
/// Output (streaming) terminal id.
pub const OUTPUT_ID: u8 = 4;
/// The extension unit's GUID.
pub const XU_GUID: Guid = [
    0x55, 0x56, 0x43, 0x2d, 0x4d, 0x4f, 0x44, 0x45, 0x4c, 0x2d, 0x58, 0x55, 0x00, 0x00, 0x00, 0x01,
];
/// The device clock (`dwClockFrequency`, 48 MHz).
pub const CLOCK_HZ: u32 = 48_000_000;

/// A format's kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// Uncompressed with this GUID and bits per pixel.
    Uncompressed(Guid, u8),
    /// MJPEG.
    Mjpeg,
    /// Frame-based with this GUID (variable size).
    FrameBased(Guid),
}

/// A frame size and its intervals.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FrameSpec {
    /// Width.
    pub width: u16,
    /// Height.
    pub height: u16,
    /// Discrete intervals (100 ns), or `[min, max, step]` when `continuous`.
    pub intervals: Vec<u32>,
    /// A continuous range.
    pub continuous: bool,
    /// `dwDefaultFrameInterval`.
    pub default_interval: u32,
}

impl FrameSpec {
    /// A frame with discrete intervals, the first the default.
    #[must_use]
    pub fn discrete(width: u16, height: u16, intervals: &[u32]) -> Self {
        Self {
            width,
            height,
            intervals: intervals.to_vec(),
            continuous: false,
            default_interval: intervals[0],
        }
    }
}

/// A format of the streaming interface.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FormatSpec {
    /// What it is.
    pub kind: Kind,
    /// Its frames (indices 1..).
    pub frames: Vec<FrameSpec>,
    /// Add a still image frame descriptor after the frames.
    pub still: bool,
}

/// How the streaming endpoint is built.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Transport {
    /// Isochronous altsettings 1.. with these `wMaxPacketSize` values
    /// (bits 12:11 extra transactions at high speed).
    Isoch(Vec<u16>),
    /// One bulk endpoint on altsetting 0 with this max packet size and
    /// payload size (`dwMaxPayloadTransferSize`).
    Bulk {
        /// `wMaxPacketSize`.
        max_packet: u16,
        /// Bytes per payload, header included.
        payload: u32,
    },
}

/// How the camera is built.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// Bus speed (full or high).
    pub speed: Speed,
    /// `idVendor`.
    pub vendor: u16,
    /// `idProduct`.
    pub product: u16,
    /// `bcdUVC`.
    pub uvc_version: u16,
    /// The streaming endpoint.
    pub transport: Transport,
    /// The formats, in descriptor order (indices 1..).
    pub formats: Vec<FormatSpec>,
    /// Include the status endpoint.
    pub status_endpoint: bool,
    /// Toggle FID per frame (a `STREAM_NO_FID` device does not).
    pub fid: bool,
    /// Set EOF on a frame's last payload.
    pub eof: bool,
    /// Send a PTS in every payload.
    pub pts: bool,
    /// Send an SCR in every payload.
    pub scr: bool,
    /// Answer GET_DEF on the probe control.
    pub probe_def: bool,
    /// Answer GET_MIN/GET_MAX on the probe with `wCompQuality` only (two
    /// bytes, Bison chipsets).
    pub minmax_two_bytes: bool,
    /// Report `dwMaxPayloadTransferSize` sign-extended from 16 bits
    /// (Chicony 04f2:b50b).
    pub sign_extend_bandwidth: bool,
    /// Report this `dwMaxPayloadTransferSize` instead of the computed one.
    pub payload_override: Option<u32>,
    /// Start frames only every frame interval (otherwise back to back).
    pub pace: bool,
}

impl ModelConfig {
    /// The default camera: high speed, UVC 1.1, isochronous.
    #[must_use]
    pub fn new() -> Self {
        let yuy2 = FormatSpec {
            kind: Kind::Uncompressed(guid::FORMAT_YUY2, 16),
            frames: vec![
                FrameSpec::discrete(640, 480, &[333_333, 666_666, 1_000_000]),
                FrameSpec::discrete(320, 240, &[333_333, 666_666]),
            ],
            still: false,
        };
        let nv12 = FormatSpec {
            kind: Kind::Uncompressed(guid::FORMAT_NV12, 12),
            frames: vec![FrameSpec::discrete(320, 240, &[333_333])],
            still: false,
        };
        let mjpeg = FormatSpec {
            kind: Kind::Mjpeg,
            frames: vec![
                FrameSpec::discrete(640, 480, &[333_333, 666_666]),
                FrameSpec {
                    width: 320,
                    height: 240,
                    intervals: vec![166_666, 1_000_000, 166_667],
                    continuous: true,
                    default_interval: 333_333,
                },
            ],
            still: true,
        };
        let h264 = FormatSpec {
            kind: Kind::FrameBased(guid::FORMAT_H264),
            frames: vec![FrameSpec::discrete(320, 240, &[333_333])],
            still: false,
        };
        Self {
            speed: Speed::High,
            vendor: 0x1209,
            product: 0x0c0c,
            uvc_version: 0x0110,
            transport: Transport::Isoch(vec![128, 512, 1024, 1024 | 1 << 11, 1024 | 2 << 11]),
            formats: vec![yuy2, nv12, mjpeg, h264],
            status_endpoint: true,
            fid: true,
            eof: true,
            pts: false,
            scr: false,
            probe_def: true,
            minmax_two_bytes: false,
            sign_extend_bandwidth: false,
            payload_override: None,
            pace: false,
        }
    }

    /// The same camera on a bulk endpoint.
    #[must_use]
    pub fn bulk(self, max_packet: u16, payload: u32) -> Self {
        Self {
            transport: Transport::Bulk {
                max_packet,
                payload,
            },
            ..self
        }
    }
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self::new()
    }
}

/// Faults the camera can be told to produce.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Stall the next SET_CUR on the probe control (error code 2, wrong state).
    StallProbe,
    /// Stall the next SET_CUR on the commit control.
    StallCommit,
    /// The next `n` streaming packets are lost (transaction errors).
    LosePackets(u32),
    /// The next payload carries the error bit.
    ErrorBit,
    /// Short replies (one byte) to the next control GET.
    ShortReply,
}

/// One camera control.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelControl {
    /// Entity id.
    pub unit: u8,
    /// Selector.
    pub selector: u8,
    /// Size in bytes.
    pub size: u16,
    /// `GET_INFO` capabilities.
    pub info: u8,
    /// Minimum (signed).
    pub min: i64,
    /// Maximum.
    pub max: i64,
    /// Resolution.
    pub res: i64,
    /// Default.
    pub def: i64,
    /// Current.
    pub cur: i64,
}

impl ModelControl {
    fn new(unit: u8, selector: u8, size: u16, info: u8, range: (i64, i64, i64), def: i64) -> Self {
        Self {
            unit,
            selector,
            size,
            info,
            min: range.0,
            max: range.1,
            res: range.2,
            def,
            cur: def,
        }
    }
    fn bytes(&self, v: i64) -> Vec<u8> {
        v.to_le_bytes()[..usize::from(self.size)].to_vec()
    }
}

fn default_controls() -> Vec<ModelControl> {
    let rw = cap::GET | cap::SET;
    vec![
        ModelControl::new(CAMERA_ID, ct::AE_MODE, 1, rw, (0, 0, 0x0f), 8),
        ModelControl::new(
            CAMERA_ID,
            ct::EXPOSURE_TIME_ABSOLUTE,
            4,
            rw | cap::AUTOUPDATE,
            (5, 2500, 1),
            156,
        ),
        ModelControl::new(CAMERA_ID, ct::FOCUS_ABSOLUTE, 2, rw, (0, 250, 5), 0),
        ModelControl::new(CAMERA_ID, ct::ZOOM_ABSOLUTE, 2, rw, (100, 500, 1), 100),
        ModelControl::new(CAMERA_ID, ct::FOCUS_AUTO, 1, rw, (0, 1, 1), 1),
        ModelControl::new(PROCESSING_ID, pu::BRIGHTNESS, 2, rw, (-64, 64, 1), 0),
        ModelControl::new(PROCESSING_ID, pu::CONTRAST, 2, rw, (0, 95, 1), 32),
        ModelControl::new(PROCESSING_ID, pu::SATURATION, 2, rw, (0, 100, 1), 64),
        ModelControl::new(PROCESSING_ID, pu::SHARPNESS, 2, rw, (0, 7, 1), 3),
        ModelControl::new(
            PROCESSING_ID,
            pu::WHITE_BALANCE_TEMPERATURE,
            2,
            rw | cap::AUTOUPDATE,
            (2800, 6500, 10),
            4600,
        ),
        ModelControl::new(PROCESSING_ID, pu::GAIN, 2, rw, (0, 100, 1), 0),
        ModelControl::new(PROCESSING_ID, pu::POWER_LINE_FREQUENCY, 1, rw, (0, 2, 1), 1),
        ModelControl::new(
            PROCESSING_ID,
            pu::WHITE_BALANCE_TEMPERATURE_AUTO,
            1,
            rw,
            (0, 1, 1),
            1,
        ),
        ModelControl::new(EXTENSION_ID, 1, 4, rw, (0, 0xffff, 1), 0x1234),
        ModelControl::new(EXTENSION_ID, 2, 2, cap::GET, (0, 1000, 1), 42),
    ]
}

/// The camera terminal's `bmControls` (bits as `uvc_ctrls[]` indexes
/// them): AE mode 1, exposure absolute 3, focus absolute 5, zoom absolute
/// 9, focus auto 17.
pub const CAMERA_CONTROLS: [u8; 3] = [0b0010_1010, 0b0000_0010, 0b0000_0010];
/// The processing unit's `bmControls`: brightness 0, contrast 1,
/// saturation 3, sharpness 4, white balance temperature 6, gain 9,
/// power-line frequency 10, white balance temperature auto 12.
pub const PROCESSING_CONTROLS: [u8; 2] = [0b0101_1011, 0b0001_0110];

/// The bytes of frame `n` of format `format` (1-based), frame `frame`
/// (1-based) as the camera sends them: uncompressed frames are
/// `w·h·bpp/8` bytes; MJPEG frames start with an SOI and end with an EOI
/// and vary in size; H.264 frames vary in size.
#[must_use]
pub fn frame_bytes(cfg: &ModelConfig, format: u8, frame: u8, n: u32) -> Vec<u8> {
    let f = &cfg.formats[usize::from(format) - 1];
    let fr = &f.frames[usize::from(frame) - 1];
    let area = usize::from(fr.width) * usize::from(fr.height);
    let len = match f.kind {
        Kind::Uncompressed(_, bpp) => area * usize::from(bpp) / 8,
        Kind::Mjpeg => area / 8 - (n as usize % 7) * 101,
        Kind::FrameBased(_) => area / 16 - (n as usize % 5) * 37,
    };
    let mut v: Vec<u8> = (0..len)
        .map(|i| (n as usize * 31 + i * 7 + i / 251) as u8)
        .collect();
    if f.kind == Kind::Mjpeg {
        v[0] = 0xff;
        v[1] = 0xd8;
        v[len - 2] = 0xff;
        v[len - 1] = 0xd9;
    }
    v
}

/// The bus speed's `usb_endpoint_max_periodic_payload` of a `wMaxPacketSize`.
#[must_use]
pub fn psize(speed: Speed, mps: u16) -> u32 {
    let maxp = u32::from(mps & 0x7ff);
    if speed == Speed::High {
        maxp * (u32::from(mps >> 11 & 3) + 1)
    } else {
        maxp
    }
}

/// The frame being sent.
#[derive(Debug, Clone)]
struct Sending {
    bytes: Vec<u8>,
    pos: usize,
    pts: u32,
}

/// The camera.
#[derive(Debug, Clone)]
pub struct UvcCamera {
    cfg: ModelConfig,
    /// The controls.
    pub controls: Vec<ModelControl>,
    /// The probe control's current value.
    pub probe: StreamingControl,
    /// The committed control, once committed.
    pub commit: Option<StreamingControl>,
    /// The streaming interface's altsetting.
    pub alt: u8,
    /// Every class request seen.
    pub requests: Vec<ClassRequest>,
    /// Every probe the host set.
    pub probes_set: Vec<StreamingControl>,
    /// Frames started.
    pub frames_started: u32,
    /// Frames finished (last payload sent).
    pub frames_sent: u32,
    /// Status packets to send on the interrupt endpoint.
    pub status: VecDeque<Vec<u8>>,
    /// Bulk streaming stopped by CLEAR_FEATURE(ENDPOINT_HALT).
    pub halt_clears: u32,
    error_code: u8,
    faults: Vec<Fault>,
    presence: Presence,
    fid: u8,
    sending: Option<Sending>,
    next_frame_ns: u64,
    pending: VecDeque<u8>,
    pending_full: bool,
    bulk_zlp: bool,
}

impl UvcCamera {
    /// A camera.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            controls: default_controls(),
            probe: StreamingControl::default(),
            commit: None,
            alt: 0,
            requests: Vec::new(),
            probes_set: Vec::new(),
            frames_started: 0,
            frames_sent: 0,
            status: VecDeque::new(),
            halt_clears: 0,
            error_code: 0,
            faults: Vec::new(),
            presence: Presence::new(0),
            fid: 0,
            sending: None,
            next_frame_ns: 0,
            pending: VecDeque::new(),
            pending_full: false,
            bulk_zlp: false,
            cfg,
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// The camera stops answering (a device-level surprise removal while
    /// it stays on the port): requests stall, transfers fail.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// Queue a device-level fault.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }

    fn take_fault(&mut self, f: Fault) -> bool {
        if let Some(i) = self.faults.iter().position(|x| *x == f) {
            self.faults.remove(i);
            true
        } else {
            false
        }
    }

    /// Queue a control-change status packet (`bStatusType` 1).
    pub fn push_control_status(&mut self, unit: u8, selector: u8, attribute: u8, value: &[u8]) {
        let mut p = vec![1, unit, 0, selector, attribute];
        p.extend_from_slice(value);
        self.status.push_back(p);
    }

    /// Queue a button status packet (`bStatusType` 2, `bEvent` 0).
    pub fn push_button(&mut self, pressed: bool) {
        self.status
            .push_back(vec![2, VS_INTERFACE, 0, u8::from(pressed)]);
    }

    /// The control `selector` of `unit`.
    pub fn control_mut(&mut self, unit: u8, selector: u8) -> Option<&mut ModelControl> {
        self.controls
            .iter_mut()
            .find(|c| c.unit == unit && c.selector == selector)
    }

    // ---- descriptors -------------------------------------------------

    fn class_desc(kind: u8, subtype: u8, fields: &[&[u8]]) -> Vec<u8> {
        let mut v = vec![0, kind, subtype];
        for f in fields {
            v.extend_from_slice(f);
        }
        v[0] = v.len() as u8;
        v
    }

    fn vc_class(&self) -> Vec<u8> {
        let cs = |sub: u8, f: &[&[u8]]| Self::class_desc(DT_CS_INTERFACE, sub, f);
        let pu_size = if self.cfg.uvc_version >= 0x0150 { 3 } else { 2 };
        let mut pu_ctrls = PROCESSING_CONTROLS.to_vec();
        pu_ctrls.resize(pu_size, 0);
        let camera = cs(
            vc::INPUT_TERMINAL,
            &[
                &[CAMERA_ID],
                &vc::tt::ITT_CAMERA.to_le_bytes(),
                &[0, 0],
                &[0, 0, 0, 0, 0, 0],
                &[CAMERA_CONTROLS.len() as u8],
                &CAMERA_CONTROLS,
            ],
        );
        let mut processing = cs(
            vc::PROCESSING_UNIT,
            &[
                &[PROCESSING_ID, CAMERA_ID],
                &0u16.to_le_bytes(),
                &[pu_size as u8],
                &pu_ctrls,
                &[0],
            ],
        );
        if self.cfg.uvc_version >= 0x0110 {
            processing.push(0);
            processing[0] += 1;
        }
        let xu = cs(
            vc::EXTENSION_UNIT,
            &[
                &[EXTENSION_ID],
                &XU_GUID,
                &[2, 1, PROCESSING_ID, 1, 0b11],
                &[0],
            ],
        );
        let ot = cs(
            vc::OUTPUT_TERMINAL,
            &[
                &[OUTPUT_ID],
                &vc::tt::STREAMING.to_le_bytes(),
                &[0, EXTENSION_ID, 0],
            ],
        );
        let body: Vec<u8> = [camera, processing, xu, ot].concat();
        let total = (12 + 1 + body.len()) as u16;
        let header = cs(
            vc::HEADER,
            &[
                &self.cfg.uvc_version.to_le_bytes(),
                &total.to_le_bytes(),
                &CLOCK_HZ.to_le_bytes(),
                &[1, VS_INTERFACE],
            ],
        );
        [header, body].concat()
    }

    fn vs_class(&self) -> Vec<u8> {
        let cs = |sub: u8, f: &[&[u8]]| Self::class_desc(DT_CS_INTERFACE, sub, f);
        let mut body = Vec::new();
        for (i, f) in self.cfg.formats.iter().enumerate() {
            let index = i as u8 + 1;
            let nframes = f.frames.len() as u8;
            let (fmt, ftype) = match f.kind {
                Kind::Uncompressed(g, bpp) => (
                    cs(
                        vs::FORMAT_UNCOMPRESSED,
                        &[&[index, nframes], &g, &[bpp, 1, 0, 0, 0, 0]],
                    ),
                    vs::FRAME_UNCOMPRESSED,
                ),
                Kind::Mjpeg => (
                    cs(vs::FORMAT_MJPEG, &[&[index, nframes, 1, 1, 0, 0, 0, 0]]),
                    vs::FRAME_MJPEG,
                ),
                Kind::FrameBased(g) => (
                    cs(
                        vs::FORMAT_FRAME_BASED,
                        &[&[index, nframes], &g, &[16, 1, 0, 0, 0, 0, 1]],
                    ),
                    vs::FRAME_FRAME_BASED,
                ),
            };
            body.extend_from_slice(&fmt);
            for (k, fr) in f.frames.iter().enumerate() {
                let size = self.max_frame_size(index, k as u8 + 1);
                let n = if fr.continuous {
                    0
                } else {
                    fr.intervals.len() as u8
                };
                let mut ivs = Vec::new();
                for iv in &fr.intervals {
                    ivs.extend_from_slice(&iv.to_le_bytes());
                }
                let bitrate = size * 8 * 30;
                let common: [&[u8]; 4] = [
                    &[k as u8 + 1, 0],
                    &fr.width.to_le_bytes(),
                    &fr.height.to_le_bytes(),
                    &[bitrate.to_le_bytes(), bitrate.to_le_bytes()].concat(),
                ];
                let d = if ftype == vs::FRAME_FRAME_BASED {
                    cs(
                        ftype,
                        &[
                            common[0],
                            common[1],
                            common[2],
                            common[3],
                            &fr.default_interval.to_le_bytes(),
                            &[n],
                            &0u32.to_le_bytes(),
                            &ivs,
                        ],
                    )
                } else {
                    cs(
                        ftype,
                        &[
                            common[0],
                            common[1],
                            common[2],
                            common[3],
                            &size.to_le_bytes(),
                            &fr.default_interval.to_le_bytes(),
                            &[n],
                            &ivs,
                        ],
                    )
                };
                body.extend_from_slice(&d);
            }
            if f.still {
                let mut sizes = Vec::new();
                for fr in &f.frames {
                    sizes.extend_from_slice(&fr.width.to_le_bytes());
                    sizes.extend_from_slice(&fr.height.to_le_bytes());
                }
                body.extend_from_slice(&cs(
                    vs::STILL_IMAGE_FRAME,
                    &[&[0, f.frames.len() as u8], &sizes, &[1, 0]],
                ));
            }
            body.extend_from_slice(&cs(vs::COLORFORMAT, &[&[1, 1, 4]]));
        }
        let p = self.cfg.formats.len();
        let total = (13 + p + body.len()) as u16;
        let header = cs(
            vs::INPUT_HEADER,
            &[
                &[p as u8],
                &total.to_le_bytes(),
                &[STREAM_EP, 0, OUTPUT_ID, 2, 1, 0, 1],
                &vec![0u8; p],
            ],
        );
        [header, body].concat()
    }

    fn interface(num: u8, alt: u8, eps: u8, sub: u8) -> [u8; 9] {
        InterfaceDescriptor {
            interface_number: num,
            alternate_setting: alt,
            num_endpoints: eps,
            class: CLASS_VIDEO,
            sub_class: sub,
            protocol: u8::from(false),
            interface: 0,
        }
        .to_bytes()
    }

    fn endpoint(address: u8, attributes: u8, mps: u16, interval: u8) -> [u8; 7] {
        EndpointDescriptor {
            address,
            attributes,
            max_packet_size: mps,
            interval,
        }
        .to_bytes()
    }

    /// The largest frame of a format and frame (what the frame
    /// descriptor's `dwMaxVideoFrameBufferSize` says).
    #[must_use]
    pub fn max_frame_size(&self, format: u8, frame: u8) -> u32 {
        let Some(f) = self.cfg.formats.get(usize::from(format).wrapping_sub(1)) else {
            return 0;
        };
        let Some(fr) = f.frames.get(usize::from(frame).wrapping_sub(1)) else {
            return 0;
        };
        let area = u32::from(fr.width) * u32::from(fr.height);
        match f.kind {
            Kind::Uncompressed(_, bpp) => area * u32::from(bpp) / 8,
            Kind::Mjpeg => area / 8,
            Kind::FrameBased(_) => area / 16,
        }
    }

    fn all_descriptors(&self, speed: Speed) -> Vec<u8> {
        let mut v = Vec::new();
        v.extend_from_slice(
            &InterfaceAssociation {
                first_interface: VC_INTERFACE,
                interface_count: 2,
                function_class: CLASS_VIDEO,
                function_sub_class: SC_VIDEO_INTERFACE_COLLECTION,
                function_protocol: 0,
                function: 0,
            }
            .to_bytes(),
        );
        let status = self.cfg.status_endpoint;
        v.extend_from_slice(&Self::interface(
            VC_INTERFACE,
            0,
            u8::from(status),
            SC_VIDEOCONTROL,
        ));
        v.extend_from_slice(&self.vc_class());
        if status {
            let interval = if speed == Speed::High { 8 } else { 16 };
            v.extend_from_slice(&Self::endpoint(STATUS_EP, 0x03, 16, interval));
            v.extend_from_slice(&Self::class_desc(
                DT_CS_ENDPOINT,
                vc::EP_INTERRUPT,
                &[&16u16.to_le_bytes()],
            ));
        }
        match &self.cfg.transport {
            Transport::Isoch(sizes) => {
                v.extend_from_slice(&Self::interface(VS_INTERFACE, 0, 0, SC_VIDEOSTREAMING));
                v.extend_from_slice(&self.vs_class());
                for (i, &mps) in sizes.iter().enumerate() {
                    v.extend_from_slice(&Self::interface(
                        VS_INTERFACE,
                        i as u8 + 1,
                        1,
                        SC_VIDEOSTREAMING,
                    ));
                    // Isochronous, asynchronous; every (micro)frame.
                    v.extend_from_slice(&Self::endpoint(STREAM_EP, 0x05, mps, 1));
                }
            }
            Transport::Bulk { max_packet, .. } => {
                v.extend_from_slice(&Self::interface(VS_INTERFACE, 0, 1, SC_VIDEOSTREAMING));
                v.extend_from_slice(&self.vs_class());
                v.extend_from_slice(&Self::endpoint(STREAM_EP, 0x02, *max_packet, 0));
            }
        }
        v
    }

    // ---- probe and commit --------------------------------------------

    fn size(&self) -> usize {
        ctrl_size(self.cfg.uvc_version)
    }

    fn encode(&self, c: &StreamingControl) -> Vec<u8> {
        let mut b = [0u8; 48];
        let n = c.encode(self.size(), &mut b);
        b[..n].to_vec()
    }

    fn largest_psize(&self) -> u32 {
        match &self.cfg.transport {
            Transport::Isoch(s) => s
                .iter()
                .map(|&m| psize(self.cfg.speed, m))
                .max()
                .unwrap_or(0),
            Transport::Bulk { payload, .. } => *payload,
        }
    }

    /// The probe the camera settles on for what the host asked.
    fn settle(&self, asked: &StreamingControl) -> StreamingControl {
        let nformats = self.cfg.formats.len() as u8;
        let format = if (1..=nformats).contains(&asked.format_index) {
            asked.format_index
        } else {
            1
        };
        let f = &self.cfg.formats[usize::from(format) - 1];
        let frame = if (1..=f.frames.len() as u8).contains(&asked.frame_index) {
            asked.frame_index
        } else {
            1
        };
        let fr = &f.frames[usize::from(frame) - 1];
        let interval = if fr.continuous {
            let (min, max, step) = (fr.intervals[0], fr.intervals[1], fr.intervals[2].max(1));
            let v = asked.frame_interval.clamp(min, max);
            min + (v - min) / step * step
        } else {
            *fr.intervals
                .iter()
                .min_by_key(|&&i| i.abs_diff(asked.frame_interval))
                .unwrap_or(&fr.default_interval)
        };
        let size = self.max_frame_size(format, frame);
        let payload = match &self.cfg.transport {
            Transport::Bulk { payload, .. } => *payload,
            Transport::Isoch(_) => {
                let per_s = u64::from(size) * 10_000_000 / u64::from(interval.max(1));
                let units = if self.cfg.speed == Speed::High {
                    8000
                } else {
                    1000
                };
                let need = (per_s.div_ceil(units) + 12) as u32;
                need.min(self.largest_psize())
            }
        };
        let mut payload = self.cfg.payload_override.unwrap_or(payload);
        if self.cfg.sign_extend_bandwidth {
            payload |= 0xffff_0000;
        }
        StreamingControl {
            hint: asked.hint,
            format_index: format,
            frame_index: frame,
            frame_interval: interval,
            key_frame_rate: asked.key_frame_rate,
            p_frame_rate: asked.p_frame_rate,
            comp_quality: asked.comp_quality,
            comp_window_size: asked.comp_window_size,
            delay: 32,
            max_video_frame_size: size,
            max_payload_transfer_size: payload,
            clock_frequency: CLOCK_HZ,
            framing_info: 0x03,
            preferred_version: 1,
            min_version: 1,
            max_version: 1,
            ..StreamingControl::default()
        }
    }

    fn default_probe(&self) -> StreamingControl {
        let f = &self.cfg.formats[0];
        self.settle(&StreamingControl {
            hint: 1,
            format_index: 1,
            frame_index: 1,
            frame_interval: f.frames[0].default_interval,
            comp_quality: 5000,
            ..StreamingControl::default()
        })
    }

    fn stall(&mut self, code: u8) -> Ctrl {
        self.error_code = code;
        Ctrl::Stall
    }

    fn streaming_request(&mut self, r: ClassRequest, out: &[u8]) -> Ctrl {
        let size = self.size();
        match (r.selector, r.query) {
            (vs_cs::PROBE | vs_cs::COMMIT, Query::SetCur) => {
                if usize::from(r.length) != size || out.len() < size {
                    return self.stall(7);
                }
                let c = StreamingControl::decode(out, size, CLOCK_HZ);
                if r.selector == vs_cs::PROBE {
                    if self.take_fault(Fault::StallProbe) {
                        return self.stall(2);
                    }
                    self.probes_set.push(c);
                    self.probe = self.settle(&c);
                } else {
                    if self.take_fault(Fault::StallCommit) {
                        return self.stall(2);
                    }
                    let c = self.settle(&c);
                    self.commit = Some(c);
                    self.fid = 0;
                    self.sending = None;
                    if matches!(self.cfg.transport, Transport::Bulk { .. }) {
                        self.pending.clear();
                        self.bulk_zlp = false;
                    }
                }
                Ctrl::Ok(Vec::new())
            }
            (vs_cs::PROBE, Query::GetCur) => Ctrl::Ok(self.encode(&self.probe)),
            (vs_cs::COMMIT, Query::GetCur) => {
                let c = self.commit.unwrap_or(self.probe);
                Ctrl::Ok(self.encode(&c))
            }
            (vs_cs::PROBE, Query::GetMin | Query::GetMax) => {
                let q = if r.query == Query::GetMin {
                    0u16
                } else {
                    10_000
                };
                if self.cfg.minmax_two_bytes {
                    return Ctrl::Ok(q.to_le_bytes().to_vec());
                }
                let c = StreamingControl {
                    comp_quality: q,
                    key_frame_rate: if r.query == Query::GetMin { 1 } else { 30 },
                    comp_window_size: if r.query == Query::GetMin { 1 } else { 60 },
                    ..self.default_probe()
                };
                Ctrl::Ok(self.encode(&c))
            }
            (vs_cs::PROBE, Query::GetDef) if self.cfg.probe_def => {
                Ctrl::Ok(self.encode(&self.default_probe()))
            }
            (vs_cs::PROBE | vs_cs::COMMIT, Query::GetLen) => {
                Ctrl::Ok((size as u16).to_le_bytes().to_vec())
            }
            (vs_cs::PROBE | vs_cs::COMMIT, Query::GetInfo) => Ctrl::Ok(vec![cap::GET | cap::SET]),
            _ => self.stall(7),
        }
    }

    fn unit_request(&mut self, r: ClassRequest, out: &[u8]) -> Ctrl {
        if r.unit == 0 {
            return if r.selector == vc_cs::REQUEST_ERROR_CODE && r.query == Query::GetCur {
                Ctrl::Ok(vec![self.error_code])
            } else {
                self.stall(6)
            };
        }
        if ![CAMERA_ID, PROCESSING_ID, EXTENSION_ID, OUTPUT_ID].contains(&r.unit) {
            return self.stall(5);
        }
        let short = r.query != Query::SetCur && self.take_fault(Fault::ShortReply);
        let Some(c) = self.control_mut(r.unit, r.selector).cloned() else {
            return self.stall(6);
        };
        let reply = match r.query {
            Query::GetCur if c.info & cap::GET != 0 => c.bytes(c.cur),
            Query::GetMin => c.bytes(c.min),
            Query::GetMax => c.bytes(c.max),
            Query::GetRes => c.bytes(c.res),
            Query::GetDef => c.bytes(c.def),
            Query::GetInfo => vec![c.info],
            Query::GetLen => c.size.to_le_bytes().to_vec(),
            Query::SetCur if c.info & cap::SET != 0 => {
                if out.len() != usize::from(c.size) {
                    return self.stall(7);
                }
                let mut le = [0u8; 8];
                le[..out.len()].copy_from_slice(out);
                let mut v = i64::from_le_bytes(le);
                // Sign-extend signed 2-byte controls with a negative minimum.
                if c.min < 0 && c.size == 2 {
                    v = i64::from(i16::from_le_bytes([le[0], le[1]]));
                }
                // AE mode is a bitmap of one mode.
                let ok = if c.selector == ct::AE_MODE && c.unit == CAMERA_ID {
                    v.count_ones() == 1 && v & c.res != 0
                } else {
                    v >= c.min && v <= c.max && (c.res <= 1 || (v - c.min) % c.res == 0)
                };
                if !ok {
                    return self.stall(4);
                }
                if let Some(m) = self.control_mut(r.unit, r.selector) {
                    m.cur = v;
                }
                return Ctrl::Ok(Vec::new());
            }
            _ => return self.stall(7),
        };
        self.error_code = 0;
        if short {
            Ctrl::Ok(reply[..1].to_vec())
        } else {
            Ctrl::Ok(reply)
        }
    }

    // ---- streaming ---------------------------------------------------

    fn streaming(&self) -> bool {
        self.commit.is_some()
            && match self.cfg.transport {
                Transport::Isoch(_) => self.alt != 0,
                Transport::Bulk { .. } => true,
            }
    }

    /// Start the next frame if it is due.
    fn next_frame(&mut self, now_ns: u64) -> bool {
        if self.sending.is_some() {
            return true;
        }
        let Some(c) = self.commit else {
            return false;
        };
        if self.cfg.pace && now_ns < self.next_frame_ns {
            return false;
        }
        let n = self.frames_started;
        self.frames_started += 1;
        self.next_frame_ns = now_ns + u64::from(c.frame_interval) * 100;
        self.sending = Some(Sending {
            bytes: frame_bytes(&self.cfg, c.format_index, c.frame_index, n),
            pos: 0,
            pts: (now_ns * u64::from(CLOCK_HZ / 1_000_000) / 1000) as u32,
        });
        true
    }

    /// One payload of at most `max` bytes (header included).
    fn payload(&mut self, max: usize, now_ns: u64) -> Option<Vec<u8>> {
        if !self.next_frame(now_ns) {
            return None;
        }
        let pts = self
            .cfg
            .pts
            .then(|| self.sending.as_ref().map_or(0, |s| s.pts));
        let scr = self.cfg.scr.then(|| Scr {
            stc: (now_ns * u64::from(CLOCK_HZ / 1_000_000) / 1000) as u32,
            sof: ((now_ns / 1_000_000) % 2048) as u16,
        });
        let mut h = [0u8; MAX_HEADER];
        let hl = payload::encode(0, pts, scr, &mut h);
        let s = self.sending.as_mut()?;
        let room = max.saturating_sub(hl);
        let n = room.min(s.bytes.len() - s.pos);
        let mut flags = h[1] | if self.cfg.fid { self.fid } else { 0 };
        let last = s.pos + n == s.bytes.len();
        if last && self.cfg.eof {
            flags |= bfh::EOF;
        }
        if self.faults.contains(&Fault::ErrorBit) {
            self.faults.retain(|f| *f != Fault::ErrorBit);
            flags |= bfh::ERR;
        }
        h[1] = flags;
        let mut v = h[..hl].to_vec();
        v.extend_from_slice(&s.bytes[s.pos..s.pos + n]);
        s.pos += n;
        if last {
            self.sending = None;
            self.frames_sent += 1;
            self.fid ^= 1;
        }
        Some(v)
    }

    fn lose(&mut self) -> bool {
        if let Some(i) = self
            .faults
            .iter()
            .position(|f| matches!(f, Fault::LosePackets(_)))
            && let Fault::LosePackets(n) = self.faults[i]
        {
            if n <= 1 {
                self.faults.remove(i);
            } else {
                self.faults[i] = Fault::LosePackets(n - 1);
            }
            return n > 0;
        }
        false
    }

    fn isoch_in(&mut self, max: usize, now_ns: u64) -> Pkt {
        if !self.streaming() {
            return Pkt::Nak;
        }
        let Transport::Isoch(sizes) = &self.cfg.transport else {
            return Pkt::Nak;
        };
        let ep_size = psize(self.cfg.speed, sizes[usize::from(self.alt) - 1]) as usize;
        let lose = self.lose();
        let p = self.payload(max.min(ep_size), now_ns);
        if lose {
            return Pkt::TransactionError;
        }
        p.map_or(Pkt::Nak, Pkt::Data)
    }

    fn bulk_in(&mut self, max: usize, now_ns: u64) -> Pkt {
        if !self.streaming() {
            return Pkt::Nak;
        }
        let Transport::Bulk { payload, .. } = self.cfg.transport else {
            return Pkt::Nak;
        };
        if self.bulk_zlp {
            self.bulk_zlp = false;
            return Pkt::Data(Vec::new());
        }
        // A payload of up to `payload` bytes, cut into transfers of `max`.
        if self.pending.is_empty() {
            let Some(p) = self.payload(payload as usize, now_ns) else {
                return Pkt::Nak;
            };
            self.pending_full = p.len() == payload as usize;
            self.pending = p.into();
        }
        let n = max.min(self.pending.len());
        let chunk: Vec<u8> = self.pending.drain(..n).collect();
        // A payload short of the maximum that ends exactly on a full
        // transfer is closed with a zero-length packet.
        if self.pending.is_empty() && n == max && !self.pending_full {
            self.bulk_zlp = true;
        }
        Pkt::Data(chunk)
    }
}

impl ClassFunction for UvcCamera {
    fn device_class(&self) -> (u8, u8, u8) {
        (0xef, 0x02, 0x01)
    }

    fn descriptors(&self, speed: Speed) -> (Vec<u8>, u8) {
        (self.all_descriptors(speed), 2)
    }

    fn control(&mut self, setup: SetupPacket, out: &[u8], _now_ns: u64) -> Ctrl {
        if !self.presence.is_present() {
            return Ctrl::Stall;
        }
        let Some(r) = ClassRequest::decode(setup) else {
            return Ctrl::Stall;
        };
        self.requests.push(r);
        match r.interface {
            VS_INTERFACE if r.unit == 0 => self.streaming_request(r, out),
            VC_INTERFACE => self.unit_request(r, out),
            _ => self.stall(7),
        }
    }

    fn set_interface(&mut self, interface: u8, alt: u8) -> bool {
        match (interface, &self.cfg.transport) {
            (VC_INTERFACE, _) | (VS_INTERFACE, Transport::Bulk { .. }) => alt == 0,
            (VS_INTERFACE, Transport::Isoch(sizes)) if usize::from(alt) <= sizes.len() => {
                if alt == 0 {
                    self.sending = None;
                }
                self.alt = alt;
                true
            }
            _ => false,
        }
    }

    fn clear_halt(&mut self, ep: u8) {
        if ep == STREAM_EP {
            // What Windows (and Linux) send to stop a bulk stream.
            self.halt_clears += 1;
            self.commit = None;
            self.sending = None;
            self.pending.clear();
            self.bulk_zlp = false;
        }
    }

    fn transfer(&mut self, ep: u8, _stream: u16, _data: &[u8], max: usize, now_ns: u64) -> Pkt {
        if !self.presence.is_present() {
            return Pkt::TransactionError;
        }
        match ep {
            STREAM_EP => match self.cfg.transport {
                Transport::Isoch(_) => self.isoch_in(max, now_ns),
                Transport::Bulk { .. } => {
                    if self.lose() {
                        return Pkt::TransactionError;
                    }
                    self.bulk_in(max, now_ns)
                }
            },
            STATUS_EP => match self.status.pop_front() {
                Some(p) if p.len() > max => Pkt::Babble,
                Some(p) => Pkt::Data(p),
                None => Pkt::Nak,
            },
            _ => Pkt::Stall,
        }
    }

    fn bus_reset(&mut self) {
        self.alt = 0;
        self.commit = None;
        self.sending = None;
    }

    fn clone_box(&self) -> Box<dyn ClassFunction> {
        Box::new(self.clone())
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

/// A camera device built from `cfg`, to plug into a root port.
#[must_use]
pub fn camera(cfg: ModelConfig) -> VirtualDevice {
    let (speed, vendor, product) = (cfg.speed, cfg.vendor, cfg.product);
    VirtualDevice::with_class(speed, vendor, product, Box::new(UvcCamera::new(cfg)))
}
