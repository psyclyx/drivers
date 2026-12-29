//! # halos-uvc
//!
//! A pure, `no_std`, allocation-free reimplementation of the Linux USB
//! Video Class driver (`drivers/media/usb/uvc`: `uvc_driver.c`'s
//! descriptor parsing and device table, `uvc_video.c`'s probe/commit
//! negotiation, altsetting selection and payload decoding,
//! `uvc_ctrl.c`'s control table and queries, `uvc_status.c`) for UVC 1.0,
//! 1.1 and 1.5 cameras, over `halos-usb`'s
//! [`HostController`](usb::HostController).
//!
//! It finds a video function's terminals and units and the chain from
//! the camera to the streaming terminal, every format, frame size and
//! interval of each streaming interface, negotiates a stream with the
//! device the way Linux does (with its fix-ups for broken devices),
//! picks the altsetting that carries the bandwidth, and turns
//! isochronous packets or bulk transfers into frames in the caller's
//! buffers. Camera-terminal and processing-unit controls are a data
//! table queried with `GET_INFO`/`GET_CUR`/`GET_MIN`/`GET_MAX`/`GET_RES`/
//! `GET_DEF`/`SET_CUR`; the status endpoint reports control changes and
//! the camera button.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | Class-specific descriptors (VC: header, terminals, units; VS: headers, formats, frames, still image, color matching), class requests and selectors, the probe/commit block in its three sizes, payload headers, status packets, the GUID → V4L2 format table. Pure decode over [`ByteSource`](hw::ByteSource), usable alone. |
//! | [`function`] | The VideoControl side of a function from a parsed configuration: entities with Linux's id rules, the status endpoint, the chain scan (forward, backward, fallback). |
//! | [`streaming`] | A VideoStreaming interface: formats, frames and intervals with `uvc_parse_frame`'s fix-ups, altsettings and their bandwidth, and its negotiation state and lifecycle. |
//! | [`negotiate`] | Pure decisions: nearest frame size and interval, the probe to send, `uvc_fixup_video_ctrl`, the bandwidth estimate, the altsetting choice, transfer sizing. |
//! | [`controls`] | `uvc_ctrls[]` (every row) and the chain's control set; values as raw bytes. |
//! | [`quirks`] | `UVC_QUIRK_*`, `uvc_ids[]` (every row), the control flag fix-ups and blacklist. |
//! | [`ctrl`] | [`Config`], [`Timeouts`], [`Params`], [`Detected`], [`Bus`], and the [`Controller`]'s `async` control path. |
//! | [`video`] | The data path: [`Reassembler`] (pure) and [`Capture`] (transfers). |
//! | [`status`] | The status interrupt endpoint ([`StatusPipe`]). |
//! | [`error`] | [`Error`]: the shared [`hw::Error`] shape with this crate's vocabulary ([`Wait`], [`Invalid`], [`Unsupported`], [`Fault`]). |
//!
//! ## Who owns what
//!
//! The caller owns everything and lends it by reference; nothing is
//! global and nothing allocates.
//!
//! * The host, the enumerated [`Device`](usb::Device), its parsed
//!   [`Configuration`](usb::config::Configuration) (with its raw bytes),
//!   the device's current altsettings (`[u8; 32]`, shared with other class
//!   drivers on the device) and a scratch DMA buffer for control data
//!   stages: lent to each control-path call as a [`Bus`].
//! * The [`Controller`]: the [`VideoFunction`] (entities, chains,
//!   streaming interface numbers), the chain's [`Controls`], the
//!   configuration and what was learned (plain `Copy` data).
//! * One [`Streaming`] per streaming interface: its formats and frames
//!   (`F` frames, a const generic) and its negotiation state. Control
//!   calls that negotiate borrow it next to the `Controller`.
//! * Per running stream: a [`Capture`] owning its transfer buffer `D`
//!   (Linux's URB buffers) and the reassembly state, with `Q` frame
//!   buffers queued by id; the frame memory is the caller's. A
//!   [`StatusPipe`] owning its 16-byte buffer for the status endpoint.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Linux runs the decode from URB
//! completions in interrupt context under the queue's `irqlock` and the
//! copies in a work queue; here every data-path method takes `&mut self`
//! and returns at once, and the caller decides where it runs and where
//! the copies happen (a [`Capture`] slot is reposted only after
//! [`Capture::release`]). The control path (`&mut Controller` plus
//! `&mut Streaming`) and the data path ([`Capture`]) are separate values:
//! a stream keeps running while controls are queried.
//!
//! ## Waiting
//!
//! The data path never waits. Control-path methods are `async fn` whose
//! only `Pending` is [`Sleep::sleep`](hw::Sleep::sleep), inside the
//! host's bounded control transfers ([`Timeouts`]). Nothing polls a
//! register, so there is no `hw::Bound`; Linux has no retry loops here.
//!
//! ## Interrupts
//!
//! None of its own: the function has no registers. Completions arrive
//! through the host's [`take_completion`](usb::HostController::take_completion)
//! after the caller's [`poll`](usb::HostController::poll), so there is no
//! `IrqHandle`. The host's halt rule applies: isochronous packets never
//! halt; a bulk streaming error ends the stream (Linux cancels the queue)
//! and [`Controller::stop`] clears the halt as Linux does; the status
//! endpoint stops on an error, as in Linux.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Config::for_function`], [`Controller::attach`] / [`Controller::new`], [`Controller::streaming`] (parse; touches nothing) | `uvc_probe()`: `usb_match_id()`, `uvc_parse_control()`, `uvc_parse_streaming()`, `uvc_scan_device()` |
//! | handoff | — (the USB core enumerates and configures) | — |
//! | reset | [`Controller::video_init`]'s SET_INTERFACE 0 | `uvc_video_init()`: `usb_set_interface(.., 0)` |
//! | configure | [`Controller::init_controls`], [`Controller::video_init`] ([`State::Configured`]), [`Controller::set_format`], [`Controller::set_frame_interval`] | `uvc_ctrl_init_device()`, `uvc_video_init()`, `uvc_ioctl_s_fmt()`, `uvc_ioctl_s_parm()` |
//! | start | [`Controller::start`] ([`State::Streaming`]), then [`Capture::fill`]; [`StatusPipe::submit`] | `uvc_video_start_streaming()`, `uvc_status_start()` |
//! | stop | [`Controller::stop`] ([`State::Stopped`]), [`StatusPipe::stop`] | `uvc_video_stop_streaming()`, `uvc_status_stop()` |
//! | recover | a lost isochronous packet or an error bit marks the frame damaged and the stream goes on; a bulk error or removal stops the [`Capture`] ([`Completed::stopped`], [`Capture::take_queued`]); [`Controller::start`] may be called again from [`State::Stopped`] | `uvc_video_decode_isoc()`, `uvc_video_complete()` → `uvc_queue_cancel()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! after usb::enumerate::configure(..) returned `config` (keeping the raw descriptors):
//!   let cfg = uvc::Config::for_function(&dev, &config, 0)?;          // None: Linux would not bind
//!   let mut cam = uvc::Controller::attach(&config, &dev, cfg, 0)?;
//!   let mut s: uvc::Streaming = cam.streaming(&config, 0)?;
//!   let mut bus = uvc::Bus { host: &mut host, hal, usb: &usb_cfg, dev: &dev, config: &config, alts: &mut alts, scratch: &mut ctl };
//!   cam.init_controls(&mut bus).await?;                              // GET_INFO per control
//!   cam.video_init(&mut bus, &mut s).await?;                         // default probe
//!   let fmt = cam.set_format(&mut bus, &mut s, FormatRequest { fourcc: FourCc::YUYV, width: 640, height: 480 }).await?;
//!   let started = cam.start(&mut bus, &mut s).await?;                // commit + altsetting
//!   let mut cap = Capture::<_, 4>::new(&started, dev.handle, xfer_dma, ReassemblyParams::for_stream(&started, cfg.quirks(), cfg.nodrop))?;
//!   cap.queue(FrameBuffer { id: 0, len: started.max_frame_size })?;  // ... more
//!
//! data path (wherever the host lives):
//!   cap.fill(host, hal)?;
//!   host.poll(hal);  while let Some(c) = host.take_completion(dev.handle, cap.endpoint()) {
//!       let done = cap.complete(hal, &c)?;
//!       for ev in done.events.as_slice() { match ev {
//!           Event::Copy { buffer, offset, src, len } => copy cap.buffer()[src..src+len] to frame `buffer` at `offset`,
//!           Event::Frame(f) => deliver frame f.buffer (f.bytes, f.error, f.sequence, f.pts), queue it again later,
//!           Event::Requeued { .. } => {}
//!       }}
//!       cap.release(done.slot);
//!   }
//! ```
//!
//! ## Not implemented
//!
//! Video output streams, the iSight decoder, UVC metadata buffers
//! (`uvc_metadata.c`), hardware timestamp recovery (`uvc_video_clock_*`:
//! the PTS and SCR are decoded and the PTS reported), the V4L2 control
//! mappings and menus, still-image capture (the still image frame
//! descriptor is parsed), the privacy GPIO entity, autosuspend and
//! suspend/resume, control value caching and `RESTORE_CTRLS_ON_INIT`.
//! See the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "uvc";

#[cfg(test)]
extern crate std;

pub mod controls;
pub mod ctrl;
pub mod error;
pub mod function;
pub mod negotiate;
pub mod quirks;
pub mod status;
pub mod streaming;
pub mod video;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use controls::{Control, ControlFlags, ControlValue, Controls, Range};
pub use ctrl::{
    Bus, Config, ControlEvent, Controller, Detected, Negotiated, Params, Started, Timeouts,
};
pub use error::{
    DISCONNECTED, Error, ErrorExt, Fault, Invalid, Protocol, Result, Unsupported, Vocab, Wait,
};
pub use function::{Chain, Entity, EntityKind, VideoFunction};
pub use negotiate::{FormatRequest, Transport};
pub use quirks::{DeviceInfo, UsbIds, UvcQuirks};
pub use status::{StatusOutcome, StatusPipe};
pub use streaming::{AltSetting, Format, Frame, State, Streaming};
pub use video::{
    Capture, Completed, Event, Events, FrameBuffer, FrameDone, Reassembler, ReassemblyParams,
};
pub use wire::FourCc;
