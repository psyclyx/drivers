//! # halos-usb-audio
//!
//! A pure, `no_std`, allocation-free reimplementation of the Linux USB
//! Audio Class host driver (`sound/usb`: `card.c`, `stream.c`,
//! `format.c`, `clock.c`, and the sizing and synchronisation parts of
//! `endpoint.c` and `pcm.c`) for Audio Device Class 1.0 and 2.0, over
//! `halos-usb`'s [`HostController`](usb::HostController).
//!
//! It finds an audio function's streaming interfaces and every usable
//! altsetting (format, channels, rates, endpoint, sync endpoint), walks
//! the UAC2 clock graph to the source that drives a terminal, sets the
//! sample rate the way Linux does for each release, and turns a stream
//! into isochronous packets whose sizes keep the device fed at the
//! sample rate, adjusted by explicit or implicit feedback.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | Class-specific descriptors (AC header, terminals, units, clock entities, AS general, format types I/II/III, the class isochronous endpoint), class requests and their decoder, sample-rate sets and the UAC2 range block, feedback values. Pure decode over [`ByteSource`](hw::ByteSource), usable alone. |
//! | [`format`] | `struct audioformat` and its decisions: PCM formats of a format tag, Linux's per-device rate fix-ups, data interval, payload size, sync endpoint, `find_format`. |
//! | [`function`] | `snd_usb_create_streams` + `__snd_usb_parse_audio_interface`: an [`AudioFunction`] from a parsed configuration, without touching the device. |
//! | [`clock`] | The UAC2 clock graph and `__uac_clock_find_source` as a resumable, cycle-safe state machine. |
//! | [`packet`] | [`PacketSizer`]: the Q16.16 accumulators of `next_packet_size` / `synced_next_packet_size` and the feedback-format detection of `snd_usb_handle_sync_urb`. |
//! | [`stream`] | The data path: [`Playback`], [`Capture`], [`SyncEndpoint`]. |
//! | [`ctrl`] | [`Config`], [`Timeouts`], [`Retries`], the quirk-selected [`Params`], and the [`Controller`]'s `async` control path. |
//! | [`quirks`] | `quirk_flags_table[]` (all rows) and the `QUIRK_FLAG_*` bits. |
//! | [`error`] | [`Error`]: the shared [`hw::Error`] shape with this crate's vocabulary ([`Wait`], [`Invalid`], [`Unsupported`], [`Fault`]). |
//!
//! ## Who owns what
//!
//! The caller owns everything and lends it by reference; nothing is global
//! and nothing allocates.
//!
//! * The host, the enumerated [`Device`](usb::Device), its parsed
//!   [`Configuration`](usb::config::Configuration) and its current
//!   altsettings (`[u8; 32]`, shared with other class drivers on the
//!   device), and a scratch DMA buffer for control data stages: lent to
//!   each control-path call as a [`Bus`].
//! * The [`Controller`]: the [`AudioFunction`] (formats, clock graph,
//!   streaming interfaces; plain `Copy` data) and the configuration.
//! * Per running stream: a [`Playback`] or [`Capture`] (sizing state and
//!   the in-flight packet FIFO, `Copy`, no buffers) over the caller's
//!   payload memory ([`FrameRing`] / [`SlotRing`], by bus address only),
//!   and for an explicit-feedback stream a [`SyncEndpoint`] owning its
//!   16-byte DMA buffer.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Linux runs the data path from
//! URB completion interrupts under `ep->lock`; here every data-path
//! method takes `&mut self` and returns at once, and the caller decides
//! where it runs (the task that owns the host, an interrupt handler
//! with the host's lock). A playback stream and its sync endpoint are
//! separate values; the caller feeds the one's output to the other
//! ([`SyncEndpoint::complete`] → [`Playback::feedback`]; a capture
//! stream's [`Captured::frames`] → [`Playback::implicit_feedback`]).
//!
//! ## Waiting
//!
//! The data path never waits. Control-path methods are `async fn` whose
//! only `Pending` is [`Sleep::sleep`](hw::Sleep::sleep), inside the
//! host's bounded control transfers and the fixed delays of [`Timeouts`]
//! (`Config::timeouts`, Linux's values in [`Timeouts::LINUX`]). Nothing
//! polls a register, so there is no `hw::Bound`; retry counts are
//! [`Retries`] (`Config::retries`, [`Retries::LINUX`]).
//!
//! ## Interrupts
//!
//! None of its own: the function has no registers. Completions arrive
//! through the host's [`take_completion`](usb::HostController::take_completion)
//! after the caller's [`poll`](usb::HostController::poll), so there is no
//! `IrqHandle`. The data path follows the host's rules: isochronous
//! endpoints never halt (an error is that packet's status), and every
//! endpoint of a stream is drained, as the host's lossless inbox
//! (`Polled::Backpressure`) requires.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::attach`] / [`Controller::new`] (parse the configuration; touches nothing) | `usb_audio_probe()` → `snd_usb_create_streams()`, `snd_usb_parse_audio_interface()` |
//! | handoff | — (the USB core enumerates; nothing for a class driver) | — |
//! | reset | [`Controller::set_interface`] to altsetting 0 | `usb_set_interface(dev, iface, 0)` |
//! | configure | [`Controller::bind`] (UAC2 rates via GET_RANGE, per-altsetting pitch and rate, altsetting 0) | `parse_audio_format_rates_v2v3()`, `snd_usb_init_pitch()`, `snd_usb_init_sample_rate()` |
//! | start | [`Controller::open`] (find the format, altsetting, clock and rate), then [`Playback::fill`] / [`Capture::fill`] / [`SyncEndpoint::fill`] | `snd_usb_hw_params()`, `snd_usb_endpoint_prepare()`, `snd_usb_endpoint_start()` |
//! | stop | [`Controller::close`] (cancel the endpoints, altsetting 0), [`Playback::reset`] | `snd_usb_endpoint_stop()`, `snd_usb_endpoint_close()` |
//! | recover | isochronous errors never halt: [`Retired::status`] / [`Captured::status`] are counted and the stream goes on; a failed rate or clock request is an [`Error`] and [`Controller::open`] may be retried | `snd_complete_urb()` (resubmit), `notify_xrun()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! after usb::enumerate::configure(..) returned `config` (it keeps the raw descriptors):
//!   let mut audio = Controller::attach(&config, &dev, Config::for_device(&dev), 0)?;
//!   let mut bus = Bus { host: &mut host, hal, usb: &usb_cfg, dev: &dev, config: &config, alts: &mut alts, scratch: &mut ctl };
//!   audio.bind(&mut bus).await?;                                       // probe-time rate setup
//!   let opened = audio.open(&mut bus, Request { direction: Playback, format: PcmFormats::S16_LE, rate: 48000, channels: 2 }).await?;
//!   let mut play = Playback::new(&opened, dev.handle, ring, 16, period)?;
//!   let mut sync = opened.format.sync.map(|s| SyncEndpoint::new(s, dev.handle, fb_buf)).transpose()?;
//!
//! data path (wherever the host lives):
//!   app writes frames into the ring (mirroring its first `guard` bytes after the end), then play.commit(n);
//!   play.fill(host, hal)?; if let Some(s) = &mut sync { s.fill(host, hal)?; }
//!   while host.poll(hal) == Polled::Backpressure { take completions below, then poll again }
//!   while let Some(c) = host.take_completion(dev.handle, play.endpoint()) { play.complete(&c); }
//!   while let Some(c) = host.take_completion(dev.handle, fb_ep) { if let Some(f) = sync.complete(hal, &c) { play.feedback(f); } }
//! ```
//!
//! ## Not implemented
//!
//! UAC3 (BADD and full), the mixer (`mixer.c`: feature-unit volume/mute
//! controls; the descriptors parse), MIDI streaming, the vendor quirk
//! tables beyond `quirk_flags_table[]` (`quirks-table.h` fixed
//! interfaces, `implicit.c` device lists, DSD, big-endian and
//! Focusrite/Presonus rate filters, `TX_LENGTH`), `VALIDATE_RATES`,
//! suspend/resume. See the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "usb-audio";

#[cfg(test)]
extern crate std;

pub mod clock;
pub mod ctrl;
pub mod error;
pub mod format;
pub mod function;
pub mod packet;
pub mod quirks;
pub mod stream;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use clock::{ClockError, ClockGraph, Walk, WalkPolicy};
pub use ctrl::{Bus, Config, Controller, Detected, Opened, Params, Retries, Timeouts};
pub use error::{
    DISCONNECTED, Error, ErrorExt, Fault, Invalid, Protocol, Result, Unsupported, Vocab, Wait,
};
pub use format::{AudioFormat, Direction, PcmFormats, Request, SyncInfo, UsbId, find_format};
pub use function::{AudioFunction, DeviceInfo};
pub use packet::{PacketSizer, SizerParams};
pub use quirks::AudioQuirks;
pub use stream::{Capture, Captured, FrameRing, Packet, Playback, Retired, SlotRing, SyncEndpoint};
pub use wire::Uac;
