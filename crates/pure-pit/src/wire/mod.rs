//! Pure data: what goes over the four ports and the arithmetic around it.
//! Usable without the driver (a model, a tool decoding a port trace) and
//! exhaustively checked in `proofs.rs`.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`ctl`] | the control word, the read-back command and the status byte as typed values |
//! | [`clock`] | `PIT_LATCH`, ticks ↔ ns, the clockevent bounds, the `i8253_read` free-running rule |
//! | [`calibrate`] | `pit_calibrate_tsc` / `quick_pit_calibrate` arithmetic over caller-supplied TSC samples |
//! | [`gate`] | the port `0x61` bit manipulations of `tsc.c` |

pub mod calibrate;
pub mod clock;
pub mod ctl;
pub mod gate;

pub use clock::{ClocksourceState, MAX_DELTA, MIN_DELTA, latch_for_hz, ns_to_ticks, ticks_to_ns};
pub use ctl::{Access, Channel, Control, Mode, ReadBackCmd, StatusInfo, latch_command};
