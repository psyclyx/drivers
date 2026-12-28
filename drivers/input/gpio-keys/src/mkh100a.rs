//! Magnetic cover sensor MKH100A. linux: oplus magcvr_mkh100a.c and
//! magnetic_cover_core.c.
//!
//! The part is a digital Hall switch without registers or a bus. Its
//! only signal is one level, low while a magnetic cover is attached.
//! It is therefore a [Button] and not a controller of its own.
use crate::{Action, Button, Source, Wake};
use core::time::Duration;
use gpio::Line;
use hw::time::ms;

/// Wait after turning the pin into an input, before the first sample.
// linux: magcvr_setup_eint, msleep(10) after gpio_direction_input.
pub const SETTLE: Duration = ms(10);
/// Wait between an interrupt and the sample.
// linux: magnetic_cover_get_data, GET_DATA_TIMN.
pub const DEBOUNCE: Duration = ms(50);

impl<P: Copy> Button<P> {
    /// A cover sensor on `pin`, reported as a switch that is on while the
    /// cover is attached. Both edges interrupt, also in suspend. The
    /// interrupt belongs to this sensor alone and can be masked.
    ///
    /// The caller powers the sensor, configures the pin as an input and
    /// waits [SETTLE] before [`Controller::start`](crate::Controller::start).
    /// The vendor driver has no input code for the position, so choose one.
    // linux: mkh100a_get_data, SET_NEAR on a low level.
    #[must_use]
    pub const fn mkh100a(pin: P, code: u16) -> Self {
        Self {
            source: Source::Gpio(Line {
                pin,
                active_low: true,
            }),
            code,
            action: Action::Switch,
            debounce: DEBOUNCE,
            wake: Wake::Any,
            can_disable: true,
        }
    }
}
