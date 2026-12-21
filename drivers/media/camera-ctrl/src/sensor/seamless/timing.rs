//! linux: update_mode_info and mcss_get_prsh_length_lines in
//! adaptor-subdrv-ctrl.c. Units match the IMX858 full-line exposure API.

use super::{Applied, Mode, Role};
use crate::{Invalid, Result};

// Sensor re-initialization time, hardware setup and synchronization
// offsets from imx858mipiraw_Sensor.c and mcss_get_prsh_length_lines.
const REINIT_US: u64 = 2750;
const SETUP: u64 = 48;
const OFFSET: u64 = 50;
const MAX: u64 = (1 << 27) - 1;

pub(super) fn pre_shutter(mode: Mode, next: Applied, role: Role) -> Result<u32> {
    let clock = u64::from(mode.clock_hz);
    let line = u64::from(mode.line_clocks);
    // update_mode_info sets the rate from the destination table before
    // set_*_shutter adjusts its frame to fit the requested integrations.
    let lines = u64::from(mode.minimum_frame);
    if line == 0 || line > u64::from(u16::MAX) || lines == 0 {
        return Err(Invalid::Mode.into());
    }
    let rate = (clock / line) * 10 / lines;
    if rate == 0 {
        return Err(Invalid::Mode.into());
    }
    // Preserve the reference rounding order in tenths of a frame/s.
    // Source height and pixel clock are fixed across a supported pair.
    let frame_us = 10 * (1_000_000 / rate);
    let readout_us = 1_000_000 * u64::from(mode.height) * line / clock;
    let budget = frame_us.saturating_sub(readout_us + REINIT_US);
    let available = budget * clock / line / 1_000_000;
    let step = if next.staggered() { 8 } else { 4 };
    align(available, u64::from(next.long_lines()), step, role)
}

fn align(lines: u64, long: u64, step: u64, role: Role) -> Result<u32> {
    let aligned = lines.next_multiple_of(step);
    if aligned <= long.next_multiple_of(step) + SETUP {
        return Ok(0);
    }
    let adjusted = match role {
        Role::Independent => aligned,
        Role::Master => aligned + OFFSET,
        Role::Slave => aligned.saturating_sub(OFFSET),
    };
    if adjusted > MAX {
        return Err(Invalid::Exposure.into());
    }
    Ok(adjusted as u32)
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn pre_shutter_fit_and_guard() {
        let lines = u64::from(kani::any::<u32>());
        let exposure = u64::from(kani::any::<u16>());
        let step = if kani::any() { 4 } else { 8 };
        let role = if kani::any() {
            Role::Independent
        } else if kani::any() {
            Role::Master
        } else {
            Role::Slave
        };
        if let Ok(n) = align(lines, exposure, step, role) {
            let n = u64::from(n);
            assert!(n <= MAX);
            if n > 0 {
                let raw = match role {
                    Role::Independent => n,
                    Role::Master => n - OFFSET,
                    Role::Slave => n + OFFSET,
                };
                assert!(raw > exposure + SETUP);
                assert!(raw >= lines && raw - lines < step);
                assert!(raw.is_multiple_of(step));
            }
        } else {
            assert!(lines + step + OFFSET > MAX);
        }
    }
}
