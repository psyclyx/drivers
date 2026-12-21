//! Build a complete SWRM schedule from link-local channel requests.
//!
//! The owner supplies channel assignments and the clock-specific
//! transport tables. No wiring or port numbers are inferred from a
//! peripheral ID. Bind any device-specific timings to freshly
//! enumerated device numbers on every restart.
//!
//! linux: swrm_get_master_port, swrm_connect_port, swrm_update_bus_clk,
//! swrm_get_port_config, swrm_get_device_frame_shape and
//! swrm_copy_data_port_config.
use crate::{Clock, Error, Invalid, Result, error::CLOCK};
use soundwire::{
    Direction, Frame, Mapping, Number, Path, Port, Protocol, Request, Schedule, Timing,
};

/// One active manager port in a clock-specific table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PortTiming {
    /// One-based manager port.
    pub port: Port,
    /// Port data format.
    pub protocol: Protocol,
    /// Port timing, also used at the peripheral by default.
    pub timing: Timing,
}

/// Explicit transport parameters for one peripheral data port.
/// Useful when several inputs feed one capture port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeviceTiming {
    /// Enumerated logical number for this link.
    pub device: Number,
    /// One-based peripheral port.
    pub port: Port,
    /// Peripheral transport parameters.
    pub timing: Timing,
}

/// Caller-supplied channel assignments and timing for one use case.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Table<'a> {
    /// Manager channel groups indexed by routing key.
    pub mappings: &'a [Mapping],
    /// One entry per used manager port.
    pub ports: &'a [PortTiming],
    /// At most one override per used peripheral port.
    pub devices: &'a [DeviceTiming],
}

/// Link demand and chosen frame shape. Select the matching table
/// before generating the schedule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout<'a> {
    requests: &'a [Request],
    clock_hz: u32,
    frame: Frame,
}

const MAPPING: Error = Error::Invalid(Invalid::Mapping);
const MAX_PORTS: u8 = 8;

pub(crate) fn aggregate(requests: &[Request]) -> Result<u32> {
    requests
        .iter()
        .try_fold(0u32, |rate, r| rate.checked_add(r.rate).ok_or(CLOCK))
}

impl Clock {
    /// Sum all rate requests, including every group on a shared port.
    /// An active link without rate requests keeps the full input clock
    /// and still requires a wide frame.
    pub fn layout(self, requests: &[Request]) -> Result<Layout<'_>> {
        if requests.len() > usize::from(MAX_PORTS) * 8 {
            return Err(Error::Invalid(Invalid::Slots));
        }
        let rate = aggregate(requests)?;
        Ok(Layout {
            requests,
            clock_hz: self.bus_hz(rate)?,
            frame: self.frame_for(rate, !requests.is_empty())?,
        })
    }
}

impl Table<'_> {
    fn path(self, request: Request) -> Result<Path> {
        let entry = request.resolve(self.mappings).map_err(|_| MAPPING)?;
        if entry.port.get() > MAX_PORTS {
            return Err(Error::Invalid(Invalid::Port));
        }
        let mut managers = self.ports.iter().filter(|p| p.port == entry.port);
        let params = managers.next().ok_or(MAPPING)?;
        if managers.next().is_some() {
            return Err(MAPPING);
        }
        let mut overrides = self
            .devices
            .iter()
            .filter(|d| d.device == request.device && d.port == request.port);
        let device = overrides.next().map_or(params.timing, |d| d.timing);
        if overrides.next().is_some() {
            return Err(MAPPING);
        }
        request
            .connect(entry, params.protocol, params.timing, device)
            .map_err(|_| MAPPING)
    }
}

impl Layout<'_> {
    /// Clock to use when selecting the active transport table.
    pub const fn clock_hz(self) -> u32 {
        self.clock_hz
    }
    /// Linux frame shape, including narrow low-power frames.
    pub const fn frame(self) -> Frame {
        self.frame
    }

    /// Create one path per request in caller-owned scratch. For
    /// capture, set each manager offset to the earliest offset of all
    /// peripherals feeding that port. Playback keeps the table value.
    /// No controller access. Scratch is unspecified after failure.
    ///
    /// [`crate::Controller::configure`] also checks the live hardware
    /// capabilities, attachments and restrictions on unbanked fields.
    pub fn schedule<'a>(self, table: Table<'_>, scratch: &'a mut [Path]) -> Result<Schedule<'a>> {
        let paths = scratch
            .get_mut(..self.requests.len())
            .ok_or(Error::Invalid(Invalid::Slots))?;
        let mut first = [u8::MAX; MAX_PORTS as usize];
        for (out, &request) in paths.iter_mut().zip(self.requests) {
            let p = table.path(request)?;
            if p.direction == Direction::Capture {
                let offset = &mut first[usize::from(p.manager.port.get() - 1)];
                *offset = (*offset).min(p.peripheral.timing.offset);
            }
            *out = p;
        }
        for p in &mut *paths {
            if p.direction == Direction::Capture {
                p.manager.timing.offset = first[usize::from(p.manager.port.get() - 1)];
            }
        }
        Schedule::new(self.clock_hz, self.frame, paths).map_err(|_| MAPPING)
    }
}
