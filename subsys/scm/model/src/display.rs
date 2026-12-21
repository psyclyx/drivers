//! Secure display endpoint. Decode the stream list from the device view
//! on every invocation, including retries.
use crate::endpoint::{Endpoint, Service};
use core::time::Duration;
use hw::{BusAddr, Hal, Kind};
use scm::{
    Mode, Reply, Request,
    display::Device,
    memory::{CP_CAMERA_PREVIEW, CP_PIXEL, CP_SEC_DISPLAY},
};
use sim::{Bus, Sim};

/// One decoded SD_CTRL call.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Route {
    /// Device whose secure streams move.
    pub device: Device,
    /// Ordered SIDs or masks.
    pub streams: Vec<u32>,
    /// New VM.
    pub vmid: u8,
}
impl Route {
    /// Decode the exact list and check the DMA argument contract.
    #[must_use]
    pub fn read(bus: &Bus, r: &Request) -> Self {
        assert_eq!(r.command, scm::service::SD_CTRL);
        assert_eq!(r.mode, Mode::Standard);
        assert_eq!(r.arginfo(), 0x84);
        let args = r.words();
        let device = match args[0] {
            21 => Device::Rotator,
            26 => Device::Display,
            id => panic!("unexpected display device {id}"),
        };
        let n = args[2];
        assert!(args[1].is_multiple_of(4));
        assert!((4..=48).contains(&n) && n.is_multiple_of(4));
        let vmid = u8::try_from(args[3]).unwrap();
        assert!(matches!(
            vmid,
            CP_PIXEL | CP_CAMERA_PREVIEW | CP_SEC_DISPLAY
        ));
        if device == Device::Rotator {
            assert_eq!(n, 4);
            assert_ne!(vmid, CP_SEC_DISPLAY);
        }
        let streams = (0..n)
            .step_by(4)
            .map(|i| bus.read_u32_le(BusAddr(args[1] + i)))
            .collect();
        Self {
            device,
            streams,
            vmid,
        }
    }
}

/// Firmware for one device and fixed set of streams.
#[derive(Debug)]
pub struct Monitor {
    /// Calls visible to firmware.
    pub requests: Vec<Route>,
    /// Status returned on the next SD_CTRL.
    pub status: u64,
    /// Current route, including successful requests whose reply was lost.
    pub vmid: u8,
}
impl Default for Monitor {
    fn default() -> Self {
        Self {
            requests: Vec::new(),
            status: 0,
            vmid: CP_PIXEL,
        }
    }
}
impl Monitor {
    /// Bind a transport that expects standard SCM calls.
    #[must_use]
    pub fn endpoint<D: sim::Device>(host: &Sim<D>) -> Endpoint<'_, D, Self> {
        Endpoint::new(host).with_mode(Mode::Standard)
    }
}
impl Service for Monitor {
    fn reply(&mut self, bus: &mut Bus, r: &Request) -> Option<Reply> {
        if r.command != scm::service::SD_CTRL {
            return None;
        }
        let next = Route::read(bus, r);
        if let Some(last) = self.requests.last() {
            assert_eq!(next.device, last.device);
            assert_eq!(next.streams, last.streams);
        }
        let status = core::mem::take(&mut self.status);
        if status == 0 {
            assert!(self.vmid == CP_PIXEL || next.vmid == CP_PIXEL || self.vmid == next.vmid);
            self.vmid = next.vmid;
        }
        self.requests.push(next);
        Some(Reply([status, 0, 0]))
    }
}

/// Secure context-bank provider.
#[derive(Debug, Default)]
pub struct Bank {
    /// Absolute attach requests, in order.
    pub changes: Vec<bool>,
    /// Current context is detached.
    pub detached: bool,
    /// One-shot failure before applying a change.
    pub failure: Option<Kind>,
    /// One-shot delay after the context is changed.
    pub delay: Duration,
}
impl scm::display::Bank for Bank {
    type Error = Kind;
    async fn attach<H: Hal + ?Sized>(&mut self, h: &H, enabled: bool) -> Result<(), Kind> {
        self.changes.push(enabled);
        if let Some(k) = self.failure.take() {
            return Err(k);
        }
        self.detached = !enabled;
        if !self.delay.is_zero() {
            hw::wait::delay(h, core::mem::take(&mut self.delay)).await;
        }
        Ok(())
    }
}
