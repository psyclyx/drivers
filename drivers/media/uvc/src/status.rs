//! The status interrupt endpoint (`uvc_status.c`): one 16-byte interrupt
//! transfer kept posted while the device is in use (`uvc_status_start`,
//! `uvc_status_stop`), each completion decoded (`uvc_status_complete`)
//! and the transfer resubmitted. Control changes map to the chain's
//! controls with [`Controller::control_event`](crate::Controller::control_event).

use core::time::Duration;

use hw::{Barrier, DmaBuffer, Fence, Hal, Segment};
use usb::host::{Completion, DeviceHandle, HostController, Transfer, TransferError};

use crate::error::{self, Invalid, Result, Wait};
use crate::function::StatusEndpoint as Endpoint;
use crate::wire::status::{self, Status};

/// What one status completion produced.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StatusOutcome {
    /// The packet, when the transfer carried one.
    pub status: Option<Status>,
    /// The endpoint stopped (Linux does not resubmit after an error:
    /// cancelled, gone, `-EPROTO`, or any other status), or the resubmit
    /// failed.
    pub stopped: Option<TransferError>,
}

/// The status endpoint's data path over a buffer of at least
/// [`status::SIZE`] bytes.
#[derive(Debug)]
pub struct StatusPipe<D> {
    dev: DeviceHandle,
    endpoint: u8,
    buf: D,
    token: u32,
    in_flight: bool,
}

impl<D: DmaBuffer> StatusPipe<D> {
    /// The status endpoint `ep` of device `dev` over `buf`.
    pub fn new(ep: &Endpoint, dev: DeviceHandle, buf: D) -> Result<Self, Invalid> {
        if buf.len() < status::SIZE {
            return Err(Invalid::BufferTooSmall {
                need: status::SIZE,
                have: buf.len(),
            });
        }
        Ok(Self {
            dev,
            endpoint: ep.desc.address,
            buf,
            token: 0,
            in_flight: false,
        })
    }

    /// The endpoint.
    #[must_use]
    pub const fn endpoint(&self) -> u8 {
        self.endpoint
    }
    /// A transfer is posted.
    #[must_use]
    pub const fn in_flight(&self) -> bool {
        self.in_flight
    }
    /// Give the buffer back.
    pub fn into_buffer(self) -> D {
        self.buf
    }

    /// Post the interrupt transfer (`uvc_status_start`); nothing when one
    /// is already posted.
    pub fn submit<HC: HostController, B: Barrier>(
        &mut self,
        host: &mut HC,
        hal: &B,
    ) -> Result<(), TransferError> {
        if self.in_flight {
            return Ok(());
        }
        self.buf.sync_for_device(0, status::SIZE);
        self.token = self.token.wrapping_add(1);
        let xfer = Transfer::new(
            self.endpoint,
            Segment::new(self.buf.bus_addr(), status::SIZE as u32),
            self.token,
        );
        host.submit(hal, self.dev, xfer)?;
        self.in_flight = true;
        Ok(())
    }

    /// A completion (`uvc_status_complete`): `None` when it is not this
    /// endpoint's. A successful transfer is synced and fenced, decoded,
    /// and the transfer resubmitted; an error stops the endpoint.
    pub fn complete<HC: HostController, B: Barrier>(
        &mut self,
        host: &mut HC,
        hal: &B,
        c: &Completion,
    ) -> Option<StatusOutcome> {
        if c.device != self.dev || c.endpoint != self.endpoint || c.token != self.token {
            return None;
        }
        self.in_flight = false;
        if let Err(e) = c.status {
            return Some(StatusOutcome {
                status: None,
                stopped: Some(e),
            });
        }
        let n = (c.transferred as usize).min(status::SIZE);
        let mut b = [0u8; status::SIZE];
        if n > 0 {
            self.buf.sync_for_cpu(0, n);
            hal.fence(Fence::DmaRead);
            self.buf.read_bytes(0, &mut b[..n]);
        }
        let status = status::decode(&b, n);
        let stopped = self.submit(host, hal).err();
        Some(StatusOutcome { status, stopped })
    }

    /// `uvc_status_stop`: cancel the posted transfer.
    pub async fn stop<HC: HostController, H: Hal>(
        &mut self,
        host: &mut HC,
        hal: &H,
        timeout: Duration,
    ) -> Result<()> {
        host.cancel(hal, self.dev, self.endpoint, timeout)
            .await
            .map_err(|e| error::transfer(Wait::Cancel, e))?;
        self.in_flight = false;
        Ok(())
    }
}
