//! A host that accepts every transfer and completes nothing: the bench's
//! data-path host and the `Send` checks' control-path host.

#![allow(dead_code, unreachable_pub, clippy::unused_async_trait_impl)]

use core::hint::black_box;
use core::time::Duration;

use hw::Segment;
use usb::host::{
    Completion, DeviceHandle, EndpointInfo, HostController, HubInfo, IsochStart, PortOp, Topology,
    Transfer, TransferError,
};
use usb::wire::ch9::{SetupPacket, Speed};
use usb::wire::hub::{PortChange, PortStatus};

/// A host that accepts every isochronous packet and does nothing else.
pub struct NullHost;

impl HostController for NullHost {
    fn root_ports(&self) -> u8 {
        0
    }
    fn root_port_is_usb3(&self, _: u8) -> bool {
        false
    }
    fn root_port_status(&self, _: u8) -> Option<(PortStatus, PortChange)> {
        None
    }
    fn root_port_op(&mut self, _: u8, _: PortOp) -> Result<(), TransferError> {
        Ok(())
    }
    async fn enable_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: Topology,
        _: Speed,
        _: Duration,
    ) -> Result<DeviceHandle, TransferError> {
        Ok(DeviceHandle(1))
    }
    async fn address_device_bsr<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    async fn address_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> Result<u8, TransferError> {
        Ok(1)
    }
    async fn set_ep0_max_packet<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: u16,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    async fn control<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: SetupPacket,
        _: Option<Segment>,
        _: Duration,
    ) -> Result<u32, TransferError> {
        Ok(0)
    }
    async fn configure_endpoints<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: &[EndpointInfo],
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    async fn update_hub_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: HubInfo,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    async fn reset_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    async fn disable_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    async fn reset_endpoint<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: u8,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    fn submit<H: hw::Barrier>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Transfer,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    fn poll<H: hw::Barrier>(&mut self, _: &H) -> usb::Polled {
        usb::Polled::Idle
    }
    fn take_completion(&mut self, _: DeviceHandle, _: u8) -> Option<Completion> {
        None
    }
    fn take_any_completion(&mut self) -> Option<Completion> {
        None
    }
    async fn cancel<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: u8,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    fn take_port_changes(&mut self) -> u64 {
        0
    }
    #[inline]
    fn submit_isoch<H: hw::Barrier>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        xfer: Transfer,
        _: IsochStart,
    ) -> Result<(), TransferError> {
        black_box(xfer);
        Ok(())
    }
}
