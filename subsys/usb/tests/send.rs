//! The core's main control futures are `Send` when the caller's host and
//! buffers are (cohesion D5.4), and their sizes (recorded in the README).
//! The host here answers everything at once; only the types matter.

#![allow(
    clippy::std_instead_of_core,
    clippy::missing_panics_doc,
    clippy::unused_async_trait_impl
)]

use std::mem::size_of_val;
use std::time::Duration;

use hw::dma::HostDma;
use hw::testing::assert_send;
use hw::{Barrier, BusAddr, Diag, DmaBuffer, NopHal, Segment, Sleep};
use usb::ctrl::Config;
use usb::enumerate;
use usb::host::{
    Completion, DeviceHandle, EndpointInfo, HostController, HubInfo, Polled, PortOp, Topology,
    Transfer, TransferError,
};
use usb::hub::Hub;
use usb::wire::ch9::{SetupPacket, Speed};
use usb::wire::hub::{PortChange, PortStatus};

/// A `Sync` host that does nothing.
struct NopHost;

type R<T> = Result<T, TransferError>;

impl HostController for NopHost {
    fn root_ports(&self) -> u8 {
        4
    }
    fn root_port_is_usb3(&self, _: u8) -> bool {
        false
    }
    fn root_port_status(&self, _: u8) -> Option<(PortStatus, PortChange)> {
        Some((PortStatus(0), PortChange(0)))
    }
    fn root_port_op(&mut self, _: u8, _: PortOp) -> R<()> {
        Ok(())
    }
    async fn enable_device<H: Sleep + Barrier + Diag>(
        &mut self,
        _: &H,
        _: Topology,
        _: Speed,
        _: Duration,
    ) -> R<DeviceHandle> {
        Ok(DeviceHandle(1))
    }
    async fn address_device_bsr<H: Sleep + Barrier + Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> R<()> {
        Ok(())
    }
    async fn address_device<H: Sleep + Barrier + Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> R<u8> {
        Ok(1)
    }
    async fn set_ep0_max_packet<H: Sleep + Barrier + Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: u16,
        _: Duration,
    ) -> R<()> {
        Ok(())
    }
    async fn control<H: Sleep + Barrier + Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: SetupPacket,
        _: Option<Segment>,
        _: Duration,
    ) -> R<u32> {
        Ok(0)
    }
    async fn configure_endpoints<H: Sleep + Barrier + Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: &[EndpointInfo],
        _: Duration,
    ) -> R<()> {
        Ok(())
    }
    async fn update_hub_device<H: Sleep + Barrier + Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: HubInfo,
        _: Duration,
    ) -> R<()> {
        Ok(())
    }
    async fn reset_device<H: Sleep + Barrier + Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> R<()> {
        Ok(())
    }
    async fn disable_device<H: Sleep + Barrier + Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> R<()> {
        Ok(())
    }
    async fn reset_endpoint<H: Sleep + Barrier + Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: u8,
        _: Duration,
    ) -> R<()> {
        Ok(())
    }
    fn submit<B: Barrier>(&mut self, _: &B, _: DeviceHandle, _: Transfer) -> R<()> {
        Ok(())
    }
    fn poll<B: Barrier>(&mut self, _: &B) -> Polled {
        Polled::Idle
    }
    fn take_completion(&mut self, _: DeviceHandle, _: u8) -> Option<Completion> {
        None
    }
    fn take_any_completion(&mut self) -> Option<Completion> {
        None
    }
    async fn cancel<H: Sleep + Barrier + Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: u8,
        _: Duration,
    ) -> R<()> {
        Ok(())
    }
    fn take_port_changes(&mut self) -> u64 {
        0
    }
}

type Dma = HostDma<Vec<u8>>;

#[test]
fn control_futures_are_send() {
    let mut host = NopHost;
    let hal = NopHal::<hw::ArrayMmio<1>, Dma>::new();
    let cfg = Config::LINUX;
    let mut scratch: Dma = HostDma::new(vec![0; 4096], BusAddr(0x1000_0000));
    let mut root = Hub::root(&host);
    let f = enumerate::port_connect(
        &mut root,
        &mut host,
        &hal,
        &cfg,
        &mut scratch,
        1,
        PortStatus(PortStatus::CONNECTION),
        PortChange(PortChange::CONNECTION),
    );
    assert_send(&f);
    println!("port_connect future: {} bytes", size_of_val(&f));
    drop(f);
    let f = root.activate(&mut host, &hal, &cfg, &mut scratch);
    assert_send(&f);
    println!("Hub::activate future: {} bytes", size_of_val(&f));
    drop(f);
    let x = Transfer::new(0x81, Segment::new(scratch.bus_addr(), 8), 1);
    let t = Duration::from_secs(1);
    let f = usb::host::transfer_msg(&mut host, &hal, DeviceHandle(1), x, t, t);
    assert_send(&f);
    println!("transfer_msg future: {} bytes", size_of_val(&f));
}
