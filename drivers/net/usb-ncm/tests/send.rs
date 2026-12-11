//! The main control futures are `Send` when the caller's types are
//! (`NopHal`, `HostDma` and a host that does nothing), and their sizes
//! (recorded in the README).

#![allow(clippy::unused_async_trait_impl)]

mod common;

use core::time::Duration;

use common::*;
use hw::dma::HostDma;
use hw::testing::assert_send;
use hw::{ArrayMmio, NopHal, Segment};
use usb::host::{
    Completion, DeviceHandle, EndpointInfo, HostController, HubInfo, PortOp, Topology, Transfer,
    TransferError,
};
use usb::wire::ch9::{SetupPacket, Speed};
use usb::wire::hub::{PortChange, PortStatus};
use usb_model::ncm::NcmModelConfig;
use usb_ncm::{Binding, Ncm};

/// A host controller that accepts everything and completes nothing.
struct NullHost;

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
}

#[test]
fn control_futures_are_send() {
    let mut n = net_with(NcmModelConfig::default(), Speed::High, |_| {});
    let hal = NopHal::<ArrayMmio<1>, HostDma<Vec<u8>>>::new();
    let mut host = NullHost;
    let mut scratch = HostDma::new(vec![0u8; 256], hw::BusAddr(0));
    let binding = Binding::detect(&n.cfg, &n.config).unwrap();
    let mut dev = n.dev;
    let mut alts = [0u8; 32];
    let bind = Ncm::bind(
        &mut host,
        &hal,
        &n.cfg,
        &mut dev,
        &n.config,
        &binding,
        &mut alts,
        &mut scratch,
    );
    assert_send(&bind);
    let bind_size = core::mem::size_of_val(&bind);
    drop(bind);
    let mtu = n
        .ncm
        .change_mtu(&mut host, &hal, &n.cfg, &n.dev, &mut scratch, 1400);
    assert_send(&mtu);
    let mtu_size = core::mem::size_of_val(&mtu);
    drop(mtu);
    let recover = n.ncm.recover(
        &mut host,
        &hal,
        &n.cfg,
        &n.dev,
        0x81,
        usb_ncm::After::Throttle,
    );
    assert_send(&recover);
    let recover_size = core::mem::size_of_val(&recover);
    drop(recover);
    let config = n.config.clone();
    let unbind = n
        .ncm
        .unbind(&mut host, &hal, &n.cfg, &n.dev, &config, &mut n.alts);
    assert_send(&unbind);
    let unbind_size = core::mem::size_of_val(&unbind);
    drop(unbind);
    std::println!(
        "bind {bind_size} change_mtu {mtu_size} recover {recover_size} unbind {unbind_size}"
    );
}
