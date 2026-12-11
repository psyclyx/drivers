//! The main control futures are `Send` when the caller's types are
//! (`NopHal`, `HostDma` and a host that does nothing), and their sizes
//! (recorded in the README).

#![allow(clippy::unused_async_trait_impl)]

mod common;

use core::time::Duration;

use bt_hci::{Control, Data, Inbound, Link, Opcode, Packet, Transport};
use btusb::BtUsb;
use btusb::transport::{CMD_BUFFER, RX_BUFFER};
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
    let w = bring_up(model(
        bt_hci_model::ModelConfig::dual_mode(),
        btusb_model::UsbOptions::default(),
    ));
    let hal = NopHal::<ArrayMmio<1>, HostDma<Vec<u8>>>::new();
    let cfg = btusb::Config::LINUX;
    let mut host = NullHost;
    let mut scratch = HostDma::new(vec![0u8; 64], hw::BusAddr(0x1000));
    let id = btusb::identify(&mut host, &hal, &cfg, &w.dev, &w.config, &mut scratch);
    assert_send(&id);
    let id_size = core::mem::size_of_val(&id);
    drop(id);
    let rx = HostDma::new(vec![0u8; RX_BUFFER], hw::BusAddr(0x1000));
    let cmd = HostDma::new(vec![0u8; CMD_BUFFER], hw::BusAddr(0x1000));
    let mut x = BtUsb::new(NullHost, w.dev, w.layout, w.binding, rx, cmd, cfg).unwrap();
    let open = x.open(&hal);
    assert_send(&open);
    let open_size = core::mem::size_of_val(&open);
    drop(open);
    let send = x.send_command(&hal, &[0x03, 0x0c, 0x00]);
    assert_send(&send);
    let send_size = core::mem::size_of_val(&send);
    drop(send);
    let mut ctl = Control::new(bt_hci::Config::LINUX);
    let mut data: Data<8> = Data::new();
    let mut link = Link::new(&mut x, &mut data, |_: Packet<'_>, _: Inbound<'_>| {});
    let up = ctl.up(&hal, &mut link);
    assert_send(&up);
    let up_size = core::mem::size_of_val(&up);
    drop(up);
    let run = ctl.run(&hal, &mut link, Opcode::RESET, &[]);
    assert_send(&run);
    let run_size = core::mem::size_of_val(&run);
    drop(run);
    std::println!(
        "identify {id_size} open {open_size} send_command {send_size} hci up {up_size} hci run {run_size}"
    );
}
