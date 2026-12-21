//! The control futures are `Send` when the caller's types are: built over
//! `PresetMmio` (attach checks GSNPSID), `ZeroMmio`, `HostDma` and
//! `NopHal`, never polled. Also prints their sizes for the README.

#![allow(clippy::std_instead_of_core, clippy::missing_panics_doc)]

use dwc3::ctrl::{Config, Controller, Role};
use dwc3::ep::Endpoint;
use dwc3::event::EventBuffer;
use dwc3::gadget::{Gadget, Reply};
use dwc3::quirks::{DrMode, Properties, Quirks};
use dwc3::regs::{GHWPARAMS0, GHWPARAMS3, GSNPSID};
use dwc3::wire::event::{DevEvent, DevEvt, Event};
use hw::dma::HostDma;
use hw::testing::{PresetMmio, ZeroMmio, assert_send};
use hw::{BusAddr, NopHal};
use usb::wire::ch9::EndpointDescriptor;

const IDS: &[(usize, u32)] = &[
    (0xc120, 0x5533_330a),
    (0xc140, 0x4000_4002),
    (0xc14c, 0x0021_0005),
];

#[test]
fn control_futures_are_send() {
    assert_eq!(
        (GSNPSID.offset, GHWPARAMS0.offset, GHWPARAMS3.offset),
        (IDS[0].0, IDS[1].0, IDS[2].0)
    );
    let hal = NopHal::new();
    let cfg = Config::new(
        Properties::LINUX
            .dr_mode(DrMode::Otg)
            .with(Quirks::USB_ROLE_SWITCH),
    );
    let mut ctrl = Controller::new(PresetMmio(IDS), cfg).expect("attach");
    let mut ev = EventBuffer::new(ZeroMmio, HostDma::new([0u8; 4096], BusAddr(0x1000)), 1).unwrap();
    let mut g = Gadget::new(
        ZeroMmio,
        HostDma::new([0u8; 2048], BusAddr(0x8000)),
        ctrl.gadget_info(),
    )
    .unwrap();
    let desc = EndpointDescriptor {
        address: 0x81,
        attributes: 2,
        max_packet_size: 512,
        interval: 0,
    };
    let mut ep: Endpoint<_, 16> =
        Endpoint::new(HostDma::new([0u8; 4096], BusAddr(0x10000)), desc, 1).unwrap();
    let mut done = |_| {};
    let mut deliver = |_| {};
    let sizes = [
        ("Controller::init", {
            let f = ctrl.init(&hal, &mut ev);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Controller::start", {
            let f = ctrl.start(&hal, &mut ev);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Controller::set_role", {
            let f = ctrl.set_role(&hal, Role::Host, &mut ev);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::connect", {
            let f = g.connect(&hal, &mut ev);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::disconnect", {
            let f = g.disconnect(&hal, &mut ev, &mut deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::handle", {
            let e = Event::Device(DevEvt {
                kind: DevEvent::Reset,
                info: 0,
            });
            let f = g.handle(&hal, e);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::reply", {
            let f = g.reply(&hal, Reply::Status);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::enable", {
            let f = g.enable(&hal, &mut ep);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::disable", {
            let f = g.disable(&hal, &mut ep, &mut done);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::clear_halt", {
            let f = g.clear_halt(&hal, &mut ep, true);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::dequeue", {
            let f = g.dequeue(&hal, &mut ep, 1);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::start_isoc", {
            let f = g.start_isoc(&hal, &mut ep, &mut done);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::resume_stops", {
            let f = g.resume_stops(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::flush", {
            let f = g.flush(&hal, &mut ep, &mut done);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::end_transfer", {
            let f = g.end_transfer(&hal, &mut ep);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::restart_stream", {
            let f = g.restart_stream(&hal, &mut ep);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Controller::suspend_host", {
            let f = ctrl.suspend_host(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::suspend", {
            let f = g.suspend(&hal, &mut ev, &mut deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::resume", {
            let f = g.resume(&hal, &mut ev);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::remote_wakeup", {
            let f = g.remote_wakeup(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::function_wakeup", {
            let f = g.function_wakeup(&hal, 2);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::flush_function_wakes", {
            let f = g.flush_function_wakes(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::enable_offload", {
            let f = g.enable_offload(
                &hal,
                dwc3::Offload {
                    number: 2,
                    max_packet: 512,
                    max_burst: 1,
                    streams: false,
                    interrupt: 0,
                },
            );
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::start_offload", {
            let f = g.start_offload(&hal, 2, 0x1000, false);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::finish_offload_start", {
            let f = g.finish_offload_start(&hal, 3);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Gadget::disable_offload", {
            let f = g.disable_offload(&hal, 2);
            assert_send(&f);
            size_of_val(&f)
        }),
    ];
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 8192, "{name} future is {size} bytes");
    }
    eprintln!(
        "Controller: {} bytes, Gadget: {} bytes, Endpoint<_, 16>: {} bytes",
        size_of_val(&ctrl),
        size_of_val(&g),
        size_of_val(&ep)
    );
}
