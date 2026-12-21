//! Main state transitions are Send with real AoC port types.
mod common;
use aoc_audio::{
    Capture, Path, Playback, Service,
    detector::{Detector, Engine},
    event::Component,
    processing::{Span, Transfer, Window},
    voice::{Call, Leg, Session},
};
use google_aoc::{Config, Controller, Kind};
use google_aoc_model::{Layout, duplex};
use hw::{NopHal, dma::HostDma, testing::ZeroMmio};
#[test]
fn futures() {
    let h = NopHal;
    let mut bytes = [0; 4096];
    Layout::new(&[
        duplex(Service::Output.name(), Kind::Queue, 72, 2),
        duplex(Service::Input.name(), Kind::Queue, 72, 2),
    ])
    .publish(&mut bytes[256..]);
    let mut aoc =
        Controller::new(ZeroMmio, HostDma::new(bytes, sim::DMA_BASE), Config::LINUX).unwrap();
    aoc.handoff(&h, 256).unwrap();
    let mb = gs_mailbox::Mailbox::new(ZeroMmio, gs_mailbox::Config::AOC).unwrap();
    let mut workspace = [0; 512];
    let mut output = common::link(Service::Output);
    let mut queue = aoc.open(0, &mb, 0, &h).unwrap();
    let mut c = output.bind(&mut queue, &mut workspace).unwrap();
    {
        let f = c.set_decoder_channel(&h, aoc_audio::mixer::DecoderChannel::Right, 100);
        hw::testing::assert_send(&f);
        println!("set_decoder_channel {}", size_of_val(&f));
    }
    {
        let f = c.gate(&h, aoc_audio::mixer::Gate::SpeakerAec, true);
        hw::testing::assert_send(&f);
        println!("gate {}", size_of_val(&f));
    }
    {
        let f = c.usb_v1(
            &h,
            aoc_audio::external::Usb {
                bus: 1,
                device: 2,
                tx: None,
                rx: None,
            },
        );
        hw::testing::assert_send(&f);
        println!("usb_v1 {}", size_of_val(&f));
    }

    {
        let f = c.wait_reply(&h);
        hw::testing::assert_send(&f);
        println!("wait_reply {}", size_of_val(&f));
    }
    let mut pb = Playback::new(common::PCM).unwrap();
    let mut call = Session::new(Call::Voip);
    {
        let f = pb.prepare(&mut c, &h);
        hw::testing::assert_send(&f);
        println!("prepare {}", size_of_val(&f));
    }
    {
        let f = pb.start(&mut c, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = pb.counters(&mut c, &h);
        hw::testing::assert_send(&f);
        println!("counters {}", size_of_val(&f));
    }
    {
        let f = pb.pause(&mut c, &h);
        hw::testing::assert_send(&f);
        println!("pause {}", size_of_val(&f));
    }
    {
        let f = pb.close(&mut c, &h);
        hw::testing::assert_send(&f);
        println!("close {}", size_of_val(&f));
    }
    {
        let f = call.acquire(&mut c, &h, Leg::Uplink);
        hw::testing::assert_send(&f);
        println!("call {}", size_of_val(&f));
    }
    let source = Component {
        block: 15,
        component: 8,
    };
    {
        let f = c.levels(&h, source);
        hw::testing::assert_send(&f);
        println!("levels {}", size_of_val(&f));
    }
    {
        let mut memory = Window::new(HostDma::new([0; 128], hw::BusAddr(0x1000)));
        let f = memory.transfer(
            &mut c,
            &h,
            source,
            Transfer::Get(Span {
                offset: 0,
                start: 0,
                bytes: 128,
            }),
        );
        hw::testing::assert_send(&f);
        println!("parameters {}", size_of_val(&f));
    }
    let mut input = common::link(Service::Input);
    let mut queue = aoc.open(1, &mb, 1, &h).unwrap();
    let mut sink = |_: &[u8]| {};
    let mut c = input.listen(&mut queue, &mut workspace, &mut sink).unwrap();
    {
        let f = c.set_source_gain(&h, aoc_audio::mixer::SourceGain::ChrePdm, -30);
        hw::testing::assert_send(&f);
        println!("source_gain {}", size_of_val(&f));
    }

    let mut detector = Detector::resident(Engine::Hotword);
    {
        let f = detector.start(&mut c, &h);
        hw::testing::assert_send(&f);
        println!("detect {}", size_of_val(&f));
    }
    {
        let f = detector.close(&mut c, &h);
        hw::testing::assert_send(&f);
        println!("close detector {}", size_of_val(&f));
    }
    let mut cap = Capture::new(common::MIC).unwrap();
    {
        let f = cap.prepare(&mut c, &h);
        hw::testing::assert_send(&f);
        println!("capture {}", size_of_val(&f));
    }
    {
        let f = cap.start(&mut c, &h, Path::Normal);
        hw::testing::assert_send(&f);
        println!("enable {}", size_of_val(&f));
    }
    {
        let f = cap.close(&mut c, &h);
        hw::testing::assert_send(&f);
        println!("release {}", size_of_val(&f));
    }
}
