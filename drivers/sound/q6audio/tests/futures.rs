//! Send contract and async state sizes on a thread-safe packet endpoint.
mod common;
use common::{Memory, config, endpoint, fmt, id, iface, open};
use hw::{NopHal, dma::HostDma};
use q6::{
    Direction, adm,
    asm::{self, Start},
    avcs::Query,
};
use q6audio::{Clocks, FrontEnd, Processor, SharedFormat, SharedStream, Stream};
use sim::DMA_BASE;
#[test]
fn send() {
    let h = NopHal;
    let mut queue = ipc_model::Queue::new(2, 2048);
    let mut mem = Memory::default();
    let mut c = mem.attach(config());
    let mut client = c.bind(&mut queue);
    {
        let enc = common::bt_encoder();
        let p = q6::afe::offload::Program::encoder(
            common::bt_link(Direction::Playback, config().layout),
            iface().media,
            &enc,
            false,
        )
        .unwrap();
        let mut bt = q6audio::bluetooth::Bluetooth::new(&p);
        {
            let f = bt.start(&h, &mut client);
            hw::testing::assert_send(&f);
            println!("bt start {}", size_of_val(&f));
        }
        {
            let f = bt.channel_mode(&h, &mut client, 0);
            hw::testing::assert_send(&f);
            println!("bt mode {}", size_of_val(&f));
        }
        {
            let f = bt.close(&h, &mut client);
            hw::testing::assert_send(&f);
            println!("bt close {}", size_of_val(&f));
        }
    }
    let buf = |n| HostDma::new([0; 4096], DMA_BASE.offset(n));
    let mut stream = Stream::<_, 4>::new(buf(0), id(), Direction::Playback, 512).unwrap();
    let mut shared = SharedStream::new(id(), Direction::Capture, buf(4096), buf(8192)).unwrap();
    let cfg = SharedFormat {
        topology: asm::ASM_STREAM_POSTPROCOPO_ID_NONE,
        performance: asm::Performance::LowLatency,
        format: fmt(),
        bytes: 4096,
        watermarks: &[],
    };
    {
        let profile = q6::afe::slimbus::Profile {
            page: None,
            fields: &[],
            slave: q6::afe::slimbus::Slave {
                enumeration: [0; 6],
                tx: 0,
                rx: 1,
            },
        };
        let f = client.slim_codec(&h, profile, 512);
        hw::testing::assert_send(&f);
        println!("slim_codec {}", size_of_val(&f));
    }
    {
        let pcm = q6::afe::Pcm {
            aux: false,
            internal: true,
            frame: 2,
            quantization: 2,
            drive: true,
            slots: [1, 0, 0, 0],
        };
        let profile =
            q6audio::auxiliary::Plan::new(8_000, pcm, q6audio::auxiliary::Source::Internal)
                .unwrap();
        let mut paired = q6audio::auxiliary::Controller::new(q6::afe::Aux::Secondary);
        let mut votes = q6audio::serial::BitClocks::new(q6::afe::Clock::internal(0x102, 768_000));
        {
            let f = votes.set(&h, &mut client, true);
            hw::testing::assert_send(&f);
            println!("bit clocks {}", size_of_val(&f));
        }
        {
            let f = paired.start(&h, &mut client, Direction::Playback, profile);
            hw::testing::assert_send(&f);
            println!("aux pcm start {}", size_of_val(&f));
        }
        {
            let f = paired.stop(&h, &mut client, Direction::Playback);
            hw::testing::assert_send(&f);
            println!("aux pcm stop {}", size_of_val(&f));
        }
    }
    {
        let mut gapless = q6audio::Gapless::<_, 4>::new(buf(65_536), 2, 512).unwrap();
        let t = asm::gapless::Track {
            decoder: asm::gapless::Decoder::Mp3(48_000),
            topology: 0,
            bits: 24,
            low_latency: false,
            initial: 128,
            trailing: 32,
        };
        {
            let f = gapless.open(&h, &mut client, t);
            hw::testing::assert_send(&f);
            println!("gapless open {}", size_of_val(&f));
        }
        {
            let f = gapless.next(&h, &mut client, t);
            hw::testing::assert_send(&f);
            println!("gapless next {}", size_of_val(&f));
        }
        {
            let f = gapless.cancel_next(&h, &mut client);
            hw::testing::assert_send(&f);
            println!("gapless cancel_next {}", size_of_val(&f));
        }
        {
            let f = gapless.run(&h, &mut client, Start::Immediate);
            hw::testing::assert_send(&f);
            println!("gapless run {}", size_of_val(&f));
        }
        {
            let f = gapless.pause(&h, &mut client);
            hw::testing::assert_send(&f);
            println!("gapless pause {}", size_of_val(&f));
        }
        {
            let f = gapless.promote(&h, &mut client, None);
            hw::testing::assert_send(&f);
            println!("gapless promote {}", size_of_val(&f));
        }
        {
            let f = gapless.retire(&h, &mut client);
            hw::testing::assert_send(&f);
            println!("gapless retire {}", size_of_val(&f));
        }
        {
            let f = gapless.drain(&h, &mut client);
            hw::testing::assert_send(&f);
            println!("gapless drain {}", size_of_val(&f));
        }
        {
            let f = gapless.close(&h, &mut client);
            hw::testing::assert_send(&f);
            println!("gapless close {}", size_of_val(&f));
        }
    }
    let mut fe = FrontEnd::new(endpoint());
    {
        let disp = q6::afe::Display::new(iface().media, 0, 1).unwrap();
        let port = q6::afe::Port::new(0x5001).unwrap();
        let mut events = q6audio::Events::new(port, q6::afe::EventKind::Spdif).unwrap();
        let mut sp = q6audio::Spdif::new(port).unwrap();
        let input = q6::afe::spdif::Mode::Input(q6::afe::spdif::Input::Optical);
        let status = q6::afe::spdif::Status::linux([0; 24]);
        {
            let f = fe.display(&h, &mut client, disp, false);
            hw::testing::assert_send(&f);
            println!("display {}", size_of_val(&f));
        }
        {
            let f = fe.timing(&h, &mut client);
            hw::testing::assert_send(&f);
            println!("timing {}", size_of_val(&f));
        }
        {
            let f = fe.adjust(&h, &mut client, "PLL", None);
            hw::testing::assert_send(&f);
            println!("adjust {}", size_of_val(&f));
        }
        {
            let f = events.register(&h, &mut client);
            hw::testing::assert_send(&f);
            println!("subscribe {}", size_of_val(&f));
        }
        {
            let f = events.unregister(&h, &mut client);
            hw::testing::assert_send(&f);
            println!("unsubscribe {}", size_of_val(&f));
        }
        {
            let f = sp.start(&h, &mut client, iface().media, input);
            hw::testing::assert_send(&f);
            println!("spdif start {}", size_of_val(&f));
        }
        {
            let f = sp.update(&h, &mut client, &status);
            hw::testing::assert_send(&f);
            println!("spdif update {}", size_of_val(&f));
        }
        {
            let f = sp.stop(&h, &mut client);
            hw::testing::assert_send(&f);
            println!("spdif stop {}", size_of_val(&f));
        }
    }
    {
        let plan = q6audio::serial::Tdm {
            frame: serial_audio::Frame::new(serial_audio::Timing::DSP_A, 48_000, 8, 32).unwrap(),
            provider: true,
            drive: true,
            lsb: false,
        }
        .plan(24, &[3, 2])
        .unwrap();
        let future = fe.serial(&h, &mut client, &plan);
        hw::testing::assert_send(&future);
        println!("serial {}", size_of_val(&future));
    }
    let mut periods = [q6audio::proxy::Period::EMPTY; 4];
    let proxy = q6::afe::ProxyDai::Capture.linux(16_000, 2, 320).unwrap();
    let mut real_time = q6audio::proxy::Stream::new(buf(12_288), proxy, &mut periods).unwrap();
    {
        let f = real_time.open(&h, &mut client);
        hw::testing::assert_send(&f);
        println!("proxy open {}", size_of_val(&f));
    }
    {
        let f = real_time.close(&h, &mut client);
        hw::testing::assert_send(&f);
        println!("proxy close {}", size_of_val(&f));
    }
    {
        let f = fe.tone(&h, &mut client, None);
        hw::testing::assert_send(&f);
        println!("tone {}", size_of_val(&f));
    }
    let source = FrontEnd::new(q6::afe::CodecDma::Transmit(0).port().unwrap());
    let mut loopback = q6audio::Loopback::pcm(id(), 0, 16, true).unwrap();
    let sidetone = q6audio::Sidetone {
        enabled: true,
        gain: 0,
        filter: None,
    };
    {
        let f = source.sidetone(&h, &mut client, &fe, sidetone);
        hw::testing::assert_send(&f);
        println!("sidetone {}", size_of_val(&f));
    }
    {
        let f = loopback.open(&h, &mut client);
        hw::testing::assert_send(&f);
        println!("loopback open {}", size_of_val(&f));
    }
    {
        let f = loopback.run(&h, &mut client, Start::Immediate);
        hw::testing::assert_send(&f);
        println!("loopback run {}", size_of_val(&f));
    }
    {
        let f = loopback.route(&h, &mut client, Direction::Capture, &[]);
        hw::testing::assert_send(&f);
        println!("loopback route {}", size_of_val(&f));
    }
    {
        let f = loopback.close(&h, &mut client);
        hw::testing::assert_send(&f);
        println!("loopback close {}", size_of_val(&f));
    }
    {
        let f = loopback.session().clock(&h, &mut client);
        hw::testing::assert_send(&f);
        println!("matrix clock {}", size_of_val(&f));
    }
    {
        let f = loopback
            .session()
            .sync(&h, &mut client, asm::sync::Setting::Smooth(true));
        hw::testing::assert_send(&f);
        println!("matrix sync {}", size_of_val(&f));
    }
    let link = asm::Link {
        stream: id(),
        bridge: asm::Bridge::Memory(q6::pcm::Version::V2.id(), q6::pcm::Version::V2.id(), false),
        topology: 0,
        bits: 16,
    };
    let mut tc =
        q6audio::Transcoder::<_, _, 3, 4>::new(link, buf(16_384), 512, buf(20_480), 512).unwrap();
    {
        let f = tc.open(&h, &mut client);
        hw::testing::assert_send(&f);
        println!("transcode open {}", size_of_val(&f));
    }
    {
        let f = tc.pcm(&h, &mut client, fmt(), fmt());
        hw::testing::assert_send(&f);
        println!("transcode pcm {}", size_of_val(&f));
    }
    {
        let f = tc.close(&h, &mut client);
        hw::testing::assert_send(&f);
        println!("transcode close {}", size_of_val(&f));
    }
    let mut proc = Processor::new(endpoint());
    let mut clocks = Clocks::new(&[]).unwrap();
    let mut gates = clocks.bind(&mut client);
    {
        let f = gates.set(&h, lpass_clock::Clock::Rx, true);
        hw::testing::assert_send(&f);
        println!("gate {}", size_of_val(&f));
    }
    {
        let f = client.start(&h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = client.command(&h, &Query::Version);
        hw::testing::assert_send(&f);
        println!("command {}", size_of_val(&f));
    }
    {
        let f = fe.configure(&h, &mut client, iface());
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
    {
        let f = fe.codec_dma(&h, &mut client, iface().media, 3, 1);
        hw::testing::assert_send(&f);
        println!("codec_dma {}", size_of_val(&f));
    }
    {
        let f = proc.close(&h, &mut client);
        hw::testing::assert_send(&f);
        println!("close_device {}", size_of_val(&f));
    }
    {
        let f = client.route(&h, adm::Matrix::Rx, 1, &[]);
        hw::testing::assert_send(&f);
        println!("route {}", size_of_val(&f));
    }
    {
        let f = stream.aptx(&h, &mut client, 48_000, bt_hci::BdAddr::ANY);
        hw::testing::assert_send(&f);
        println!("aptx {}", size_of_val(&f));
    }
    {
        let f = stream.pcm(&h, &mut client, open(Direction::Playback), fmt());
        hw::testing::assert_send(&f);
        println!("pcm {}", size_of_val(&f));
    }
    {
        let f = shared.open(&h, &mut client, cfg);
        hw::testing::assert_send(&f);
        println!("shared {}", size_of_val(&f));
    }
    {
        let f = shared.position(&h, client.channel());
        hw::testing::assert_send(&f);
        println!("position {}", size_of_val(&f));
    }
    {
        let f = shared.flush(&h, &mut client);
        hw::testing::assert_send(&f);
        println!("shared_flush {}", size_of_val(&f));
    }
    {
        let f = stream.close(&h, &mut client);
        hw::testing::assert_send(&f);
        println!("close {}", size_of_val(&f));
    }

    {
        let f = stream.control().run(&h, &mut client, Start::Immediate);
        hw::testing::assert_send(&f);
        println!("run {}", size_of_val(&f));
    }
    {
        let f = stream.control().drain(&h, &mut client, false);
        hw::testing::assert_send(&f);
        println!("drain {}", size_of_val(&f));
    }
}
