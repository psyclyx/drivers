//! Ensure work queues are borrowed and cancellable waits can migrate.
use gsi::offload::{Link, Peer as Peripheral, Wdi2, WifiRx};
use hw::Segment;
use qcom_ipa::{
    external::{Client, External},
    modem::{
        Event, Request as Service,
        recovery::{Recovery, Restart},
        signals::{Clock, Lines},
    },
};
use qcom_ipa_model::modem::{PEER, Peer, Signals, connect};
fn ignore(_: Event<'_>) {}
use hw::{BusAddr, NopHal, dma::HostDma, testing::ZeroMmio};
use qcom_gsi::{self as gsi, Channel, ChannelKind, Queues, RingBuffers, Slot};
use qcom_ipa::{
    Area, Buffer, Commands, Controller, Data, Pipe, command::Buffers, statistics::Plan, uc::Request,
};
use qcom_ipa_model::fixture;
type Memory = HostDma<[u8; 512]>;
fn alloc(index: u64) -> Memory {
    HostDma::new([0; 512], BusAddr(index * 512))
}
fn queue(
    slots: &mut [Slot],
    pipe: Pipe,
    kind: ChannelKind,
    base: u8,
) -> Queues<'_, ZeroMmio, Memory> {
    Queues::new(
        ZeroMmio,
        gsi::EventRing::new(base),
        gsi::Buffers {
            events: alloc(u64::from(base)),
            update: None,
            channels: [RingBuffers {
                channel: Channel::new(pipe.channel, kind, 8),
                ring: alloc(u64::from(base) + 1),
                slots,
            }],
        },
    )
    .unwrap()
}
#[test]
fn bounded_send_futures() {
    let h = NopHal::new();
    let pipes = fixture::pipes();
    let cfg = fixture::config(&pipes);
    let mut c = Controller::new(ZeroMmio, ZeroMmio, cfg).unwrap();
    let mut slots = [Slot::new(); 32];
    let mut cmd = Commands::new(
        queue(&mut slots, pipes[0], ChannelKind::Command, 1),
        Buffers {
            payloads: alloc(3),
            data: alloc(4),
            empty: alloc(5),
        },
    )
    .unwrap();
    let mut slots = [Slot::new(); 32];
    let mut pool = [Buffer::new(alloc(8))];
    let mut lan = Data::new(
        queue(&mut slots, pipes[1], ChannelKind::Receive, 6),
        [pipes[1]],
        &mut pool,
    )
    .unwrap();
    {
        let f = c.initialize(&h, &mut cmd);
        hw::testing::assert_send(&f);
        println!("initialize {}", size_of_val(&f));
    }
    {
        let f = c.wait_uc(&h);
        hw::testing::assert_send(&f);
        println!("wait_uc {}", size_of_val(&f));
    }
    {
        let f = c.request_uc(&h, Request::flags(2));
        hw::testing::assert_send(&f);
        println!("request_uc {}", size_of_val(&f));
    }
    {
        let f = c.channel_empty(&h, 1);
        hw::testing::assert_send(&f);
        println!("channel_empty {}", size_of_val(&f));
    }
    {
        let f = c.quiesce(&h);
        hw::testing::assert_send(&f);
        println!("quiesce {}", size_of_val(&f));
    }
    {
        let f = c.drain(&h, &mut cmd, &mut lan, 1, |_| {});
        hw::testing::assert_send(&f);
        println!("drain {}", size_of_val(&f));
    }
    {
        let f = c.read(&h, &mut cmd, Area::Nat, 0, 16, false);
        hw::testing::assert_send(&f);
        println!("read {}", size_of_val(&f));
    }
    {
        let f = c.statistics(&h, &mut cmd, Plan::Rules(3), &mut []);
        hw::testing::assert_send(&f);
        println!("statistics {}", size_of_val(&f));
    }
    {
        let f = c.reset_tables(&h, &mut cmd, fixture::EE, true);
        hw::testing::assert_send(&f);
        println!("reset_tables {}", size_of_val(&f));
    }

    let mut link = connect(PEER.node);
    let mut peer = Peer::default();
    {
        let init = qmi::ipa::Init::default();
        let f = link.call(
            &mut peer,
            &h,
            cfg.timeouts.modem,
            Service::Initialize(&init),
            |_| {},
        );
        hw::testing::assert_send(&f);
        println!("call {}", size_of_val(&f));
    }
    {
        let f = link.wait(&h, cfg.timeouts.modem, |_| Ok(()));
        hw::testing::assert_send(&f);
        println!("wait {}", size_of_val(&f));
    }
    let mut signals = Signals::default();
    let mut clock = Clock::new(Lines {
        query: 1,
        ready: 2,
        enabled: 4,
        valid: 8,
    })
    .unwrap();
    {
        let f = clock.poll(&h, &mut signals, true);
        hw::testing::assert_send(&f);
        println!("clock {}", size_of_val(&f));
    }
    let mut g = gsi::Controller::new(ZeroMmio, gsi::Config::LINUX);
    {
        let mut groups = [lan.queue_mut().group(), cmd.queue_mut().group()];
        {
            let f = c.suspend(&h, &mut g, &mut groups);
            hw::testing::assert_send(&f);
            println!("retention {}", size_of_val(&f));
        }
        {
            let f = c.resume(&h, &mut g, &mut groups);
            hw::testing::assert_send(&f);
            println!("resume {}", size_of_val(&f));
        }
    }
    {
        let f = async {
            let mut cleanup =
                Recovery::new(&mut c, &mut g, &mut cmd, &mut lan, Restart::new(2, 3))?;
            cleanup.finish(&h, |_| {}).await
        };
        hw::testing::assert_send(&f);
        println!("recovery {}", size_of_val(&f));
    }
    let mut client = Client {
        link: &mut link,
        port: &mut peer,
        event: ignore,
    };
    let assignment = Link {
        channel: pipes[2].channel,
        event: 1,
        prefetch: gsi::Prefetch::Normal,
        threshold: 0,
    };
    let wifi = Wdi2 {
        transfers: Segment::new(BusAddr(0x4000), 256),
        events: Segment::new(BusAddr(0x6000), 256),
        write_index: BusAddr(0x7000),
        rx: Some(WifiRx {
            read_index: BusAddr(0x8000),
            metadata: 0,
            mux: 0,
        }),
        moderation: 8,
    };
    let mut offload = External::new(&c, pipes[2].id, assignment, Peripheral::Wifi(wifi)).unwrap();
    {
        let f = offload.connect(&h, &c, &mut g);
        hw::testing::assert_send(&f);
        println!("connect {}", size_of_val(&f));
    }
    {
        let f = offload.start(&h, &c, &mut g);
        hw::testing::assert_send(&f);
        println!("external start {}", size_of_val(&f));
    }
    {
        let f = offload.offline(&h, &c, &mut g);
        hw::testing::assert_send(&f);
        println!("offline {}", size_of_val(&f));
    }
    {
        let f = offload.suspend(&h, &c, &mut g, &mut client);
        hw::testing::assert_send(&f);
        println!("suspend {}", size_of_val(&f));
    }
}
