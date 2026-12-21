//! Size and transferability of control futures.
use google_eh::{Buffers, Config, Controller, PAGE};
use hw::{
    BusAddr, NopHal,
    dma::HostDma,
    testing::{PresetMmio, assert_send},
};
#[test]
fn futures() {
    let buf = |len, bus| HostDma::new(vec![0; len], BusAddr(bus));
    let storage = Buffers {
        fifo: buf(128, 0x1000),
        outputs: buf(2 * PAGE, 0x2000),
        bounce: buf(PAGE, 0x4000),
        results: Some(buf(64, 0x5000)),
    };
    let mut c = Controller::new(
        PresetMmio(&[(0x10, 0x0080_0100), (0x400, 0x1001), (0x418, 0x0004_0000)]),
        storage,
        Config {
            depth: 2,
            commands: 1,
            ..Config::LINUX
        },
    )
    .unwrap();
    {
        let f = c.start(&NopHal);
        assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.wait_ready(&NopHal);
        assert_send(&f);
        println!("ready {}", size_of_val(&f));
    }
    {
        let f = c.stop(&NopHal);
        assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }

    hw::hal::block_on(c.start(&NopHal), || panic!("unexpected wait")).unwrap();
    let tag = c
        .decompress(
            &NopHal,
            google_eh::Source::Bytes(&[3; 128]),
            hw::Segment::new(BusAddr(0x9000), 4096),
            None,
        )
        .unwrap()
        .unwrap();
    let f = c.wait_command(&NopHal, tag);
    assert_send(&f);
    println!("command {}", size_of_val(&f));
}
