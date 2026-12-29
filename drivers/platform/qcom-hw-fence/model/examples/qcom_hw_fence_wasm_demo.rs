//! The display waits for the GPU without the kernel, then the `SoCCP`
//! crashes and the kernel steps in.
use qcom_hw_fence::{Client, Config, Controller, Event, Notice, Owner, RESET};
use qcom_hw_fence_model::{Host, Ticks};

fn main() {
    let cfg = Config::CANOE;
    let host = Host::new(&cfg, 1);
    let mut fences = Controller::new(host.frames(), host.memory(), Ticks::default(), cfg)
        .expect("the phone's memory");
    fences.start(&host).expect("cold");
    host.soccp().reboot();
    fences.started(&host).expect("set up");
    host.settle();
    assert!(fences.take_irq());
    assert_eq!(fences.poll(&host), Ok(Some(Event::Ready)));
    println!("the SoCCP has {} bytes of fences and queues", cfg.bytes());

    let (gpu, display) = (Client::Gpu, Client::Display(0));
    let queues = fences.register(gpu, false).expect("once");
    fences.register(display, true).expect("once");
    println!(
        "the GPU's queues are {} bytes at {:?}",
        queues.len, queues.bus
    );
    fences.vote(&host, true).expect("ready");
    host.settle();
    assert_eq!(fences.poll(&host), Ok(Some(Event::Awake(true))));

    let none = |n: Notice| panic!("{n:?}");
    let frame = fences
        .create(&host, Owner::Client(gpu), 7, 1)
        .expect("room");
    let waits = fences.wait(&host, display, &frame, none);
    assert_eq!(waits, Ok(None));
    host.soccp().done(Host::number(gpu), frame.handle(), 0);
    host.settle();
    assert_eq!(host.soccp().rings.get(&(21, 0)), Some(&1));
    println!("the GPU is done, and the display knows without the kernel");

    let next = fences
        .create(&host, Owner::Client(gpu), 7, 2)
        .expect("room");
    let waits = fences.wait(&host, display, &next, none);
    assert_eq!(waits, Ok(None));
    host.soccp().crash();
    fences.stopping(&host).expect("it was up");
    let mut told = 0;
    let tell = |n: Notice| {
        assert!(matches!(n, Notice::Failed { error: RESET, .. }));
        told += 1;
    };
    fences.stopped(&host, tell).expect("it is down");
    println!("the SoCCP crashed: {told} waiter told by the kernel");
    assert_eq!(told, 1);
    assert_eq!(host.soccp().wrong, [] as [std::string::String; 0]);
}
