//! SPI protocol, firmware layout engine and channel ordering.
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
    time::ms,
};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use spi_model::{SimSpi, TargetBus};
use syna_tcm::{
    Controller, Error, Event, Fault, Invalid, Protocol, Setting, State, Wait, heatmap::Heatmap,
    report::Layout, wire,
};
use syna_tcm_model::{FORMAT, Panel, touch};
fn setup(protocol: Protocol) -> (Sim<FlatRegs>, SimSpi, Controller) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimSpi::new(TargetBus::default().with(0, Panel::new(protocol))),
        Controller::new(syna_tcm_model::CLIENT, 19),
    )
}
fn panel(spi: &mut SimSpi) -> &mut Panel {
    spi.bus.target(0).unwrap()
}

#[test]
fn startup_and_dynamic_config() {
    for (version, extra) in [
        (Protocol::V1, false),
        (Protocol::V1, true),
        (Protocol::V2, false),
    ] {
        let (s, mut spi, mut c) = setup(version);
        let mut buf = [0; 2048];
        panel(&mut spi).extra = extra;
        let info = s.run(c.start(&mut spi, &s, &mut buf)).unwrap();
        assert_eq!(info.protocol, version);
        assert_eq!(info.max, (1279, 2855));
        assert_eq!(info.objects, 10);
        assert_eq!((info.rows, info.cols), (16, 36));
        assert_eq!(&info.part[..7], b"S3908TG");
        assert_eq!(info.build, 0x1234_abcd);
        s.run(c.configure(&mut spi, &s, &mut buf, Setting::Rate(0x1234)))
            .unwrap();
        assert_eq!(
            panel(&mut spi).commands.last(),
            Some(&(0x24, vec![0xe6, 0x34, 0x12]))
        );
        panel(&mut spi).queue(0x11, &touch(9, 1279, 2855));
        assert!(spi.bus.irq_asserted(0));
        let Event::Touch(t, None) = s.run(c.report(&mut spi, &s, &mut buf)).unwrap() else {
            panic!()
        };
        let p = t.frame.get(9).unwrap();
        assert_eq!((p.x, p.y, p.pressure), (1279, 2855, 51));
        assert_eq!((p.major, p.minor, p.orientation), (76, 57, -5));
        assert!(!spi.bus.irq_asserted(0));
        assert_eq!(s.run(c.report(&mut spi, &s, &mut buf)), Ok(Event::Idle));
        s.run(c.sleep(&mut spi, &s, &mut buf)).unwrap();
        assert_eq!(c.state(), State::Sleep);
        s.run(c.wake(&mut spi, &s, &mut buf)).unwrap();
        assert_eq!(c.state(), State::Running);
    }
}

#[test]
fn combined_split_retry() {
    let (s, mut spi, mut c) = setup(Protocol::V2);
    let mut buf = [0; 2048];
    panel(&mut spi).max_read = 36;
    s.run(c.start(&mut spi, &s, &mut buf)).unwrap();
    let mut combined = vec![11, 0];
    combined.extend(touch(2, 789, 1234));
    let mut data: Vec<u8> = (0u16..52).flat_map(u16::to_le_bytes).collect();
    data.extend([0x23, 1, 0x3f, 0x82]);
    combined.extend((data.len() as u16).to_le_bytes());
    combined.extend(data);
    panel(&mut spi).corrupt = true;
    panel(&mut spi).queue(0xc5, &combined);
    let Event::Touch(t, Some(raw)) = s.run(c.report(&mut spi, &s, &mut buf)).unwrap() else {
        panic!()
    };
    assert_eq!(t.frame.active(), 4);
    let mut channels = [0; 52];
    let mut matrix = [0; 576];
    raw.decode(&mut channels, &mut matrix).unwrap();
    assert_eq!(channels[0], 36);
    assert_eq!(channels[16], 0);
    assert_eq!(matrix, [0x123; 576]);
    assert!(
        panel(&mut spi)
            .commands
            .iter()
            .filter(|(cmd, _)| *cmd == 7)
            .count()
            > 4
    );
}

#[test]
fn short_buffer_stall_and_reset() {
    let (s, mut spi, mut c) = setup(Protocol::V2);
    assert_eq!(
        s.run(c.start(&mut spi, &s, &mut [])),
        Err(Error::Invalid(Invalid::Buffer))
    );
    assert_eq!(spi.bus.messages.len(), 0);
    let mut buf = [0; 2048];
    s.run(c.start(&mut spi, &s, &mut buf)).unwrap();
    panel(&mut spi).queue(0x10, &[1, 1]);
    assert_eq!(
        s.run(c.report(&mut spi, &s, &mut buf)),
        Err(Error::Device(Fault::Reset))
    );
    assert_eq!(c.state(), State::Failed);
    panel(&mut spi).stall = true;
    assert!(matches!(
        s.run_within(ms(550), c.start(&mut spi, &s, &mut buf)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Response,
            ..
        }))
    ));
    panel(&mut spi).stall = false;
    spi.vanish();
    assert_eq!(s.run(c.start(&mut spi, &s, &mut buf)), Err(Error::Gone));
}

#[test]
fn tails_empty_slots_and_rejections() {
    let layout = Layout::parse(FORMAT).unwrap();
    assert_eq!(layout.decode(&[1, 0, 0], 10, 19).unwrap().frame.active(), 0);
    let mut data = touch(1, 100, 200).to_vec();
    data[2] = 2;
    data.extend_from_slice(&touch(1, 200, 500)[3..]);
    assert!(layout.decode(&data, 10, 19).is_err());
    assert!(layout.decode(&touch(10, 0, 0), 10, 19).is_err());
    assert!(layout.decode(&[0, 0, 1], 10, 19).is_err());
    for prog in [
        &[1, 3, 0][..],
        &[3, 1, 0],
        &[1, 1, 7, 4, 3, 0],
        &[1, 7, 0, 3, 0],
        &[1, 7, 16, 3],
        &[1, 7, 16, 3, 1, 7, 16, 3, 0],
    ] {
        assert!(Layout::parse(prog).is_err(), "{prog:?}");
    }
    let packed = Layout::parse(&[1, 7, 4, 8, 4, 3, 0x11, 8, 0])
        .unwrap()
        .decode(&[0xa1, 0xf6, 120], 10, 19)
        .unwrap();
    assert_eq!(packed.rate, 120);
    assert_eq!(packed.frame.get(1).unwrap().tool, touch::Tool::Palm);
    let all = Layout::parse(&[2, 7, 1, 3, 4, 0])
        .unwrap()
        .decode(&[5], 4, 19)
        .unwrap();
    assert_eq!(all.frame.active(), 5);
}

#[test]
fn heatmap_transpose_and_overrun() {
    let words = [10u16, 11, 12, 13, 14, 1, 2, 3, 4, 5, 6];
    let bytes: Vec<_> = words.into_iter().flat_map(u16::to_le_bytes).collect();
    let mut channels = [0; 5];
    let mut matrix = [0; 6];
    Heatmap::new(&bytes, 2, 3)
        .unwrap()
        .decode(&mut channels, &mut matrix)
        .unwrap();
    assert_eq!(channels, [13, 14, 10, 11, 12]);
    assert_eq!(matrix, [1, 4, 2, 5, 3, 6]);
    let mut bad = bytes[..10].to_vec();
    bad.extend([7, 0x80]);
    assert_eq!(
        Heatmap::new(&bad, 2, 3)
            .unwrap()
            .decode(&mut channels, &mut matrix),
        Err(Error::Device(Fault::Heatmap))
    );
}

#[test]
fn fixed_vectors() {
    // Nibble-table syna_tcm_crc6 for the 26 high bits.
    assert_eq!(wire::header(10, 0, true), [10, 0, 0, 0x54]);
    assert_eq!(wire::header(0x24, 3, false), [0x24, 3, 0, 0x31]);
    assert_eq!(wire::crc16(0xffff, b"123456789"), 0x29b1);
    assert_eq!(wire::bits(&[1, 0, 0, 0, 0x80], 7, 32), Some(0));
    assert_eq!(wire::bits(&[0; 4], 1, 32), None);
    assert_eq!(wire::bits(&[], usize::MAX, 32), None);
}

proptest! {
    #[test]
    fn fields(bytes in any::<[u8;8]>(),offset in 0usize..32,width in 1u8..=32){
        let expected=(u64::from_le_bytes(bytes)>>offset)&((1u64<<width)-1);
        prop_assert_eq!(wire::bits(&bytes,offset,width),Some(expected as u32));
    }
    #[test]
    fn header_detects_one_bit(code in any::<u8>(),n in any::<u16>(),seq in any::<bool>(),i in 0usize..32){
        let mut header=wire::header(code,n,seq);
        prop_assert!(wire::valid(header));
        header[i/8]^=1<<(i%8);
        prop_assert!(!wire::valid(header));
    }
    #[test]
    fn changed_layout(i in 0usize..FORMAT.len(),v in any::<u8>(),data in prop::collection::vec(any::<u8>(),0..96)){
        let mut format=FORMAT.to_vec();
        format[i]=v;
        if let Ok(layout)=Layout::parse(&format) && let Ok(t)=layout.decode(&data,10,19){
            prop_assert!(t.frame.count()<=10);
        }
    }
}
#[test]
fn send() {
    let mut c = Controller::new(syna_tcm_model::CLIENT, 19);
    let h = NopHal::new();
    let mut spi = exynos_usi::Controller::new(ZeroMmio, exynos_usi_model::SPI_CONFIG).unwrap();
    let mut buf = [0; 2048];
    let f = c.start(&mut spi, &h, &mut buf);
    assert_send(&f);
    println!("start {}", size_of_val(&f));
    drop(f);
    let f = c.report(&mut spi, &h, &mut buf);
    assert_send(&f);
    println!("report {}", size_of_val(&f));
}

#[test]
fn detect_consumes_one_pending_startup_and_preserves_new_reports() {
    for version in [Protocol::V1, Protocol::V2] {
        let (s, mut spi, mut c) = setup(version);
        let mut buf = [0; 2048];
        panel(&mut spi).reset();
        panel(&mut spi).queue(0x11, &touch(3, 123, 456));
        s.run(c.start(&mut spi, &s, &mut buf)).unwrap();
        assert!(spi.bus.irq_asserted(0));
        let Event::Touch(report, None) = s.run(c.report(&mut spi, &s, &mut buf)).unwrap() else {
            panic!()
        };
        assert_eq!(report.frame.get(3).unwrap().x, 123);
        assert!(!spi.bus.irq_asserted(0));
        panel(&mut spi).reset();
        assert_eq!(
            s.run(c.report(&mut spi, &s, &mut buf)),
            Err(Error::Device(Fault::Reset))
        );
        assert_eq!(c.state(), State::Failed);
    }
}
