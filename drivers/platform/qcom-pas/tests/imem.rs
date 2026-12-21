//! PIL table ABI and processor ownership.
use hw::{BusAddr, DmaBuffer};
use mdt::Segment;
use proptest::prelude::*;
use qcom_pas::{
    Buffers, Config, Controller, Error, Fault, Invalid, Ports, Signals, Stop,
    imem::{BYTES, MAX, Name, Table},
};
use qcom_pas_model::{Firmware, Injection, Model as Monitor, Power, imem::Model};
use scm::{
    Reply,
    memory::Region,
    service::{self, Pas},
};
use sim::{Sim, SimDma};
const CONFIG: Config = Config {
    tail: 4096,
    ..Config::firmware(Pas(77))
};
const STATE: Error = Error::Invalid(Invalid::State);
const MISMATCH: Error = Error::Device(Fault::Record);
fn new() -> Sim<Model> {
    Sim::new(Model::new(2), BusAddr(0x1_2345_6000))
}
fn controller(s: &Sim<Model>) -> (Controller<'static, SimDma<Model>>, u64) {
    let image = s.alloc(12288, 4096);
    let base = image.bus_addr().0;
    let buffers = Buffers {
        image,
        metadata: s.alloc(4096, 4096),
        assignment: None,
        extra: &mut [],
    };
    (Controller::new(buffers, CONFIG).unwrap(), base)
}
fn record(name: &[u8], base: u64, size: u32) -> [u8; 20] {
    // Independent packed, little-endian pil_image_info layout.
    let mut bytes = [0; 20];
    bytes[..name.len()].copy_from_slice(name);
    bytes[8..16].copy_from_slice(&base.to_le_bytes());
    bytes[16..20].copy_from_slice(&size.to_le_bytes());
    bytes
}
fn firmware() -> Firmware {
    Firmware::new(0, true, b"image", 32)
}

#[test]
fn shape_and_name_checks_precede_io() {
    let s = new();
    for span in [0, 4, BYTES - 1, BYTES + 1, BYTES * (MAX + 1), usize::MAX] {
        assert!(Table::new(s.mmio(), span).is_err());
    }
    for bytes in [b"".as_slice(), b"abcdefghi", b"n\0m", b"\n", b"\xff"] {
        assert_eq!(Name::new(bytes), Err(Error::Invalid(Invalid::Record)));
    }
    assert_eq!(Name::new(b"boot").unwrap().bytes(), *b"boot\0\0\0\0");
    assert_eq!(Name::new(b"abcdefgh").unwrap().bytes(), *b"abcdefgh");
    assert_eq!(s.records().len(), 0);
}

#[test]
fn initialization_preserves_adjacent_imem_and_retries() {
    let s = new();
    let mut table = Table::new(s.mmio(), BYTES).unwrap();
    s.with_device(|m, _| m.inject(qcom_pas_model::imem::Fault::DropWrite(0)));
    assert_eq!(table.start(&s), Err(MISMATCH));
    table.start(&s).unwrap();
    assert_eq!(table.start(&s), Err(STATE));
    s.with_device(|m, _| {
        assert_eq!(m.read(0), [0; 20]);
        assert_eq!(m.read(1), [0xa5; 20]);
    });
}

#[test]
fn independent_processors_odd_index_and_reuse() {
    let s = new();
    let mut table = Table::new(s.mmio(), BYTES * 2).unwrap();
    assert_eq!(table.capacity(), 2);
    let fw = firmware();
    let (mut first, a) = controller(&s);
    let (mut second, b) = controller(&s);
    let mut one = [Segment::EMPTY];
    let mut two = [Segment::EMPTY];
    let plan = fw.plan(a, &mut one);
    let right_plan = fw.plan(b, &mut two);
    let left = Name::new(b"left").unwrap();
    let right = Name::new(b"two-long").unwrap();
    assert_eq!(first.publish_record(&s, &mut table, left, plan), Err(STATE));
    table.start(&s).unwrap();
    first.publish_record(&s, &mut table, left, plan).unwrap();
    assert_eq!(first.publish_record(&s, &mut table, left, plan), Err(STATE));
    assert_eq!(
        second.publish_record(&s, &mut table, left, right_plan),
        Err(STATE)
    );
    second
        .publish_record(&s, &mut table, right, right_plan)
        .unwrap();
    let record_info = second.record().unwrap();
    assert_eq!(record_info.index(), 1);
    assert_eq!(record_info.name(), right);
    assert!(record_info.published());
    let a_record = record(b"left", a, 4096);
    let b_record = record(b"two-long", b, 4096);
    s.with_device(|m, _| {
        assert_eq!(m.read(0), a_record);
        assert_eq!(m.read(1), b_record);
        assert_eq!(m.commits, [a_record, b_record]);
    });
    first.clear_record(&s, &mut table).unwrap();
    assert_eq!(table.lookup(left), Some(Region { base: 0, size: 0 }));
    assert_eq!(
        table.lookup(right),
        Some(Region {
            base: b,
            size: 4096
        })
    );
    assert_eq!(
        first.publish_record(&s, &mut table, Name::new(b"third").unwrap(), plan),
        Err(Error::Invalid(Invalid::Record))
    );
    first.publish_record(&s, &mut table, left, plan).unwrap();
    assert_eq!(first.record().unwrap().index(), 0);
    first.clear_record(&s, &mut table).unwrap();
    second.clear_record(&s, &mut table).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.read(0), record(b"left", 0, 0));
        assert_eq!(m.read(1), record(b"two-long", 0, 0));
    });
}
#[test]
fn invalid_plan_and_changed_region_rejected_before_secure_call() {
    let s = new();
    let mut table = Table::new(s.mmio(), BYTES).unwrap();
    table.start(&s).unwrap();
    let name = Name::new(b"pil").unwrap();
    let fw = firmware();
    let (mut c, a) = controller(&s);
    let mut one = [Segment::EMPTY];
    let mut two = [Segment::EMPTY];
    let mut three = [Segment::EMPTY];
    let plan = fw.plan(a, &mut one);
    let other = fw.plan(a + 4096, &mut two);
    let invalid = fw.plan(a + 8192, &mut three);
    assert_eq!(
        c.publish_record(&s, &mut table, name, invalid),
        Err(Error::Invalid(Invalid::Window))
    );
    assert_eq!(c.record(), None);
    assert_eq!(table.lookup(name), None);
    c.publish_record(&s, &mut table, name, plan).unwrap();
    let mut ports = Ports {
        secure: &mut Monitor::new(&s, CONFIG.pas, plan),
        power: &mut Power::default(),
        sideband: &mut Signals::default(),
    };
    assert_eq!(s.run(c.boot(&mut ports, &s, other)), Err(STATE));
    assert_eq!(ports.secure.requests.len(), 0);
    c.clear_record(&s, &mut table).unwrap();
}
#[test]
fn secure_shutdown_and_unknown_response_pin_records() {
    let s = new();
    let mut table = Table::new(s.mmio(), BYTES).unwrap();
    table.start(&s).unwrap();
    let name = Name::new(b"pil").unwrap();
    let fw = firmware();
    let (mut c, a) = controller(&s);
    let mut one = [Segment::EMPTY];
    let plan = fw.plan(a, &mut one);
    c.publish_record(&s, &mut table, name, plan).unwrap();
    let mut ports = Ports {
        secure: &mut Monitor::new(&s, CONFIG.pas, plan),
        power: &mut Power::default(),
        sideband: &mut Signals::default(),
    };
    s.run(c.boot(&mut ports, &s, plan)).unwrap();
    assert_eq!(
        ports.secure.region,
        Some(Region {
            base: a,
            size: 8192
        })
    );
    assert_eq!(
        table.lookup(name),
        Some(Region {
            base: a,
            size: 4096
        })
    );
    assert_eq!(c.clear_record(&s, &mut table), Err(STATE));
    ports.secure.inject(service::PAS_SHUTDOWN, Injection::Lost);
    assert!(s.run(c.shutdown(&mut ports, &s, Stop::Immediate)).is_err());
    assert_eq!(c.clear_record(&s, &mut table), Err(STATE));
    c.resolve(Some(Reply::default())).unwrap();
    s.run(c.shutdown(&mut ports, &s, Stop::Immediate)).unwrap();
    c = c.into_buffers().err().unwrap();
    c.clear_record(&s, &mut table).unwrap();
    assert!(c.into_buffers().is_ok());
}
#[test]
fn partial_publication_and_interrupted_clear_keep_memory_pinned() {
    for (publishing, offset) in [
        (true, 0),
        (true, 4),
        (true, 8),
        (true, 12),
        (true, 16),
        (false, 8),
        (false, 12),
        (false, 16),
    ] {
        let s = new();
        let mut table = Table::new(s.mmio(), BYTES).unwrap();
        table.start(&s).unwrap();
        let name = Name::new(b"long-xyz").unwrap();
        let fw = firmware();
        let (mut c, a) = controller(&s);
        let mut one = [Segment::EMPTY];
        let plan = fw.plan(a, &mut one);
        if !publishing {
            c.publish_record(&s, &mut table, name, plan).unwrap();
        }
        s.with_device(|m, _| m.drop_write(offset));
        let result = if publishing {
            c.publish_record(&s, &mut table, name, plan)
        } else {
            c.clear_record(&s, &mut table)
        };
        assert_eq!(result, Err(MISMATCH));
        assert!(!c.record().unwrap().published());
        let mut ports = Ports {
            secure: &mut Monitor::new(&s, CONFIG.pas, plan),
            power: &mut Power::default(),
            sideband: &mut Signals::default(),
        };
        assert_eq!(s.run(c.boot(&mut ports, &s, plan)), Err(STATE));
        c = c.into_buffers().err().unwrap();
        c.clear_record(&s, &mut table).unwrap();
        s.with_device(|m, _| assert_eq!(m.read(0), record(b"long-xyz", 0, 0)));
        c.publish_record(&s, &mut table, name, plan).unwrap();
        assert!(c.record().unwrap().published());
        c.clear_record(&s, &mut table).unwrap();
    }
}
proptest! {
    #[test]
    fn packed_layout_matches_linux(high in 0u32..u32::MAX,label in "[A-Za-z0-9_]{1,8}",bss in 0u32..8170){
        let start=(u64::from(high)<<32)|0x1020_0000;
        let s=Sim::new(Model::new(1),BusAddr(start));
        let mut table=Table::new(s.mmio(),BYTES).unwrap();
        table.start(&s).unwrap();
        let name=Name::new(label.as_bytes()).unwrap();
        let fw=Firmware::new(0,true,b"abcd",bss);
        let (mut c,a)=controller(&s);
        let mut one=[Segment::EMPTY];
        let plan=fw.plan(a,&mut one);
        c.publish_record(&s,&mut table,name,plan).unwrap();
        let expected=record(label.as_bytes(),a,(bss+4).next_multiple_of(4096));
        prop_assert_eq!(s.with_device(|m,_|m.read(0)),expected);
        c.clear_record(&s,&mut table).unwrap();
    }
}

#[test]
fn publication_window_removal_preserves_prior_bytes() {
    use qcom_pas_model::imem::ModelConfig;
    let cfg = ModelConfig {
        count: 2,
        fill: 0x73,
    };
    let s = Sim::new(Model::with_config(cfg), sim::DMA_BASE);
    let mut table = Table::new(s.mmio(), BYTES * 2).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.config(), cfg);
        m.vanish();
    });
    assert_eq!(table.start(&s), Err(Error::Gone));
    s.with_device(|m, _| {
        for slot in [0, 1] {
            assert_eq!(m.read(slot), [cfg.fill; 20]);
        }
        assert_eq!(m.commits.len(), 0);
    });
}
