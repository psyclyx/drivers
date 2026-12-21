//! Indexed client paths through the firmware and mailbox.
use gs_acpm_model::{CONFIG, Firmware, bind};
use hw::{NopHal, hal::block_on};
use i2c::{Addr, BusError, Client, Emulated, ErrorKind, I2c, Msg};
use i2c_acpm::{Config, Controller, Error, Fault, Invalid, Unsupported, wire};
use i2c_acpm_model::Speedy;
use i2c_model::{Eeprom, TargetBus};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
const A: Addr = Addr::new(0x0a);
fn service() -> Speedy {
    Speedy::default()
        .with(0, TargetBus::new().with(A, Eeprom::from_fn(|i| i)))
        .with(1, TargetBus::new().with(A, Eeprom::from_fn(|_| 0x55)))
}
const PRIMARY: Config = Config { channel: 0 };
#[test]
fn through_acpm() {
    let mut fw = Firmware::new(service());
    fw.add(1, gs_acpm::Kind::Queue, 8, 4, true);
    let s = Sim::new(fw, DMA_BASE);
    let mut ipc = bind(s.mmio(), CONFIG).unwrap();
    ipc.start(&s).unwrap();
    let mut ch = ipc.channel::<4, _>(1, &s).unwrap();
    let mut adapter = Controller::new(&mut ch, PRIMARY).unwrap();
    let client = Client::new(A);
    let mut data = [0; 19];
    s.run(client.write_read(&mut adapter, &s, &[0x44], &mut data))
        .unwrap();
    assert_eq!(data, core::array::from_fn(|i| 0x44 + i as u8));
    s.run(adapter.write(&s, A, 0x50, &[0xaf; 17])).unwrap();
    s.run(Emulated(&mut adapter).write_masked8(&s, A, 0x50, 0x0f, 0x22))
        .unwrap();
    assert_eq!(s.run(client.read_reg8(&mut adapter, &s, 0x50)), Ok(0xa2));
    let mut second = Controller::new(&mut ch, Config { channel: 1 }).unwrap();
    assert_eq!(s.run(client.read_reg8(&mut second, &s, 0x50)), Ok(0x55));
    s.with_device(|fw, _| {
        let cmd = &fw.service.commands;
        assert_eq!(cmd.len(), 9);
        assert_eq!(cmd[0], [0xa44, 0x803, 0, 0]);
        assert_eq!(cmd[2], [0xa54, 0x303, 0, 0]);
        assert_eq!(cmd[3], [0xa50, 0x804, 0xafaf_afaf, 0xafaf_afaf]);
        assert_eq!(cmd[5], [0xa60, 0x104, 0xaf, 0]);
        assert_eq!(cmd[6][1], 0x000f_2202);
        assert_eq!(cmd[8][0], 0x1a50);
    });
    ipc.stop(&s).unwrap();
}
#[test]
fn malformed() {
    let h = NopHal;
    let mut adapter = Controller::new(service(), PRIMARY).unwrap();
    block_on(
        async {
            let mut byte = [0; 1];
            assert_eq!(
                adapter.read(&h, A, 0xff, &mut [0; 2]).await,
                Err(Error::Invalid(Invalid::Range))
            );
            assert_eq!(
                adapter.write(&h, A, 2, &[]).await,
                Err(Error::Invalid(Invalid::Range))
            );
            assert_eq!(
                adapter.write(&h, Addr::new(16), 0, &[4]).await,
                Err(Error::Invalid(Invalid::Selector))
            );
            assert_eq!(
                adapter.transfer(&h, &mut [Msg::read(A, &mut byte)]).await,
                Err(Error::Unsupported(Unsupported::Message))
            );
            assert_eq!(
                adapter
                    .transfer(
                        &h,
                        &mut [Msg::write(A, &[1]), Msg::read(Addr::new(1), &mut byte)]
                    )
                    .await,
                Err(Error::Unsupported(Unsupported::Message))
            );
        },
        || panic!("unexpected wait"),
    );
    assert_eq!(adapter.into_inner().commands.len(), 0);
}
#[test]
fn stop_at_failed_chunk() {
    let mut fw = service();
    fw.failure = Some((1, 47));
    let h = NopHal;
    let mut bus = Controller::new(&mut fw, PRIMARY).unwrap();
    let mut data = [0xff; 23];
    assert_eq!(
        block_on(bus.read(&h, A, 0, &mut data), || {}),
        Err(Error::Device(Fault::Status(47)))
    );
    assert_eq!(&data[..8], &[0, 1, 2, 3, 4, 5, 6, 7]);
    assert_eq!(&data[8..], &[0xff; 15]);
    assert_eq!(fw.commands.len(), 2);
    for (kind, code) in [
        (hw::Kind::Gone, ErrorKind::Gone),
        (hw::Kind::Timeout, ErrorKind::Timeout),
    ] {
        fw.error = Some(kind);
        let mut bus = Controller::new(&mut fw, PRIMARY).unwrap();
        assert_eq!(
            block_on(bus.write(&h, A, 0, &[1]), || {})
                .unwrap_err()
                .bus_kind(),
            code
        );
    }
}
#[test]
fn futures() {
    gs_acpm_model::with_queue::<4>(|ch| {
        let h = NopHal;
        let mut ctl = Controller::new(ch, PRIMARY).unwrap();
        let mut buf = [0; 8];
        {
            let f = ctl.read(&h, A, 0, &mut buf);
            hw::testing::assert_send(&f);
            println!("read {}", size_of_val(&f));
        }
        {
            let f = ctl.write(&h, A, 0, &buf);
            hw::testing::assert_send(&f);
            println!("write {}", size_of_val(&f));
        }
        {
            let f = ctl.update(&h, A, 0, 0xff, 3);
            hw::testing::assert_send(&f);
            println!("update {}", size_of_val(&f));
        }
    });
}
proptest! {
    #[test]
    fn pack(bytes in proptest::collection::vec(any::<u8>(),1..=8)){
        let words=wire::payload(&bytes).unwrap();
        for(i,&v)in bytes.iter().enumerate(){prop_assert_eq!(wire::value(words,i),Some(v));}
    }
    #[test]
    fn pages(bytes in proptest::collection::vec(any::<u8>(),1..=256)){
        let mut bus=Controller::new(service(),PRIMARY).unwrap();let h=NopHal;
        let mut data=vec![0;bytes.len()];
        block_on(async{
            bus.write(&h,A,0,&bytes).await.unwrap();
            bus.read(&h,A,0,&mut data).await.unwrap();
        },||panic!("unexpected wait"));
        prop_assert_eq!(bytes,data);
    }
}
