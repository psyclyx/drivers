//! Synthetic application and in-cell firmware through both transports.
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
    time::ms,
};
use proptest::prelude::*;
use spi_model::{SimSpi, TargetBus};
use syna_tcm::{
    Controller, Error, Fault, Invalid, Protocol, State, Wait,
    flash::{Boot, Change, Compare, Request, Target, Timing, Window},
    image::{Area, Image},
};
use syna_tcm_model::{
    CLIENT, Injection, ModelConfig, Panel,
    flash::{Fault as FlashFault, Flash, ModelConfig as Geometry, Operation},
    legacy,
};
use touch_power_model::clock;

const CODE: Window = Window {
    area: Area::Code,
    start: 64,
    size: 128,
};
const CONFIG: Window = Window {
    area: Area::Config,
    start: 448,
    size: 64,
};
const DISPLAY: Window = Window {
    area: Area::Display,
    start: 512,
    size: 64,
};
const NEW: u32 = 0x1234_abce;
const ID: [u8; 16] = *b"upgrade config X";

fn image(build: u32, address: u32) -> Vec<u8> {
    let mut bytes = vec![0; 20];
    bytes[..4].copy_from_slice(&0x4818_472b_u32.to_le_bytes());
    bytes[4..8].copy_from_slice(&3u32.to_le_bytes());
    let mut cfg = vec![0; 64];
    cfg[14..18].copy_from_slice(&build.to_le_bytes());
    cfg[18..34].copy_from_slice(&ID);
    let items = [
        ("APP_CODE", address, vec![0x37; 92]),
        ("APP_CONFIG", CONFIG.start, cfg),
        ("DISPLAY", DISPLAY.start, vec![0x77; 64]),
    ];
    for (index, (name, addr, data)) in items.into_iter().enumerate() {
        let ptr = 8 + index * 4;
        let start = bytes.len() as u32;
        bytes[ptr..ptr + 4].copy_from_slice(&start.to_le_bytes());
        bytes.extend(0x7c05_e516_u32.to_le_bytes());
        let mut field = [0u8; 16];
        field[..name.len()].copy_from_slice(name.as_bytes());
        bytes.extend(field);
        bytes.extend(0u32.to_le_bytes());
        bytes.extend((addr / 2).to_le_bytes());
        bytes.extend((data.len() as u32).to_le_bytes());
        bytes.extend((!hw::crc32::le(!0, &data)).to_le_bytes());
        bytes.extend(data);
    }
    bytes
}
fn request<'a>(image: &'a Image<'a>, windows: &'a [Window]) -> Request<'a> {
    Request {
        image,
        target: Target {
            part: ModelConfig::new(Protocol::V2).part,
            asic: 0x6655,
            windows,
        },
        change: Change::Firmware,
        read_back: true,
        timing: Timing::LINUX,
    }
}
fn spi(protocol: Protocol, flash: Flash) -> SimSpi {
    let mut panel = Panel::new(protocol);
    panel.flash = Some(flash);
    SimSpi::new(TargetBus::default().with(0, panel))
}
fn panel(bus: &mut SimSpi) -> &mut Panel {
    bus.bus.target(0).unwrap()
}
fn flash(bus: &mut SimSpi) -> &mut Flash {
    panel(bus).flash.as_mut().unwrap()
}
#[test]
fn normalized_addresses_and_truncation() {
    let raw = image(NEW, CODE.start);
    let data = Image::parse(&raw).unwrap();
    assert_eq!(data.section(Area::Code).unwrap().address, CODE.start);
    assert_eq!(data.version().config, ID);
    assert_eq!(data.version().build, NEW);
    for i in 0..raw.len() {
        assert!(Image::parse(&raw[..i]).is_err());
    }
    let mut bad = raw;
    bad[56] ^= 1;
    assert_eq!(
        Image::parse(&bad).unwrap_err(),
        Error::Invalid(Invalid::Checksum)
    );
    bad[56] ^= 1;
    for (offset, value) in [
        (0, 0),
        (4, 0),
        (4, u32::MAX),
        (8, 0),
        (12, 20),
        (20, 0),
        (44, u32::MAX),
        (48, u32::MAX),
    ] {
        let mut broken = bad.clone();
        broken[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        assert_eq!(
            Image::parse(&broken).unwrap_err(),
            Error::Invalid(Invalid::Image)
        );
    }
    bad.copy_within(24..40, 172);
    assert_eq!(
        Image::parse(&bad).unwrap_err(),
        Error::Invalid(Invalid::Image)
    );
}

#[test]
fn full_update() {
    for protocol in [Protocol::V1, Protocol::V2] {
        let h = clock();
        let mut c = Controller::new(CLIENT, 5);
        let mut bus = spi(protocol, Flash::new(Geometry::default(), 640));
        let mut buf = [0; 2048];
        let old = h.run(c.start(&mut bus, &h, &mut buf)).unwrap();
        let raw = image(NEW, CODE.start);
        let data = Image::parse(&raw).unwrap();
        assert_eq!(
            data.version().compare(&old, Compare::Newer),
            Some(Change::Firmware)
        );
        let job = request(&data, &[CODE, CONFIG]);
        let info = h
            .run_within(ms(3000), c.flash(&mut bus, &h, &mut buf, &job))
            .unwrap()
            .unwrap();
        assert_eq!(info.config, ID);
        assert_eq!(info.build, NEW);
        assert_eq!(data.version().compare(&info, Compare::Different), None);
        let target = flash(&mut bus);
        assert_eq!(
            target.operations,
            [
                Operation::Erase(64..192),
                Operation::Write(64..96),
                Operation::Write(96..128),
                Operation::Write(128..156),
                Operation::Read(64..156),
                Operation::Erase(448..512),
                Operation::Write(448..480),
                Operation::Write(480..512),
                Operation::Read(448..512)
            ]
        );
        assert_eq!(&target.bytes[..64], &[0; 64]);
        assert_eq!(&target.bytes[156..192], &[255; 36]);
        assert_eq!(&target.bytes[512..], &[0; 128]);
        assert_eq!(c.state(), State::Running);
    }
}

#[test]
fn legacy_fragments_and_display_config() {
    let h = clock();
    let mut sensor = legacy::I2cPanel::new(ModelConfig::new(Protocol::V1));
    sensor.panel.flash = Some(Flash::new(Geometry::default(), 640));
    sensor.inject(Injection::Reset);
    let mut bus =
        i2c_model::SimI2c::new(i2c_model::TargetBus::new().with(legacy::CLIENT.addr, sensor));
    let mut buf = [0; 2048];
    let mut packet = [0; 5];
    let mut c = Controller::i2c(legacy::CLIENT, &mut packet, 5).unwrap();
    let old = h.run(c.start(&mut bus, &h, &mut buf)).unwrap();
    let raw = image(old.build, CODE.start);
    let data = Image::parse(&raw).unwrap();
    let mut job = request(&data, &[CODE, CONFIG, DISPLAY]);
    job.change = Change::Configuration;
    assert_eq!(
        data.version().compare(&old, Compare::Different),
        Some(Change::Configuration)
    );
    assert_eq!(
        data.version().compare(&old, Compare::Newer),
        Some(Change::Configuration)
    );
    let info = h.run(c.flash(&mut bus, &h, &mut buf, &job)).unwrap();
    assert_eq!((info.build, info.config), (old.build, ID));
    let sensor: &mut legacy::I2cPanel = bus.bus.target_mut(legacy::CLIENT.addr).unwrap();
    assert!(sensor.continuations > 20);
    let target = sensor.panel.flash.as_ref().unwrap();
    assert_eq!(&target.bytes[512..576], &[0x77; 64]);
    assert_eq!(&target.bytes[64..192], &[0; 128]);
    assert_eq!(target.operations[0], Operation::Erase(512..576));
    assert_eq!(target.operations[4], Operation::Erase(448..512));
}

#[test]
fn tddi_wide_erase_and_bootloader_recovery() {
    let h = clock();
    let mut c = Controller::new(CLIENT, 5);
    let geo = Geometry {
        loader: 0x0c,
        ..Geometry::default()
    };
    let mut target = Flash::new(geo, 24576);
    target.loading = true;
    let mut bus = spi(Protocol::V2, target);
    let mut buf = [0; 2048];
    let id = h.run(c.identify(&mut bus, &h, &mut buf)).unwrap();
    assert!(id.bootloader());
    let boot = h.run(c.boot_info(&mut bus, &h, &mut buf)).unwrap();
    assert_eq!((boot.block, boot.page, boot.asic), (8, 64, 0x6655));
    let code = Window {
        start: 0x5000,
        ..CODE
    };
    let raw = image(NEW, code.start);
    let data = Image::parse(&raw).unwrap();
    let windows = [DISPLAY, CONFIG, code];
    let job = request(&data, &windows);
    h.run(c.flash(&mut bus, &h, &mut buf, &job)).unwrap();
    let sensor = panel(&mut bus);
    assert!(sensor.commands.contains(&(0x11, vec![0x40, 1, 2, 0])));
    assert!(sensor.commands.iter().all(|(command, _)| *command != 0x1f));
    let ops = &sensor.flash.as_ref().unwrap().operations;
    assert_eq!(
        &ops[..3],
        &[
            Operation::Erase(0x5000..0x5080),
            Operation::Erase(448..512),
            Operation::Erase(512..576)
        ]
    );
}
#[test]
fn no_erase_before_all_checks() {
    let raw = image(NEW, CODE.start);
    let data = Image::parse(&raw).unwrap();
    for case in 0..11 {
        let h = clock();
        let mut c = Controller::new(CLIENT, 5);
        let mut cfg = Geometry::default();
        let mut windows = vec![CODE, CONFIG];
        match case {
            0 => windows.push(CONFIG),
            1 => windows[1].start = CODE.start,
            2 => windows[0].size = 92,
            3 => cfg.block = 0,
            4 => cfg.page = 0,
            5 => cfg.payload = 7,
            6 => cfg.asic ^= 1,
            7 => cfg.boot = (0, 9),
            8 => cfg.otp = (18, 5),
            9 => cfg.display = (56, 8),
            _ => cfg.config = (56, 63),
        }
        let mut bus = spi(Protocol::V2, Flash::new(cfg, 640));
        let mut buf = [0; 2048];
        h.run(c.start(&mut bus, &h, &mut buf)).unwrap();
        assert!(
            h.run(c.flash(&mut bus, &h, &mut buf, &request(&data, &windows)))
                .is_err(),
            "case {case}"
        );
        assert_eq!(flash(&mut bus).operations.len(), 0);
    }
}
#[test]
fn authorization_failure_preserves_application() {
    let h = clock();
    let mut c = Controller::new(CLIENT, 5);
    let mut bus = spi(Protocol::V2, Flash::new(Geometry::default(), 640));
    let mut buf = [0; 2048];
    h.run(c.start(&mut bus, &h, &mut buf)).unwrap();
    let raw = image(NEW, CODE.start);
    let data = Image::parse(&raw).unwrap();
    let mut job = request(&data, &[CODE, CONFIG]);
    job.change = Change::Configuration;
    let before = panel(&mut bus).commands.len();
    assert_eq!(
        h.run(c.flash(&mut bus, &h, &mut buf, &job)),
        Err(Invalid::Target.into())
    );
    job.change = Change::Firmware;
    job.target.part[0] ^= 1;
    assert_eq!(
        h.run(c.flash(&mut bus, &h, &mut buf, &job)),
        Err(Invalid::Target.into())
    );
    assert_eq!(panel(&mut bus).commands.len(), before);
    assert_eq!(c.state(), State::Running);
}
#[test]
fn acknowledge_readback_and_boot_failures() {
    for fault in [
        FlashFault::Build,
        FlashFault::Customer,
        FlashFault::Verify,
        FlashFault::Busy,
    ] {
        let h = clock();
        let mut c = Controller::new(CLIENT, 5);
        let mut target = Flash::new(Geometry::default(), 640);
        target.inject(fault);
        let mut bus = spi(Protocol::V2, target);
        let mut buf = [0; 2048];
        h.run(c.start(&mut bus, &h, &mut buf)).unwrap();
        let raw = image(NEW, CODE.start);
        let data = Image::parse(&raw).unwrap();
        let job = request(&data, &[CODE, CONFIG]);
        let err = h
            .run_within(ms(2000), c.flash(&mut bus, &h, &mut buf, &job))
            .unwrap()
            .unwrap_err();
        match fault {
            FlashFault::Build | FlashFault::Customer => assert_eq!(err, Fault::Identity.into()),
            FlashFault::Verify => assert_eq!(err, Fault::Verify(64).into()),
            FlashFault::Busy => assert!(matches!(
                err,
                Error::Timeout {
                    waiting_for: Wait::Boot,
                    ..
                }
            )),
        }
        assert_eq!(c.state(), State::Failed);
    }
}
#[test]
fn lost_program_rejection_is_never_replayed() {
    for cmd in [4, 0x11, 0x12, 0x13, 0x1f] {
        let h = clock();
        let mut c = Controller::new(CLIENT, 5);
        let mut bus = spi(Protocol::V2, Flash::new(Geometry::default(), 640));
        let mut buf = [0; 2048];
        h.run(c.start(&mut bus, &h, &mut buf)).unwrap();
        panel(&mut bus).inject(Injection::Reject(cmd));
        let raw = image(NEW, CODE.start);
        let data = Image::parse(&raw).unwrap();
        let job = request(&data, &[CODE, CONFIG]);
        let err = h.run(c.flash(&mut bus, &h, &mut buf, &job)).unwrap_err();
        assert_eq!(err, Fault::Status(9).into());
        assert_eq!(
            panel(&mut bus)
                .commands
                .iter()
                .filter(|(code, _)| *code == cmd)
                .count(),
            1
        );
        assert_eq!(c.state(), State::Failed);
    }
}

#[test]
fn cancelled_after_erase() {
    let h = clock();
    let mut c = Controller::new(CLIENT, 5);
    let mut bus = spi(Protocol::V1, Flash::new(Geometry::default(), 640));
    let mut buf = [0; 2048];
    h.run(c.start(&mut bus, &h, &mut buf)).unwrap();
    let raw = image(NEW, CODE.start);
    let data = Image::parse(&raw).unwrap();
    let job = request(&data, &[CODE, CONFIG]);
    assert_eq!(
        h.run_within(ms(300), c.flash(&mut bus, &h, &mut buf, &job)),
        None
    );
    assert_eq!(c.state(), State::Handoff);
    assert_eq!(flash(&mut bus).operations, [Operation::Erase(64..192)]);
    assert_eq!(
        h.run(c.flash(&mut bus, &h, &mut buf, &job)),
        Err(Invalid::State.into())
    );
    assert_eq!(
        h.run(c.report(&mut bus, &h, &mut buf)),
        Err(Invalid::State.into())
    );
}

#[test]
fn send() {
    let raw = image(NEW, CODE.start);
    let data = Image::parse(&raw).unwrap();
    let job = request(&data, &[CODE, CONFIG]);
    let mut bus = exynos_usi::Controller::new(ZeroMmio, exynos_usi_model::SPI_CONFIG).unwrap();
    let mut c = Controller::new(CLIENT, 5);
    let mut buf = [0; 2048];
    let f = c.flash(&mut bus, &NopHal, &mut buf, &job);
    assert_send(&f);
    println!("flash {}", size_of_val(&f));
}

proptest! {
    #[test]
    fn changed_crc_fails(i in 56..148usize,bit in 0..8u8){
        let mut bytes=image(NEW,CODE.start);
        bytes[i]^=1<<bit;
        prop_assert_eq!(Image::parse(&bytes).unwrap_err(),Error::Invalid(Invalid::Checksum));
    }
    #[test]
    fn arbitrary_boot(bytes in any::<[u8;32]>()){
        if let Ok(boot)=Boot::parse(&bytes){
            prop_assert!(boot.block>0&&boot.page>0&&boot.page%boot.block==0);
        }
    }
}

mod download {
    use super::*;
    use i2c_model::{SimI2c, TargetBus as Bus};
    use syna_tcm::{Unsupported, host};
    use syna_tcm_model::host::{Fault as RmiFault, ModelConfig as RmiConfig, Rmi};
    use touch::power::{Error as Failure, Session};
    use touch_power::Controller as Controls;
    use touch_power_model::{Bank, ModelConfig as Levels, Supply, Votes, config};
    fn firmware() -> Vec<u8> {
        let mut raw = image(NEW, 0);
        raw[24..40].fill(0);
        raw[24..36].copy_from_slice(b"F35_APP_CODE");
        // Shorten APP_CONFIG by one byte to exercise padding.
        raw.remove(247);
        raw[16..20].copy_from_slice(&247u32.to_le_bytes());
        raw[176..180].copy_from_slice(&63u32.to_le_bytes());
        let crc = !hw::crc32::le(!0, &raw[184..247]);
        raw[180..184].copy_from_slice(&crc.to_le_bytes());
        raw
    }
    fn service(
        fault: Option<RmiFault>,
        revision: u8,
        high: bool,
    ) -> (Result<syna_tcm::Info, Error>, SimI2c) {
        let h = clock();
        let cfg = RmiConfig {
            panel: ModelConfig::new(Protocol::V1),
            revision,
            display: true,
        };
        let mut rmi = Rmi::new(cfg);
        if let Some(f) = fault {
            rmi.inject(f);
        }
        let mut bus = SimI2c::new(Bus::new().with(legacy::CLIENT.addr, rmi));
        let raw = firmware();
        let data = Image::parse(&raw).unwrap();
        let job = host::Request {
            loader: legacy::CLIENT,
            part: cfg.panel.part,
            image: &data,
            timing: host::Timing {
                startup: Bound::new(ms(10), ms(1)),
                status: Bound::new(ms(10), ms(1)),
                retries: 1,
            },
        };
        let mut packet = [0; 11];
        let mut c = Controller::i2c(legacy::CLIENT, &mut packet, 6).unwrap();
        let mut session = Session::new();
        let mut wiring = config();
        wiring.reset.as_mut().unwrap().settle = host::SETTLE;
        let mut controls = Controls::new(wiring).unwrap();
        let mut pins = Bank::new(Levels { high });
        let mut supplies = [Supply(1), Supply(2)];
        let mut votes = Votes::default();
        let mut port = controls
            .port(
                &mut pins,
                &mut supplies,
                &mut votes,
                Bank::select,
                async || Ok(()),
            )
            .unwrap();
        h.run(session.prepare(&h, &mut port)).unwrap();
        let mut buf = vec![0; job.workspace().unwrap()];
        assert_eq!(buf.len(), 2048 + 66);
        assert_eq!(
            h.run(c.download(&mut bus, &h, &mut port, &mut buf[..2048], &job)),
            Err(Failure::Panel(Invalid::Buffer.into()))
        );
        let result = h
            .run_within(ms(200), c.download(&mut bus, &h, &mut port, &mut buf, &job))
            .unwrap()
            .map_err(|e| {
                let Failure::Panel(error) = e else { panic!() };
                error
            });
        if result.is_ok() {
            assert_eq!(c.state(), State::Running);
        }
        h.run(session.stop(&h, &mut port)).unwrap();
        (result, bus)
    }
    fn rmi(bus: &mut SimI2c) -> &mut Rmi {
        bus.bus.target_mut(legacy::CLIENT.addr).unwrap()
    }
    #[test]
    fn pmem_and_both_config_versions() {
        for version in [0, 1] {
            let (info, mut bus) = service(None, version, false);
            let info = info.unwrap();
            assert_eq!((info.build, info.config), (NEW, ID));
            let sensor = rmi(&mut bus);
            assert_eq!(sensor.program, [0x37; 92]);
            let download = sensor.device.panel.host.as_ref().unwrap();
            assert_eq!(download.app.len(), 64);
            assert_eq!(download.app[63], 0);
            assert_eq!(download.display, [0x77; 64]);
            assert!(sensor.device.continuations > 8);
        }
    }
    #[test]
    fn capabilities_and_request_required() {
        for (fault, expected) in [
            (RmiFault::NoRequest, Fault::Status(0).into()),
            (RmiFault::Unsupported, Unsupported::Loader.into()),
        ] {
            let (result, mut bus) = service(Some(fault), 0, false);
            assert_eq!(result, Err(expected));
            assert_eq!(rmi(&mut bus).program.len(), 0);
        }
    }
    #[test]
    fn status_and_startup_bounds() {
        let (result, mut bus) = service(Some(RmiFault::Retry), 0, false);
        assert_eq!(result, Err(Fault::Status(15).into()));
        assert_eq!(
            rmi(&mut bus)
                .device
                .panel
                .commands
                .iter()
                .filter(|(cmd, _)| *cmd == 0x30)
                .count(),
            2
        );
        assert_eq!(service(None, 2, false).0, Err(Unsupported::Loader.into()));
        assert!(matches!(
            service(None, 1, true).0,
            Err(Error::Timeout {
                waiting_for: Wait::Download,
                ..
            })
        ));
        assert!(matches!(
            service(Some(RmiFault::NoStatus), 1, false).0,
            Err(Error::Timeout {
                waiting_for: Wait::Configuration,
                ..
            })
        ));
    }
    use hw::Bound;
}
