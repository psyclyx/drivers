//! Real CCI command RAM, bus target and removal at every register access.
//! The adapter uses CPU FIFO accesses only.

use camera_ctrl::{Config, Gate, Register, Width};
use camera_ctrl::{Controller, Error, Result};
use camera_ctrl_model::{CameraModel, ModelConfig};
use hw::{Mmio, time::ms};
use i2c::Addr;
use probe::{Faulty, Removal, audit};
use qcom_cci::{Config as HostConfig, Controller as Host, Master::M0, Speed, Timing, regs::CCI};
use qcom_cci_model::{CciModel, ModelConfig as HostModel};
use sim::{DMA_BASE, Sim};
const ADDR: Addr = Addr::new(0x32);
const CFG: Config<Addr> = Config::new(ADDR, Width::U16, Width::U8);
const fn gate(offset: u32) -> Gate {
    let reg = Register::new(offset, Width::U8);
    Gate {
        enable: reg.set(1),
        release: reg.set(0),
    }
}
const STREAM: Gate = gate(0x310);
const HOLD: Gate = gate(0x320);

use camera_ctrl::{Actuator, Addressing, Buffers, Command, Frame, Identity, Motor, Page};
const WIDE: Register = Register::new(0x201, Width::U16);
const FRAME: Frame<'static> = Frame {
    id: 8,
    hold: Some(HOLD),
    commands: &[Command::Write(WIDE.set(0x3322)), Command::Read(WIDE)],
};

fn bus_error(e: qcom_cci::Error) -> Error {
    assert_eq!(e, qcom_cci::Error::Gone);
    Error::Gone
}

async fn path<M: Mmio>(s: &Sim<CciModel>, m: M) -> Result<()> {
    let input = 37_500_000;
    let cfg = HostConfig::new(input, [Timing::linux(input, Speed::Fast), None]);
    let mut host = Host::new(m, cfg).map_err(bus_error)?;
    host.start(s).await.map_err(bus_error)?;
    let mut bus = host.port(M0);

    let mut cfg = CFG;
    cfg.identity = Some(Identity {
        reg: cfg.reg(0),
        mask: 0xf0,
        expected: 2,
    });
    let mut c = Controller::new(cfg)?;
    c.start(&mut bus, s).await?;
    let setup = [Command::WriteBatch {
        offset: 0x300,
        bytes: &[3, 2, 1],
        addressing: Addressing::Linear,
    }];
    c.execute(
        &mut bus,
        s,
        &setup,
        Buffers {
            output: &mut [],
            scratch: &mut [0; 5],
        },
    )
    .await?;
    let page = Page {
        target: None,
        select: None,
        gate: Some(HOLD),
        ready: None,
        offset: 0x300,
        len: 3,
    };
    let mut out = [0; 4];
    c.read_pages(&mut bus, s, &[page], &mut out).await?;
    assert_eq!(&out[..3], &[3, 2, 1]);
    c.stream_on(&mut bus, s, STREAM).await?;
    c.apply_frame(
        &mut bus,
        s,
        FRAME,
        Buffers {
            output: &mut out,
            scratch: &mut [],
        },
    )
    .await?;
    assert_eq!(&out[..2], &[0x33, 0x22]);
    c.stream_off(&mut bus, s).await?;
    c.stop(&mut bus, s).await?;

    host.stop(s).await.map_err(bus_error)
}

fn run(k: u64) -> u64 {
    let mut model = CciModel::new(HostModel::default());

    let mut camera = CameraModel::new(ModelConfig::default());
    camera.load(0, &[0x23]);
    model.bus_mut(M0).attach(ADDR, camera);

    let s = Sim::new(model, DMA_BASE);
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(1000), path(&s, regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, CCI).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, CCI).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}

#[test]
fn clean_path() {
    assert!(run(u64::MAX) > 300);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("camera_ctrl over CCI removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let size = core::mem::size_of_val(&f);
        drop(f);
        size
    }
    let input = 37_500_000;
    let cfg = HostConfig::new(input, [Timing::linux(input, Speed::Fast), None]);
    let mut host = Host::new(ZeroMmio, cfg).unwrap();
    let mut bus = host.port(M0);
    let h = NopHal::new();
    let mut c = Controller::new(CFG).unwrap();
    let mut a = Actuator::new(CFG, Motor::AK7375).unwrap();
    let sizes = [
        measured(c.start(&mut bus, &h)),
        measured(c.execute(&mut bus, &h, &[], Buffers::empty())),
        measured(c.apply_frame(&mut bus, &h, FRAME, Buffers::empty())),
        measured(c.read_pages(&mut bus, &h, &[], &mut [])),
        measured(c.stop(&mut bus, &h)),
        measured(a.move_to(&mut bus, &h, 42)),
        measured(a.stop(&mut bus, &h)),
    ];
    eprintln!("camera_ctrl future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
