//! Register ordering and surprise removal at every MMIO boundary.
use coresight::Position;
use coresight_tmc::{Config, Controller, Error, Kind, Storage, regs::MAP};
use coresight_tmc_model::{Model, ModelConfig};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Path {
    Local,
    Flat,
    Scatter,
    Peer,
}
fn run(plan: &Removal, kind: Kind, path: Path) -> (Sim<Model>, Result<(), Error>) {
    let cfg = if kind == Kind::Etr && path != Path::Peer {
        ModelConfig::etr600()
    } else {
        ModelConfig::new(kind)
    };
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(5), async {
            let mut pages = [s.alloc(4096, 4096)];
            let mut data = [0; 32];
            if path == Path::Peer {
                let mut c = Controller::peer(m, Config::ZUMA, hw::Segment::new(DMA_BASE, 4096))?;
                c.start(&s).await?;
                s.with_device(|model, cx| model.offer(cx, &[1, 2, 3, 4]));
                c.stop(&s).await?;
            } else if kind == Kind::Etr {
                let storage = if path == Path::Scatter {
                    Storage::Scatter {
                        table: s.alloc(4096, 4096),
                        pages: &mut pages,
                    }
                } else {
                    Storage::Flat(s.alloc(128, 16))
                };
                let mut c = Controller::external(m, Config::CIRCULAR, storage)?;
                c.start(&s).await?;
                s.with_device(|model, cx| model.offer(cx, &[1, 2, 3, 4]));
                let pos = c.position()?;
                assert_eq!(pos.offset, 16);
                c.read_live(&s, Position { offset: 0, ..pos }, &mut data[..16])?;
                assert_eq!(data[0], 1);
                c.freeze(&s).await?;
                assert_eq!(c.drain(&s, &mut data)?, 16);
                c.stop(&s).await?;
            } else {
                let mut c = Controller::new(
                    m,
                    if kind == Kind::Etf {
                        Config::FIFO
                    } else {
                        Config::CIRCULAR
                    },
                );
                c.start(&s).await?;
                s.with_device(|model, cx| model.offer(cx, &[1, 2, 3, 4]));
                if kind == Kind::Etb {
                    c.freeze(&s).await?;
                    assert_eq!(c.drain(&s, &mut data)?, 16);
                }
                c.stop(&s).await?;
            }
            Ok(())
        })
        .expect("hung");
    (s, result)
}
fn sweep(kind: Kind, path: Path) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, kind, path);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, &MAP).count(), 0);
    assert_eq!(audit::sync(&trace, &MAP).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{kind:?} {path:?} {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, kind, path).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn sram() {
    sweep(Kind::Etb, Path::Local);
}
#[test]
fn fifo() {
    sweep(Kind::Etf, Path::Local);
}
#[test]
fn flat() {
    sweep(Kind::Etr, Path::Flat);
}
#[test]
fn scatter() {
    sweep(Kind::Etr, Path::Scatter);
}

#[test]
fn peer() {
    sweep(Kind::Etr, Path::Peer);
}
