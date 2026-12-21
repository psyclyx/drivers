//! Exercise every handoff and teardown boundary with a removal fault.
mod common;
use bolero::{
    Bank, Channel, Controller, Echo, Error, Family, Input, Output, Result,
    regs::{BOLERO, MUX},
};
use bolero_model::{MUX_BASE, Model, ModelConfig, Supply, windows};
use common::{config, hp, mic, playback};
use hw::{regmap::lookup, time::ms};
use lpass_clock::Manager;
use probe::{Faulty, Record, Removal, audit};
use sim::{DMA_BASE, Sim};
fn run(plan: &Removal, remove: Option<usize>) -> (Sim<Model>, usize, Result<()>) {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let mut supply = Supply::new(
        &s,
        lpass_clock_model::ModelConfig {
            remove,
            ..Default::default()
        },
    );
    let mut manager = Manager::<1>::new();
    let mut slot = manager.port(&mut supply, 0).unwrap();
    let io = Faulty::new(s.mmio(), plan);
    let mut codec = Controller::new(windows(&io), config()).unwrap();
    let mut output = playback(Output::Left(hp()));
    output.rate = 44_100;
    let mut cap = mic(Bank::Tx, 2, Input::SoundWire(0));
    cap.hold = true;
    let result = s
        .run_within(ms(20), async {
            codec.start(&mut slot, &s).await?;
            codec.capture_link(&mut slot, &s, Some(Bank::Va)).await?;
            codec
                .receive_link(&mut slot, &s, Some(Family::Native))
                .await?;
            codec.play(&s, output)?;
            codec.set_gsm_mode(true)?;
            assert!(codec.gsm_mode()?);
            codec.protect(Channel::Left, true, Some(6))?;
            codec.mute(Channel::Left, false)?;
            codec.echo(Echo::Tx1, Some(Channel::Left))?;
            codec.record(&mut slot, &s, cap).await?;
            s.advance(ms(1));
            codec.advance(&s)?;
            codec.acknowledge_hold(&s, 1)?;
            s.advance(ms(1));
            codec.advance(&s)?;
            codec.stop_recording(&mut slot, &s, cap.path).await?;
            codec.echo(Echo::Tx1, None)?;
            codec.stop_playing(&s, Channel::Left)?;
            codec.capture_link(&mut slot, &s, None).await?;
            codec.receive_link(&mut slot, &s, None).await?;
            codec.suspend(&mut slot, &s).await?;
            codec.resume(&mut slot, &s).await?;
            codec.stop(&mut slot, &s).await
        })
        .expect("transition hung");
    let gates = supply.provider.requests.len();
    (s, gates, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, gates, result) = run(&plan, None);
    result.unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.unpowered, 0);
        assert_eq!(m.glitches, 0);
    });
    let mut regs = Vec::new();
    let mut mux = Vec::new();
    for mut item in s.records() {
        if let Record::Mmio(io) = &mut item.record {
            if io.offset >= MUX_BASE {
                io.offset -= MUX_BASE;
                assert!(lookup(MUX, io.offset).is_some());
                mux.push(item);
                continue;
            }
            assert!(
                lookup(BOLERO, io.offset).is_some(),
                "offset {:#x}",
                io.offset
            );
        }
        regs.push(item);
    }
    assert_eq!(mux.len(), 4);
    for (trace, map) in [(regs, BOLERO), (mux, MUX)] {
        assert_eq!(audit::sync(&trace, map).count(), 0);
        assert_eq!(audit::fences(&trace, map).count(), 0);
    }
    let accesses = plan.accesses();
    println!("{accesses} MMIO accesses and {gates} clock gates");
    assert!(accesses > 180 && gates > 10);
    for k in 0..=accesses {
        let removal = Removal::after(k);
        match run(&removal, None).2 {
            Err(e) => assert_eq!(e, Error::Gone, "MMIO k={k}"),
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "MMIO k={k}"),
        }
    }
    for k in 0..gates {
        let (_, n, res) = run(&Removal::after(u64::MAX), Some(k));
        assert_eq!(res, Err(Error::Gone), "clock k={k}");
        assert_eq!(n, k + 1);
    }
}
