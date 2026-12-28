//! Clock and bandwidth of a panel over three frames.
use hw::time::ms;
use qcom_cesta::{Demand, Mode};
use qcom_cesta_model::{Bus, Model, Votes, bind};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let (mut v, mut votes) = (bind(s.mmio()), Votes::default());
    v.start(&s).unwrap();
    let mode = Mode::Command {
        interface: 1,
        sleep: true,
    };
    s.run_within(ms(50), async {
        v.hold(&s, &mut votes, 19_200_000).await.unwrap();
        for clock in [600_000_000, 337_000_000, 207_000_000] {
            let need = Demand::Frame {
                sum: clock / 2,
                clock,
                bandwidth: 4_000_000_000,
            };
            let f = v
                .begin(&s, &mut votes, &mut Bus(1), 1, mode, need)
                .await
                .unwrap()
                .unwrap();
            let now = s.now();
            s.with_device(|d, _| d.flush(now, &f));
            println!("frame {:#010x}: {:?}", f.word, votes.held(1).clock);
            if let Some(f) = v.complete(&s, &mut votes, &mut Bus(1), 1).await.unwrap() {
                let now = s.now();
                s.with_device(|d, _| d.flush(now, &f));
                println!("after {:#010x}: {:?}", f.word, votes.held(1).clock);
            }
        }
    })
    .unwrap();
}
