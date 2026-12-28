//! Print the sleep records, the DDR modes and who kept the system awake.
use qcom_rpmh_stats::{Depth, Residency, Watch};
use qcom_rpmh_stats_model::{Mailbox, Model, stats, violators};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::new(), DMA_BASE);
    let mut aoss = Mailbox::new(&s);
    let mut counters = stats(s.mmio());
    let mut log = violators(s.mmio());
    s.run_within(hw::time::s(1), async {
        for depth in [Depth::Aosd, Depth::Cxsd, Depth::Ddr] {
            println!("{depth:?}: {:?}", counters.sleep(depth).unwrap());
        }
        counters.sync(&s, &mut aoss).await.unwrap();
        for r in counters.residency(&mut [Residency::default(); 20]).unwrap() {
            println!("{r:?}");
        }
        log.watch(&s, &mut aoss, Watch::Cxpc).await.unwrap();
        let mut votes = vec![0; 28];
        votes[9] = 1;
        s.with_device(|d, _| d.log([0x0acc, 0x0501_03e8], &[(8, votes)]));
        let head = log.log().unwrap().unwrap();
        let bits = log.blockers(&head).unwrap();
        for (i, name) in head.mode.names().iter().enumerate() {
            if bits >> i & 1 != 0 {
                println!("kept awake by {name}");
            }
        }
        assert_eq!(bits, 1 << 9);
    })
    .unwrap();
}
