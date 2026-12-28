//! WASI demo: list the levels of a CPU cluster and set the highest.
use hw::Mmio;
use qcom_cpucp::{Agent, Config, Perf, Sender};
use qcom_cpucp_model::{Model, REQUESTS, TX};
use scmi::perf::Level;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = s.mmio();
    let bell = Sender::new(m.window(TX));
    let mut perf = Perf::new(Agent::new(m.window(REQUESTS), bell, Config::CANOE_PDP));
    s.run(async {
        let info = perf.start(&s).await.expect("start");
        let d = perf.domain(&s, 0).await.expect("domain");
        let mut levels = [Level::default(); 64];
        let n = perf.levels(&s, &d, &mut levels).await.expect("levels");
        let top = levels[n - 1];
        perf.set(&s, &d, &top).await.expect("set");
        println!(
            "{} domains, {n} levels, now {} MHz",
            info.domains,
            d.info.hz(&top) / 1_000_000
        );
    });
}
