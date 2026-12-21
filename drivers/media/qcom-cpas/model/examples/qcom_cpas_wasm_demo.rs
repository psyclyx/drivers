//! Request traffic, configure CPAS, handle a slave error and quiesce.
use hw::Window;
use qcom_cpas::{Bandwidth, Config, Controller, Merge, Node, Path, Policy, Votes};
use qcom_cpas_model::{CpasModel, Fault, ModelConfig, TOP_BASE};
use sim::{DMA_BASE, Sim};

fn main() {
    let mut votes = Votes::new(
        [
            Node::Leaf {
                client: 0,
                parent: 1,
                factor: 0,
            },
            Node::Port {
                merge: Merge::Sum,
                factor: 1,
                peak: true,
            },
        ],
        Policy::LINUX,
    )
    .unwrap();
    let path = Path {
        node: 0,
        rate: Bandwidth {
            camera: 12_000_000,
            average: 0,
            peak: 16_000_000,
        },
    };
    let change = votes.change(0, Some(1), &[path]).unwrap();
    assert_eq!(change.after().ports().next().unwrap().1.average, 12_000_000);
    change.commit();
    let s = Sim::new(CpasModel::new(ModelConfig::default()), DMA_BASE);
    let mut c =
        Controller::new(Window::new(s.mmio(), TOP_BASE), s.mmio(), Config::default()).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.inject(Fault::Slave([1, 0, 0, 7, 0x2345, 1, 0, 0])));
    assert_eq!(c.poll(&s).unwrap().slave.unwrap().address(), 0x1_0000_2345);
    s.run(c.stop(&s)).unwrap();
    votes.change(0, None, &[]).unwrap().commit();
    assert_eq!(votes.plan().clients(), 0);
    println!(
        "qcom-cpas acknowledged {} slave error and quiesced",
        c.errors()
    );
}
