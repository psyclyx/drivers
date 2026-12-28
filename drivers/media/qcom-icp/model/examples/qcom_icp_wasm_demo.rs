//! Boot both ICPs and run one frame on each.
use hw::{DmaBuffer, Window};
use qcom_icp::{Class, Controller, Core, Event, Timeouts, Windows, queue};
use qcom_icp_model::{IcpModel, ModelConfig, WATCHDOG};
use sim::{DMA_BASE, Sim};

fn main() {
    for core in [Core::Ipe, Core::Ofe] {
        let s = Sim::new(IcpModel::new(core, ModelConfig::default()), DMA_BASE);
        let window = |base| Window::new(s.mmio(), base);
        let mut c = Controller::<_, _, _, 2, 4>::new(
            window(0),
            window(WATCHDOG),
            s.alloc(queue::SIZE, 4096),
            core,
            Windows::oneplus_15(core),
            Timeouts::LINUX,
        )
        .unwrap();
        s.run(c.start(&s)).unwrap();
        let id = c.open(&s, Class::RealTime).unwrap();
        s.run(c.settle(&s, id, |_| {})).unwrap();
        assert!(c.set_io(&s, id, s.alloc(64, 64)).is_ok());
        s.run(c.settle(&s, id, |_| {})).unwrap();
        let (source, target) = (s.alloc(256, 64), s.alloc(256, 64));
        let mut frame = s.alloc(64, 64);
        for (i, v) in [source.bus_addr().0 as u32, target.bus_addr().0 as u32, 256]
            .into_iter()
            .enumerate()
        {
            frame.write_u32_le(4 * i, v);
        }
        assert!(c.submit(&s, id, 1, frame).is_ok());
        // The answer to the abort comes after the frame.
        c.abort(&s, id).unwrap();
        let mut done = None;
        s.run(c.settle(&s, id, |e| {
            if let Event::Returned { status, .. } = e {
                done = Some(status);
            }
        }))
        .unwrap();
        assert!(done.unwrap().is_ok() && target.read_u8(0) == 0xff);
        println!("qcom-icp {core:?} finished a frame");
    }
}
