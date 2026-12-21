//! Video commands share the line schedule with buffered timing changes.
use dsi::{Client, Flags, Traffic, ty};
use dsi_model::{CLIENT, LINK};
use hw::DmaBuffer;
use probe::query;
use qcom_dsi::{
    Config, Controller, Error, Invalid,
    pll::Clocks,
    regs::{
        CMD_DMA_SW_TRIGGER, DMA_CMD_LENGTH, DMA_SCHEDULE_CTRL, TIMING_DB_MODE, VIDEO_MODE_TOTAL,
    },
};
use qcom_dsi_model::Host;
use sim::{DMA_BASE, Sim};

const CFG: Config = Config::new(LINK, 12, 8);
const BUSY: Error = Error::Invalid(Invalid::Busy);

#[test]
fn latch_and_read() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let mapping = s.alloc(256, 8);
    let addr = mapping.bus_addr();
    let mut c = Controller::with_dma(s.mmio(), CFG, mapping, s.clone()).unwrap();
    let slow = LINK.with_vfp_refresh(30).unwrap();
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    assert_eq!(c.mode_set(&s, slow), Err(Error::Invalid(Invalid::State)));
    s.run(CLIENT.brightness(&mut c, &s, 0xabcd)).unwrap();
    c.stream(&s, true).unwrap();
    c.interrupts(true).unwrap();
    s.with_device(|d, _| d.vblank());
    assert_eq!(c.mode_set(&s, slow), Err(BUSY));
    assert!(c.take_irq().unwrap().unwrap().video);
    c.mode_set(&s, slow).unwrap();
    assert_eq!(c.config().link, slow);
    assert!(c.timing_pending());
    assert_eq!(c.mode_set(&s, LINK), Err(BUSY));
    assert_eq!(s.run(CLIENT.brightness(&mut c, &s, 1)), Err(BUSY));
    assert_eq!(c.take_irq(), Ok(None));
    s.with_device(|d, _| {
        assert_eq!(d.get(TIMING_DB_MODE), 1);
        assert_eq!(d.active_total() >> 16, 524);
        assert_eq!(d.get(VIDEO_MODE_TOTAL) >> 16, 1049);
        d.vblank();
        assert_eq!(d.active_total() >> 16, 1049);
    });
    assert!(s.irq_asserted());
    assert!(c.take_irq().unwrap().unwrap().video);
    assert!(!c.timing_pending());
    assert!(!s.irq_asserted());
    c.set_schedule_line(24);
    let mut data = [0; 2];
    assert_eq!(s.run(CLIENT.read(&mut c, &s, 0x52, &mut data)), Ok(2));
    assert_eq!(data, [0xab, 0xcd]);
    s.with_device(|d, _| {
        assert_eq!(d.get(DMA_CMD_LENGTH), 8);
        assert_eq!(d.get(DMA_SCHEDULE_CTRL), (1 << 28) | 0x218);
        assert_eq!(d.get(TIMING_DB_MODE), 0);
        let log = &d.link.bus.log;
        assert_eq!(log.len(), 3);
        assert_eq!(log[1].kind, ty::MAX_RETURN);
        assert_eq!(log[1].data, [2, 0]);
        assert!(!log[1].flags.ack && !log[1].flags.last);
        assert_eq!(log[2].kind, ty::DCS_READ);
        assert!(log[2].flags.ack && log[2].flags.last);
    });
    c.mode_set(&s, LINK).unwrap();
    s.with_device(|d, _| d.vblank());
    c.take_irq().unwrap();
    // Shorter front porch restores the first line on both DMA paths.
    s.run(CLIENT.pps(&mut c, &s, &[0; 128])).unwrap();
    s.with_device(|d, _| assert_eq!(d.get(DMA_SCHEDULE_CTRL), (1 << 28) | 0x201));
    s.run(CLIENT.write(&mut c, &s, &[0x28])).unwrap();
    s.with_device(|d, _| assert_eq!(d.get(DMA_SCHEDULE_CTRL), (1 << 28) | 0x201));
    c.stream(&s, false).unwrap();
    s.run(CLIENT.write(&mut c, &s, &[0x10])).unwrap();
    s.with_device(|d, _| assert_eq!(d.get(DMA_SCHEDULE_CTRL), 0));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.into_parts().1.bus_addr(), addr);
}

#[test]
fn restrict_live_changes() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), CFG).unwrap();
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    c.stream(&s, true).unwrap();
    let t = s.records().len();
    for i in 0..6 {
        let mut next = LINK;
        match i {
            0 => next.lanes = 3,
            1 => next.traffic = Traffic::Command,
            2 => next.mode.hsync_start += 1,
            3 => next.mode.vsync_start += 1,
            4 => next.mode.vsync_end += 1,
            _ => next.mode.clock_khz += 1,
        }
        assert_eq!(c.mode_set(&s, next), Err(Error::Invalid(Invalid::Timing)));
    }
    assert_eq!(s.records().len(), t);
    let next = LINK.with_vfp_refresh(30).unwrap();
    c.mode_set(&s, next).unwrap();
    c.stream(&s, false).unwrap();
    assert!(!c.timing_pending());
    s.with_device(|d, _| {
        assert_eq!(d.get(TIMING_DB_MODE), 0);
        assert_eq!(d.active_total() >> 16, 1049);
    });
}

#[test]
fn video_and_dsc_clocks() {
    let mut link = LINK;
    let rate = Clocks::video(&link, None).unwrap();
    assert_eq!(rate.pixel, 33_264_000);
    assert_eq!(rate.bit, 199_584_000);
    rate.plan().unwrap();
    link.compression = Some(dsc::Config {
        geometry: dsc::Geometry {
            width: 800,
            height: 480,
            slice_width: 400,
            slice_height: 40,
        },
        profile: dsc::Profile::Rgb444,
        version: dsc::Version::V1_1,
        id: 0,
    });
    let reduced = Clocks::video(&link, None).unwrap();
    assert_eq!(reduced.pixel, (1056 - 800 + 267) * 525 * 60);
    assert_eq!(reduced.bit, reduced.pixel * 6);
    reduced.plan().unwrap();
    let forced = Clocks::video(&link, Some(120_000_000)).unwrap();
    assert_eq!(forced.pixel, 20_000_000);
    assert_eq!(forced.bit, 120_000_000);
    assert_eq!(
        Clocks::video(&link, Some(120_000_001)),
        Err(Error::Invalid(Invalid::Rate))
    );
    link.traffic = Traffic::Command;
    assert_eq!(
        Clocks::video(&link, None),
        Err(Error::Invalid(Invalid::Rate))
    );
}

const MORE: Client = Client {
    flags: Flags {
        last: false,
        ..Flags::LP
    },
    ..CLIENT
};

#[test]
fn buffered_descriptors() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), CFG).unwrap();
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    c.stream(&s, true).unwrap();
    let t = s.records().len();
    s.run(MORE.write(&mut c, &s, &[0x53, 1])).unwrap();
    s.run(MORE.write(&mut c, &s, &[0x51, 0x55, 0xaa])).unwrap();
    assert_eq!(c.pending_bytes(), 12);
    assert_eq!(c.mode_set(&s, LINK), Err(BUSY));
    assert_eq!(c.stream(&s, false), Err(BUSY));
    assert_eq!(s.run(c.drain(&s)), Err(BUSY));
    assert!(s.run(CLIENT.write(&mut c, &s, &[1; 61])).is_err());
    assert_eq!(c.pending_bytes(), 12);
    // Preflight failure left the batch in software.
    assert_eq!(s.records().len(), t);
    s.run(CLIENT.write(&mut c, &s, &[0x55, 2])).unwrap();
    assert_eq!(c.pending_bytes(), 0);
    s.run(c.flush(&s)).unwrap();
    let trace = s.records();
    assert_eq!(
        query::count_writes(&trace[t..], CMD_DMA_SW_TRIGGER.offset),
        1
    );
    s.with_device(|host, _| {
        let log = &host.link.bus.log;
        assert_eq!(host.get(DMA_CMD_LENGTH), 16);
        assert_eq!(log.len(), 3);
        assert_eq!(log[0].data, [0x53, 1]);
        assert_eq!(log[1].data, [0x51, 0x55, 0xaa]);
        assert_eq!(log[2].data, [0x55, 2]);
        assert!(log[..2].iter().all(|m| m.flags == MORE.flags));
        assert_eq!(log[2].flags, CLIENT.flags);
    });
    s.run(MORE.write(&mut c, &s, &[0x53, 0])).unwrap();
    s.run(c.flush(&s)).unwrap();
    s.with_device(|d, _| assert!(d.link.bus.log[3].flags.last));
    s.run(MORE.write(&mut c, &s, &[0x10])).unwrap();
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.pending_bytes(), 0);
    s.with_device(|d, _| assert_eq!(d.link.bus.log.len(), 4));
}

#[test]
fn batch_boundaries() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut c = Controller::with_dma(s.mmio(), CFG, s.alloc(256, 8), s.clone()).unwrap();
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    let t = s.records().len();
    s.run(MORE.write(&mut c, &s, &[0xa0; 55])).unwrap();
    s.run(MORE.write(&mut c, &s, &[0x29])).unwrap();
    assert_eq!(c.pending_bytes(), 0);
    s.run(MORE.write(&mut c, &s, &[0xa1; 56])).unwrap();
    s.run(MORE.write(&mut c, &s, &[0xa2; 3])).unwrap();
    assert_eq!(c.pending_bytes(), 8);
    for flags in [
        Flags::HS,
        Flags {
            ack: true,
            ..MORE.flags
        },
    ] {
        s.run(Client { flags, ..CLIENT }.write(&mut c, &s, &[0x53, 0]))
            .unwrap();
        assert_eq!(c.pending_bytes(), 0);
        s.run(MORE.write(&mut c, &s, &[0x51, 3, 9])).unwrap();
    }
    s.run(CLIENT.pps(&mut c, &s, &[0x13; 128])).unwrap();
    s.run(MORE.write(&mut c, &s, &[0x51, 0xab, 0xcd])).unwrap();
    let mut bytes = [0; 2];
    assert_eq!(s.run(CLIENT.read(&mut c, &s, 0x52, &mut bytes)), Ok(2));
    assert_eq!(bytes, [0xab, 0xcd]);
    let trace = s.records();
    assert!(
        query::writes(&trace[t..], DMA_CMD_LENGTH.offset)
            .map(|pair| pair.1)
            .eq([64, 60, 8, 4, 8, 4, 8, 132, 8, 8])
    );
    s.with_device(|host, _| {
        let log = &host.link.bus.log;
        assert!(!log[0].flags.last && log[1..10].iter().all(|m| m.flags.last));
        assert!(!log[4].flags.lp);
        assert!(log[6].flags.ack);
    });
}
