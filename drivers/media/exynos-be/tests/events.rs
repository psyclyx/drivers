//! The command queue is the sole IRQ reader. The LWIS broker receives
//! already acknowledged events through a client-side subscription filter.
mod common;
use common::*;
use exynos_be::{Block, Input, Job, Layout, Masks, Output, Stage, mcfp, rgbp, yuvp};
use exynos_be_model::{Fault, ModelConfig};
use google_lwis::zuma::be_core;
use hw::time::us;
use lwis::{Broker, Control, EventId, Source, Tracker};
use pablo_cmdq::regs as q;

#[test]
fn all_nine_banks_match_the_published_status_clear_and_event_numbers() {
    // linux: zuma-isp-event-info.dtsi, be_core-event-info.
    for (first, enable, status, clear) in [
        (
            0x804,
            q::INT_REQ_INT0_ENABLE,
            q::INT_REQ_INT0_STATUS,
            q::INT_REQ_INT0_CLEAR,
        ),
        (
            0x814,
            q::INT_REQ_INT1_ENABLE,
            q::INT_REQ_INT1_STATUS,
            q::INT_REQ_INT1_CLEAR,
        ),
        (
            0x4f4,
            q::CMDQ_INT_ENABLE,
            q::CMDQ_INT_STATUS,
            q::CMDQ_INT_CLEAR,
        ),
    ] {
        assert_eq!(
            [enable.offset, status.offset, clear.offset],
            [first, first + 4, first + 8]
        );
    }
    for (i, block) in [Block::Rgbp, Block::Mcfp, Block::Yuvp]
        .into_iter()
        .enumerate()
    {
        let s = world_with(ModelConfig {
            interrupts: Layout::Lwis,
            ..ModelConfig::new(block)
        });
        let mut c = host::<0>(&s, 0, true);
        let enabled = c.config().interrupts.enabled(block);
        let groups = &be_core::GROUPS[3 * i..3 * i + 3];
        let bits = [
            enabled.pipeline,
            enabled.auxiliary,
            u32::from(enabled.command),
        ];
        for (bank, group) in groups.iter().enumerate() {
            assert_eq!(group.bits(), bits[bank]);
            for bit in 0..32 {
                let code = 32 * (3 * i + bank) as u32 + u32::from(bit);
                assert_eq!(
                    group.event(17, 0, bit),
                    (bits[bank] & (1 << bit) != 0).then_some(EventId::irq(17, code))
                );
            }
        }
        s.with_device(|m, _| {
            assert_eq!(m.word(q::INT_REQ_INT0_ENABLE), bits[0]);
            assert_eq!(m.word(q::INT_REQ_INT1_ENABLE), bits[1]);
            assert_eq!(m.word(q::CMDQ_INT_ENABLE), bits[2]);
            assert_eq!(
                m.word(q::AUTO_IGNORE_INTERRUPT_ENABLE),
                u32::from(block != Block::Mcfp)
            );
            assert_eq!(
                m.word(q::AUTO_IGNORE_PREADY_ENABLE),
                u32::from(block == Block::Yuvp)
            );
            assert_eq!(
                m.word(q::DEBUG_CLOCK_ENABLE),
                u32::from(block == Block::Yuvp)
            );
            m.inject(Fault::Interrupt(Masks {
                pipeline: u32::MAX,
                auxiliary: u32::MAX,
                command: u8::MAX,
            }));
        });
        // Check the active bank masks directly, then reset with no pending job.
        let reader = c.irq_handle();
        assert_eq!(reader.take_irq().unwrap().unwrap().events, enabled);
        assert_eq!(reader.take_irq().unwrap(), None);
        s.run(c.stop(&s)).unwrap();
    }
}

struct Subscription(Option<EventId>);
impl Source for Subscription {
    type Error = core::convert::Infallible;
    fn set_enabled(&mut self, id: EventId, enable: bool) -> Result<(), Self::Error> {
        if enable {
            self.0 = Some(id);
        } else {
            assert_eq!(self.0.take(), Some(id));
        }
        Ok(())
    }
}

#[test]
fn live_frames_deliver_one_shot_wakes_without_competing_for_status_registers() {
    let mut filter = Subscription(None);
    for (block, group) in [
        (Block::Rgbp, be_core::RGBP_INT0),
        (Block::Mcfp, be_core::MCFP_INT0),
        (Block::Yuvp, be_core::YUVP_INT0),
    ] {
        let end = group.event(23, 0, 1).unwrap();
        let mut events = [Tracker::new(end)];
        let mut broker = Broker::new(23, &mut events).unwrap();
        broker
            .set(&mut filter, end, 4, Control::QUEUE | Control::ONCE)
            .unwrap();
        let s = world_with(ModelConfig {
            interrupts: Layout::Lwis,
            ..ModelConfig::new(block)
        });
        let mut c = host::<0>(&s, 0, false);
        let irq = c.irq_handle();
        let rgb = rgbp::Frame::new(square(), rgbp::Order::Grbg, Output::Live);
        let mcf = mcfp::Frame::new(square(), Input::Live);
        let yuv = yuvp::Frame::new(square(), Input::Live, Output::Live);
        let stage = match block {
            Block::Rgbp => Stage::Rgbp(&rgb),
            Block::Mcfp => Stage::Mcfp(&mcf),
            Block::Yuvp => Stage::Yuvp(&yuv),
        };
        let ticket = c.submit(&s, Job::new(37, stage)).unwrap();
        s.advance(us(80));
        assert_eq!(irq.take_irq().unwrap(), None);
        feed(&s, square(), 11);
        s.advance(us(4));
        let started = irq.take_irq().unwrap().unwrap();
        assert_ne!(started.events.pipeline & q::FRAME_START, 0);
        assert_eq!(c.on_irq(&s, started), Ok(None));
        s.advance(us(80));
        let finished = irq.take_irq().unwrap().unwrap();
        assert!(!s.irq_asserted());
        let done = c.on_irq(&s, finished).unwrap().unwrap();
        assert_eq!(done.ticket, ticket);
        let bit = (finished.events.pipeline & q::FRAME_END).trailing_zeros() as u8;
        let id = group.event(23, 0, bit).unwrap();
        assert_eq!(filter.0, Some(id));
        let wake = broker.emit(&mut filter, id, s.now(), false).unwrap();
        assert!(wake.queued(4));
        assert_eq!(wake.event.counter, 1);
        assert_eq!(wake.event.id, end);
        assert!(!broker.enabled(id).unwrap());
        assert_eq!(filter.0, None);
    }
}

#[test]
fn layout_switch_preserves_common_errors_and_filters_reserved_holes() {
    let raw = Masks {
        pipeline: 1 << 27,
        auxiliary: 1 << 25,
        command: 0x80,
    };
    let direct = Layout::Samsung.decode(Block::Mcfp, raw);
    let lwis = Layout::Lwis.decode(Block::Mcfp, raw);
    assert!(direct.link_error && lwis.link_error);
    assert_eq!(lwis.observed.auxiliary, 0);
    assert_eq!(lwis.observed.command, 0);
    assert_eq!(direct.observed, raw);
    assert_eq!(lwis.faults.pipeline, 1 << 27);
    assert_eq!(direct.faults.command, 0x80);
}
