//! Authentication, virtual queues, power collapse and runtime policies.
mod common;
use common::{bring_up, close, open, stop, work, world};
use gcip_runtime::Domain;
use google_edgetpu::{Line, State, regs, wire::Rate};
use google_edgetpu_model::space;
use gs_ssmt::Field;
use gsa::Ownership;
use hw::{Window, time::us};

#[test]
fn secure_start_routes_and_user_irq() {
    let sim = world();
    let (mut owner, mut p) = bring_up(&sim);
    assert_eq!(owner.state(), State::Running);
    assert_eq!(owner.ownership(), Ownership::Running);
    assert_eq!(owner.firmware().unwrap().change, 202);
    assert_eq!(owner.versions(), Some([5, 2, 0, 0]));
    let local = owner.detected().unwrap();
    assert_eq!(local.initialized, 15);
    assert!(!local.resumed);
    let status = owner.snapshot(&sim).unwrap();
    assert_eq!(status.boot, 6);
    assert_eq!(status.states, [0x90; 4]);
    assert!(status.timestamp > 1 << 32);
    assert_eq!(
        owner
            .observed_rate(&Window::new(sim.mmio(), space::CMU))
            .unwrap(),
        Some(Rate::Minimum)
    );
    assert_eq!(owner.rate(), Some(226_000));
    assert!(p.power.attached(Domain::Firmware));
    let controller = open(&sim, &mut owner, &mut p, 2);
    assert!(p.power.attached(Domain::Client(2)));
    sim.with_device(|m, _| {
        assert_eq!(m.starts(), 1);
        assert_eq!(m.violation(), None);
        assert_eq!(m.ports(), [0x3001; 2]);
        assert_eq!(m.register(regs::LPM_IMEM_OPS.at(3, 4)), 0x2126_1101);
        assert_eq!(m.register(regs::PSM1_SEQ_ADDR), 197);
        assert_eq!(m.control.allocation(2), Some(5));
        for bank in &m.routes {
            assert_eq!(bank.word(Field::ReadVid, 2), Some(2));
            assert_eq!(bank.word(Field::WriteVid, 1), Some(0));
        }
    });
    let ticket = owner.submit(&sim, controller, work()).unwrap();
    sim.advance(us(25));
    let irq = owner.irq_handle(Line::User);
    let snap = irq.take_irq().unwrap().unwrap();
    assert_eq!(snap.line, Line::User);
    assert!(owner.on_irq(snap).unwrap());
    let done = owner.poll(&sim).unwrap().unwrap();
    assert_eq!(done.client, controller);
    assert_eq!(done.ticket, ticket);
    assert!(!done.fenced);
    assert_eq!(owner.outstanding(), 0);
    close(&sim, &mut owner, &mut p, controller);
    stop(&sim, &mut owner, &mut p);
    assert_eq!(owner.state(), State::Stopped);
    assert_eq!(owner.ownership(), Ownership::Free);
}

use common::{cfg, ports, setup, world_with};
use gcip::kci::{self, Opcode};
use gcip_mailbox_model::{Faults as QueueFaults, Operation};
use google_edgetpu::{Boot, Controller, Error, Fault, Invalid, Policy, Registers, Silicon};
use google_edgetpu_model::{
    ModelConfig,
    fixture::{self, Options},
};
use hw::ByteSource;

#[test]
fn top_and_separate_mailbox_windows_cover_corrected_and_gated_silicon() {
    for gated in [false, true] {
        let sim = world_with(ModelConfig {
            gated,
            initialized: 0b1010,
            needs_patch: false,
            ..ModelConfig::default()
        });
        let at = |off| Window::new(sim.mmio(), off);
        let share = at(space::SYSREG);
        let banks = [at(space::LEFT), at(space::RIGHT)];
        let regs = if gated {
            Registers::split(
                at(space::EXTERNAL),
                at(space::CONTROL),
                at(space::USER),
                share,
                banks,
                0,
            )
        } else {
            Registers::from_top(at(0), share, banks, 0)
        }
        .unwrap();
        let config = google_edgetpu::Config {
            silicon: Silicon::Native,
            ..cfg()
        };
        let options = Options {
            telemetry: 1,
            hardware: false,
            peers: 0,
        };
        let (buffers, file) = fixture::buffers::<12>(&sim, &config, options);
        let mut owner = Controller::<_, _, 12, 2>::new(regs, buffers, config).unwrap();
        let mut p = ports(&sim);
        let image = file.parse().unwrap();
        sim.run(owner.start(&sim, &mut p.services(), &Boot::new(&image)))
            .unwrap();
        let detected = owner.detected().unwrap();
        assert_eq!(detected.resumed, gated);
        assert_eq!(detected.initialized, if gated { 0 } else { 5 });
        assert_eq!(
            owner.hardware_trace(&sim, &mut [0; 1]),
            Err(Invalid::Config.into())
        );
        sim.with_device(|m, _| {
            assert_eq!(m.register(regs::LPM_IMEM_OPS.at(3, 4)), 0);
            assert_eq!(
                m.register(regs::TOP_CLOCK_GATE_CONTROL_CSR),
                if gated { 0 } else { 3 }
            );
        });
        sim.run(owner.stop(&sim, &mut p.services())).unwrap();
        p.end(&sim);
    }
}

#[test]
fn power_loss_preserves_grants_and_replays_successful_policy() {
    let sim = world();
    let (mut controller, file, mut p) = setup(&sim);
    let image = file.parse().unwrap();
    let mut boot = Boot::new(&image);
    let properties = [0xa1; 256];
    boot.properties = Some(&properties);
    boot.tracing = Some(1);
    sim.run(controller.start(&sim, &mut p.services(), &boot))
        .unwrap();
    let client = open(&sim, &mut controller, &mut p, 2);
    assert_eq!(
        sim.run(controller.suspend(&sim, &mut p.services())),
        Err(Invalid::Busy.into())
    );
    sim.run(controller.rate_floor(&sim, &mut p.power, Rate::SubLow as u32))
        .unwrap();
    for policy in [
        Policy::Frequency {
            min: 455_000,
            max: 845_000,
        },
        Policy::Thermal(true),
        Policy::Throttling(3),
        Policy::BlockBus(true),
        Policy::Mitigation([Some(35), None, None, None, None, None, None]),
        Policy::Mitigation([None, None, None, None, None, Some(128), None]),
    ] {
        sim.run(controller.policy(&sim, &mut p.power, policy))
            .unwrap();
    }
    assert_eq!(
        sim.run(controller.policy(&sim, &mut p.power, Policy::Tracing(4))),
        Ok(4)
    );
    sim.run(controller.pause(&sim, &mut p.power, client))
        .unwrap();
    assert_eq!(
        controller.submit(&sim, client, work()),
        Err(Invalid::Client.into())
    );
    sim.run(controller.suspend(&sim, &mut p.services()))
        .unwrap();
    assert_eq!(controller.state(), State::Suspended);
    assert_eq!(controller.ownership(), Ownership::Loaded);
    assert!(!controller.active(client).unwrap());
    assert!(p.power.idle());
    assert_eq!(controller.next_heartbeat(), None);
    sim.run(controller.wake(&sim, &mut p.services())).unwrap();
    assert_eq!(controller.rate(), Some(712_000));
    assert!(controller.detected().unwrap().resumed);
    sim.run(controller.resume(&sim, &mut p.power, client))
        .unwrap();
    let ticket = controller.submit(&sim, client, work()).unwrap();
    assert_eq!(sim.run(controller.wait(&sim)).unwrap().ticket, ticket);
    sim.with_device(|m, _| {
        assert_eq!(m.starts(), 2);
        assert_eq!(m.gsa.log.iter().filter(|e| e.0 == 50).count(), 1);
        let list = m.control.commands();
        let count = |op| {
            list.iter()
                .filter(|v| v.operation == Operation::Control(op))
                .count()
        };
        for op in [
            Opcode::Properties,
            Opcode::Thermal,
            Opcode::Frequency,
            Opcode::Throttling,
            Opcode::Allocate,
        ] {
            assert_eq!(count(op), 2);
        }
        // One temporary block pair and the explicit block on both boots.
        assert_eq!(count(Opcode::BusControl), 4);
        assert_eq!(count(Opcode::Mitigation), 3);
        let last = |op| {
            list.iter()
                .rfind(|v| v.operation == Operation::Control(op))
                .unwrap()
        };
        assert_eq!(last(Opcode::Tracing).raw.u32_at(28), 4);
        assert_eq!(last(Opcode::Properties).data, properties);
        assert_eq!(last(Opcode::Allocate).data[6], 0);
        let profile = &last(Opcode::Mitigation).data;
        assert_eq!(profile.u32_at(4), 35);
        assert_eq!(profile.u32_at(24), 128);
    });
    close(&sim, &mut controller, &mut p, client);
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn heartbeat_switches_periods_at_first_and_last_active_client() {
    let sim = world();
    let (mut controller, mut p) = bring_up(&sim);
    let mut out = [0; 4096];
    assert_eq!(controller.next_heartbeat(), Some(sim.now() + us(800)));
    assert!(
        sim.run(controller.heartbeat(&sim, &mut p.power, &mut out))
            .unwrap()
            .is_none()
    );
    let a = open(&sim, &mut controller, &mut p, 1);
    let due = controller.next_heartbeat();
    assert_eq!(due, Some(sim.now() + us(200)));
    let b = open(&sim, &mut controller, &mut p, 2);
    close(&sim, &mut controller, &mut p, b);
    assert_eq!(controller.next_heartbeat(), due);
    sim.advance(us(200));
    let report = sim
        .run(controller.heartbeat(&sim, &mut p.power, &mut out))
        .unwrap()
        .unwrap();
    assert_eq!(report.version(), 3);
    assert_eq!(report.metrics().count(), 1);
    assert_eq!(controller.next_heartbeat(), Some(sim.now() + us(200)));
    close(&sim, &mut controller, &mut p, a);
    assert_eq!(controller.next_heartbeat(), Some(sim.now() + us(800)));
    sim.advance(us(800));
    sim.with_device(|m, _| {
        m.control.inject(QueueFaults {
            reject: Some((Opcode::Usage, 12)),
            ..QueueFaults::default()
        });
    });
    assert!(matches!(
        sim.run(controller.heartbeat(&sim, &mut p.power, &mut out)),
        Err(Error::Device(Fault::Status(12)))
    ));
    assert_eq!(controller.next_heartbeat(), Some(sim.now() + us(800)));
    assert_eq!(controller.state(), State::Running);
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn queue_telemetry_instances_and_separate_hardware_trace() {
    let sim = world();
    let (mut controller, mut p) = bring_up(&sim);
    let layout = controller.layout().unwrap();
    let [first, trace] = layout.rings(0).unwrap();
    let [second, other] = layout.rings(1).unwrap();
    sim.with_device(|m, cx| {
        assert_eq!(m.control.mapping(Opcode::Log), Some(first));
        assert_eq!(m.control.mapping(Opcode::Trace), Some(trace));
        for (index, seg) in [first, trace, second, other].into_iter().enumerate() {
            assert_eq!(cx.read_u32_le(seg.addr.offset(4)), 4096);
            assert_eq!(seg.addr.0, first.addr.0 + index as u64 * 4096);
        }
        cx.write(second.addr.offset(128), &[1, 0, 4, 0]);
        cx.write(second.addr.offset(142), b"unit");
        cx.write_u32_le(second.addr.offset(64), 18);
        cx.write(other.addr.offset(128), b"stream");
        cx.write_u32_le(other.addr.offset(64), 6);
        let hw = m.control.mapping(Opcode::HardwareTrace).unwrap().addr;
        cx.write(hw.offset(128), b"deep");
        cx.write_u32_le(hw.offset(64), 4);
    });
    let mut out = [0; 4];
    assert!(controller.log(&sim, 0, &mut out).unwrap().is_none());
    assert_eq!(
        controller.log(&sim, 1, &mut out).unwrap().unwrap().length,
        4
    );
    assert_eq!(out, *b"unit");
    assert_eq!(controller.trace(&sim, 1, &mut out).unwrap(), 4);
    assert_eq!(out, *b"stre");
    assert_eq!(controller.trace(&sim, 1, &mut out).unwrap(), 2);
    assert_eq!(&out[..2], b"am");
    assert_eq!(controller.hardware_trace(&sim, &mut out).unwrap(), 4);
    assert_eq!(out, *b"deep");
    assert_eq!(
        controller.trace(&sim, 2, &mut out),
        Err(Invalid::Config.into())
    );
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn combined_qos_vote_and_telemetry_event_acknowledged() {
    let sim = world();
    let (mut controller, mut p) = bring_up(&sim);
    for (index, (code, argument, value)) in
        [(3, 1, (725 << 16) | 0x334), (3, 0, u32::MAX), (4, 5, 0)]
            .into_iter()
            .enumerate()
    {
        sim.with_device(|m, cx| {
            m.control.reverse(
                cx,
                kci::Response {
                    sequence: kci::REVERSE | (index as u64 + 1),
                    code,
                    argument,
                    value,
                },
            );
        });
        let irq = controller
            .irq_handle(Line::Control)
            .take_irq()
            .unwrap()
            .unwrap();
        assert!(controller.on_irq(irq).unwrap());
        assert!(controller.service(&sim, &mut p.power).unwrap());
        sim.advance(us(30));
    }
    assert_eq!(p.power.events()[0].votes.unwrap().interconnect, 725_000);
    assert!(p.power.events()[0].votes.unwrap().scenario);
    assert_eq!(p.power.votes().memory, 820_000);
    assert!(!p.power.votes().scenario);
    assert_eq!(controller.take_logs(), 5);
    assert_eq!(controller.take_logs(), 0);
    assert_eq!(controller.take_auxiliary(), [0; 2]);
    sim.with_device(|m, _| {
        assert_eq!(
            m.control
                .commands()
                .iter()
                .filter(|v| v.operation == Operation::Control(Opcode::ReverseAck))
                .count(),
            2 // Rio acknowledges both QoS votes. Telemetry has no reply.
        );
    });
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn declined_optional_telemetry_is_recorded_and_control_remains_usable() {
    let sim = world();
    sim.with_device(|m, _| {
        m.control.inject(QueueFaults {
            reject: Some((Opcode::HardwareTrace, 12)),
            ..QueueFaults::default()
        });
    });
    let (mut controller, mut p) = bring_up(&sim);
    assert_eq!(
        controller.last_error(),
        Some(Error::Device(Fault::Status(12)))
    );
    assert_eq!(
        sim.run(controller.policy(&sim, &mut p.power, Policy::Frequency { min: 300, max: 200 })),
        Err(Invalid::Config.into())
    );
    assert_eq!(
        sim.run(controller.policy(&sim, &mut p.power, Policy::Tracing(3))),
        Ok(3)
    );
    stop(&sim, &mut controller, &mut p);
}
