//! Recovery when the owner cancelled a future, including MCQ before
//! and after hardware fetched its SQE.

mod common;
use common::*;
use hw::time::us;
use scsi::Command;
use ufs::{
    Error, Fault, IssueError, Queue, Wait,
    ctrl::Idn,
    wire::{
        desc::{attr_idn, query_opcode},
        upiu::{TaskRequest, tm_function},
    },
};
use ufs_model::{Executed, Fault as Inject, ModelConfig};

fn read(s: &S, c: &Ctrl, dev: &mut Dev, q: &mut impl Queue) -> ufs::Result<u32> {
    s.run(c.query_attr(
        s,
        dev,
        q,
        query_opcode::READ_ATTR,
        Idn::new(attr_idn::MAX_NUM_OF_RTT),
        0,
    ))
}
fn audit(s: &S) {
    let t = s.records();
    assert_eq!(
        probe::audit::fences(&t, ufs::regs::UFS).collect::<Vec<_>>(),
        []
    );
    assert_eq!(
        probe::audit::sync(&t, ufs::regs::UFS).collect::<Vec<_>>(),
        []
    );
}

#[test]
fn legacy_failed_clear_retains_both_data_and_device_slots() {
    let (s, c, mut q, mut dev, mut tasks, _) = ready(ModelConfig::default());
    s.with_device(|m, _| {
        m.inject(Inject::Hold);
        m.inject(Inject::ClearStuck);
    });
    let result = s.run(c.query_attr_retry(
        &s,
        &mut dev,
        &mut q,
        query_opcode::READ_ATTR,
        Idn::new(attr_idn::MAX_NUM_OF_RTT),
        0,
    ));
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::ClearTransfer { tag: 0 },
            ..
        })
    ));
    assert_eq!(dev.pending(), Some(q.dev_tag()));
    assert_eq!(
        read(&s, &c, &mut dev, &mut q),
        Err(Error::Device(Fault::Issue(IssueError::TagBusy)))
    );
    s.with_device(|m, _| m.clear_faults());
    s.run(c.clear_device_command(&s, &mut dev, &mut q)).unwrap();
    assert_eq!(dev.pending(), None);
    assert_eq!(read(&s, &c, &mut dev, &mut q), Ok(2));

    s.with_device(|m, _| {
        m.inject(Inject::Hold);
        m.inject(Inject::ClearStuck);
    });
    let t = q.reserve().unwrap();
    q.issue(&s, t, 0, &Command::test_unit_ready(), false, &[])
        .unwrap();
    s.advance(ms(1));
    assert!(matches!(
        s.run(q.clear(&s, c.timeouts(), t)),
        Err(Error::Timeout { .. })
    ));
    assert!(q.outstanding().contains(t));
    s.with_device(|m, _| m.clear_faults());
    s.run(c.abort_task(&s, &mut q, &mut tasks, t, &mut |_| {}))
        .unwrap();
    assert!(!q.outstanding().contains(t));
    audit(&s);
}

#[test]
fn cleanup_failure_cannot_release_a_task_management_dma_buffer() {
    let (s, c, _, _, mut tasks, _) = ready(ModelConfig {
        cmd_latency: ms(12),
        fdeviceinit_reads: 0,
        ..ModelConfig::default()
    });
    s.with_device(|m, _| m.inject(Inject::ClearStuck));
    let req = TaskRequest {
        lun: 0,
        task_tag: 0,
        function: tm_function::LOGICAL_RESET,
        target_tag: 0,
        param3: 0,
    };
    let slot = tasks.issue(&s, req).unwrap();
    assert!(matches!(
        s.run(tasks.clear(&s, c.timeouts(), slot)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(tasks.outstanding(), 1 << slot);
    s.advance(ms(5));
    assert_eq!(tasks.take(&s, slot).unwrap().0, 0);
    assert_eq!(tasks.outstanding(), 0);
    audit(&s);
}

#[test]
fn mcq_aborts_unfetched_entries_through_wrap_and_same_address_reuse() {
    let (s, c, mut qs, mut dev, mut tasks, _) = ready_mcq(
        ModelConfig {
            cmd_latency: ms(1),
            ..ModelConfig::mcq()
        },
        2,
        4,
    );
    let (q, other) = qs.split_first_mut().unwrap();
    s.with_device(|m, _| m.clear_executed());
    for _ in 0..7 {
        for _ in 0..2 {
            let t = q.reserve().unwrap();
            q.issue(&s, t, 0, &Command::test_unit_ready(), false, &[])
                .unwrap();
            let mut released = None;
            s.run(c.abort_task(&s, q, &mut tasks, t, &mut |r| released = Some(r.tag)))
                .unwrap();
            assert_eq!(released, Some(t));
            assert!(q.outstanding().is_empty());
        }
        assert!(
            s.run_within(us(20), c.read_unit_desc(&s, &mut dev, q, 0))
                .is_none()
        );
        assert_eq!(dev.pending(), Some(q.dev_tag()));
        let busy = Err(Error::Device(Fault::Issue(IssueError::TagBusy)));
        assert_eq!(read(&s, &c, &mut dev, &mut other[0]), busy);
        assert_eq!(
            s.run(c.clear_device_command(&s, &mut dev, &mut other[0])),
            Err(Error::Device(Fault::Issue(IssueError::TagOutOfRange)))
        );
        s.run(c.clear_device_command(&s, &mut dev, q)).unwrap();
        assert_eq!(dev.pending(), None);
        s.advance(ms(2));
        s.with_device(|m, _| assert_eq!(m.executed(), []));
    }
    assert_eq!(read(&s, &c, &mut dev, q), Ok(2));
    audit(&s);
}

#[test]
fn mcq_cleanup_aborted_cqe_cannot_complete_the_next_query() {
    for version in [0x400, 0x410] {
        let (s, c, mut qs, mut dev, _, _) = ready_mcq(
            ModelConfig {
                version,
                ..ModelConfig::mcq()
            },
            1,
            8,
        );
        let q = &mut qs[0];
        s.with_device(|m, _| {
            m.clear_executed();
            m.inject(Inject::Hold);
            m.inject(Inject::ClearStuck);
        });
        assert!(
            s.run_within(ms(1), c.read_unit_desc(&s, &mut dev, q, 0))
                .is_none()
        );
        assert!(matches!(
            s.run(c.clear_device_command(&s, &mut dev, q)),
            Err(Error::Timeout {
                waiting_for: Wait::SqRunState { .. },
                ..
            })
        ));
        assert_eq!(dev.pending(), Some(q.dev_tag()));
        s.with_device(|m, _| m.clear_faults());
        let t = q.reserve().unwrap();
        q.issue(&s, t, 0, &Command::test_unit_ready(), false, &[])
            .unwrap();
        s.advance(ms(1));
        s.run(c.clear_device_command(&s, &mut dev, q)).unwrap();
        assert_eq!(dev.pending(), None);
        assert_eq!(read(&s, &c, &mut dev, q), Ok(2));
        assert!(q.take(&s, t).unwrap().outcome(c.quirks()).is_good());
        s.with_device(|m, _| {
            assert_eq!(
                m.executed()
                    .iter()
                    .filter(|e| matches!(e, Executed::Query { .. }))
                    .count(),
                1
            );
        });
        audit(&s);
    }
}
