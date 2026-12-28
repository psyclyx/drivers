//! The phone's clocks as the clock controller crate describes them.
use qcom_cc::{Block, tree::Kind};
use qcom_mmrm::{Client, Domain, Ledger, Platform, Priority, Row};
/// Rates of one accounted clock and the level each needs.
pub(crate) fn rates(row: Row) -> Vec<(u32, u16)> {
    let block = match row.domain {
        Domain::Camera => Block::CanoeCamcc,
        Domain::Vision => Block::CanoeEvacc,
        Domain::Display => Block::CanoeDispcc,
        Domain::Video => Block::CanoeVideocc,
    };
    let clock = block.clock(row.id).unwrap();
    let Kind::Root(root) = clock.kind else {
        panic!("{} is no root", clock.name)
    };
    let level = |hz| clock.limits.select(hz).unwrap();
    root.rates.iter().map(|f| (f.hz, level(f.hz))).collect()
}
/// Everything registered, in the order of the rows.
pub(crate) fn all(platform: &'static Platform, priority: Priority) -> (Ledger, Vec<Client>) {
    let mut ledger = Ledger::new(platform);
    let ids = platform.rows.iter().map(|&row| {
        ledger
            .register(row.domain, row.id, priority, &rates(row), None)
            .unwrap()
    });
    let ids = ids.collect();
    (ledger, ids)
}
