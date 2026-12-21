//! Full bring-up and transfer sequence with and without removal.
mod common;
use common::*;

use core::mem::size_of_val;
use hw::{
    Mmio, NopHal,
    testing::{ZeroMmio, assert_send},
    time::ms,
};
use i2c::{
    Client, I2c, Msg,
    batch::{Sequencer, Write},
};
use probe::{
    audit,
    fault::{Faulty, Removal},
};
use qcom_cci::{
    Controller, Error,
    Master::{M0, M1},
    Result,
    regs::CCI,
};

const BATCH: [Write<'static>; 2] = [
    Write {
        data: &[3, 7, 12],
        delay_us: 4,
    },
    Write {
        data: &[6, 9, 14],
        delay_us: 0,
    },
];

async fn path<M: Mmio>(s: &S, regs: M) -> Result<()> {
    let mut c = Controller::new(regs, cfg())?;
    c.start(s).await?;
    let tx = [5, 8, 3, 9, 4, 2, 3, 8, 1, 5, 8, 8];
    c.port(M0).transfer(s, &mut [Msg::write(ADDR, &tx)]).await?;
    let mut long = [0; 301];
    Client::new(ADDR)
        .write_read(&mut c.port(M0), s, &[5], &mut long)
        .await?;
    Client::new(ADDR)
        .write_read(&mut c.port(M1), s, &[0], &mut long)
        .await?;
    c.port(M0).batch(s, ADDR, &BATCH, None).await?;
    c.recover(s, M0).await?;
    c.stop(s).await
}

#[test]
fn full_run_uses_no_dma() {
    let s = world();
    s.run(path(&s, s.mmio())).unwrap();
    let t = s.records();
    assert_eq!(audit::fences(&t, CCI).collect::<Vec<_>>(), []);
    assert_eq!(audit::sync(&t, CCI).collect::<Vec<_>>(), []);
}

fn removed(k: u64) -> u64 {
    let s = world();
    let plan = Removal::after(k);
    let m = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(20), path(&s, m))
        .unwrap_or_else(|| panic!("hung after {k}"));
    match result {
        Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
        Err(Error::Gone) if k != u64::MAX => (),
        Err(e) => panic!("CCI failed after {k} with {e:?}"),
    }
    plan.accesses()
}

#[test]
fn surprise_removal() {
    let count = removed(u64::MAX);
    assert!(count > 200);
    eprintln!("CCI removal sweep over {count} accesses");
    for k in 0..=count {
        removed(k);
    }
}

#[test]
fn controller_futures_are_send_and_bounded() {
    let mut c = Controller::new(ZeroMmio, cfg()).unwrap();
    let h = NopHal::new();
    let start = c.start(&h);
    assert_send(&start);
    let start_size = size_of_val(&start);
    drop(start);
    let mut port = c.port(M0);
    let mut data = [0; 16];
    let mut msgs = [Msg::write(ADDR, &[0]), Msg::read(ADDR, &mut data)];
    let transfer = port.transfer(&h, &mut msgs);
    assert_send(&transfer);
    let xfer_size = size_of_val(&transfer);
    drop(transfer);
    let batch = port.batch(&h, ADDR, &BATCH, None);
    assert_send(&batch);
    let batch_size = size_of_val(&batch);
    drop(batch);
    let stop = c.stop(&h);
    assert_send(&stop);
    let stop_size = size_of_val(&stop);
    eprintln!("CCI start {start_size}, transfer {xfer_size}, batch {batch_size}, stop {stop_size}");
    assert!(start_size.max(xfer_size).max(batch_size).max(stop_size) < 4096);
}
