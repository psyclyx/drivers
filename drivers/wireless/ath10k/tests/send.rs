//! Send and stack footprint checks over stand-in memory and registers.
mod common;
use ath10k::{
    Controller,
    ce::Buffers,
    htt::{self, Format},
    target::INDEX_BYTES,
    wdi::{self, Offload},
    wmi::{Firmware, Request, Sleep},
};
use common::*;
use hw::{
    BusAddr, NopHal,
    dma::HostDma,
    testing::{ZeroMmio, assert_send},
};
fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}

#[test]
fn futures_are_send() {
    let mem = |n, bytes| HostDma::new(vec![0; bytes], BusAddr(n * 65536));
    let buffers = Buffers {
        pipes: core::array::from_fn(|i| mem(i as u64 + 1, 16384)),
        indices: mem(9, INDEX_BYTES),
    };
    let io = &mut Scratch::new();
    let mut ctl = Controller::new(ZeroMmio, buffers, config()).unwrap();
    let mut plane = htt::Data::<_, 2>::new(
        htt::Buffers {
            bank: mem(10, SETTINGS.tx_bytes()),
            pool: mem(11, SETTINGS.rx.bytes()),
            index: mem(12, 4),
        },
        SETTINGS,
    )
    .unwrap();
    let mut fw = Firmware::new(mem(13, 1024), Format::Native);
    measure(
        "start",
        ctl.start(
            &NopHal,
            &mut fw,
            &mut plane,
            &mut io.workspace(),
            |_| Ok(()),
        ),
    );
    measure("start_htc", ctl.start_htc(&NopHal, &mut io.rx));
    measure(
        "start_wmi",
        ctl.start_wmi(&NopHal, &mut fw, SETTINGS, &mut io.workspace(), |_| Ok(())),
    );
    measure(
        "start_htt",
        ctl.start_htt(&NopHal, &mut plane, &mut io.rx, |_| Ok(())),
    );
    measure("drain", ctl.drain(&NopHal));
    let mut owner = operational().2.management().unwrap();
    measure(
        "issue",
        owner.issue(
            &mut ctl,
            &NopHal,
            Request::Echo(1),
            &mut io.workspace(),
            |_| Ok(()),
        ),
    );
    measure(
        "finish",
        owner.finish(&mut ctl, &NopHal, &mut io.rx, |_| Ok(())),
    );
    measure(
        "suspend",
        owner.suspend(
            &mut ctl,
            &NopHal,
            Sleep::Wireless,
            &plane,
            &mut io.workspace(),
            |_| Ok(()),
        ),
    );
    measure(
        "resume",
        owner.resume(&mut ctl, &NopHal, &mut io.workspace(), |_| Ok(())),
    );
    let l = WDI.layout(SETTINGS).unwrap();
    let mut w = Offload::new(
        wdi::Buffers {
            tx: mem(14, l.tx),
            ce: mem(15, l.ce),
            rx: mem(16, l.rx),
            returns: mem(17, l.returns),
            indices: mem(18, wdi::INDICES),
            pool: mem(19, l.pool),
        },
        WDI,
        &plane,
    )
    .unwrap();
    measure(
        "bind",
        w.bind(&mut ctl, &NopHal, &plane, BELLS, &mut io.rx, |_| Ok(())),
    );
    measure(
        "enable",
        w.enable(&mut ctl, &NopHal, &mut io.rx, |_| Ok(())),
    );
    measure("pause", w.pause(&mut ctl, &NopHal, &mut io.rx, |_| Ok(())));
    measure(
        "issue_wdi",
        w.issue(&mut ctl, &NopHal, wdi::Request::Stats, &mut io.rx, |_| {
            Ok(())
        }),
    );
    measure(
        "finish_wdi",
        w.finish(&mut ctl, &NopHal, &mut io.rx, |_| Ok(())),
    );
}
