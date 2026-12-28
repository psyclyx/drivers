//! Optional validation of external command tables. No data is built into
//! the driver and no external files are needed by the default test suite.
use dsi_model::{CHANNEL, LINK};
use mdss_panel::{Cabc, Config, Controller};
use mdss_panel_model::{Chip, Glass, POWER, batch, bus, hs, lp};
use qcom_dsi_model::Host;
use sim::{DMA_BASE, Sim};

#[test]
fn external_tables() {
    let Some(dirs) = std::env::var_os("MDSS_PANEL_TABLES") else {
        return;
    };
    for path in std::env::split_paths(&dirs) {
        let read = |key: &str| std::fs::read(path.join(key)).expect("missing MDSS command file");
        let on = read("on-command");
        let off = read("off-command");
        if path.join("paged-5aa5").exists() {
            paged(&path, &on, &off);
            continue;
        }
        let cabc = ["off", "ui", "still-image", "video"].map(|name| {
            let file = format!("cabc-{name}-command");
            (read(&file), path.join(file).with_extension("hs").exists())
        });
        let (chip, before, after) = if path.join("ili-read-on-command").exists() {
            (
                Chip::Ili7807s,
                read("ili-read-on-command"),
                read("ili-read-off-command"),
            )
        } else {
            (Chip::Nt36672c, vec![], vec![])
        };
        let mut cfg = Config::new(lp(&on), lp(&off));
        cfg.read_on = hs(&before);
        cfg.read_off = hs(&after);
        cfg.cabc = cabc
            .each_ref()
            .map(|(bytes, high)| if *high { hs(bytes) } else { lp(bytes) });
        cfg.checks = &[POWER];
        let mut c = Controller::new(&cfg).unwrap();
        let s = Sim::new(Host::new(bus(chip)), DMA_BASE);
        let mut host =
            qcom_dsi::Controller::new(s.mmio(), qcom_dsi::Config::new(LINK, 12, 8)).unwrap();
        s.run(host.stop(&s)).unwrap();
        host.start(&s).unwrap();
        c.prepared(&s);
        s.run(c.enable(&mut host, &s)).unwrap();
        host.stream(&s, true).unwrap();
        s.run(c.post_enable(&mut host, &s)).unwrap();
        for mode in [Cabc::Ui, Cabc::Still, Cabc::Video, Cabc::Off] {
            s.run(c.cabc(&mut host, &s, mode)).unwrap();
            assert_eq!(host.pending_bytes(), 0);
            s.with_device(|d, _| {
                let msg = d.link.bus.log.last().unwrap();
                assert_eq!(msg.flags.lp, cfg.cabc[mode as usize].lp);
                assert!(msg.flags.last);
            });
            s.run(c.check(&mut host, &s)).unwrap();
        }
        s.run(c.pre_disable(&mut host, &s)).unwrap();
        host.stream(&s, false).unwrap();
        s.run(c.disable(&mut host, &s)).unwrap();
        s.with_device(|m, _| {
            let g = m.link.bus.target::<Glass>(CHANNEL).unwrap();
            assert!(!g.panel.display && g.panel.sleeping);
            assert!(g.vendor.len() > 1);
            println!(
                "{chip:?}, {} initialization packets, {} total",
                cfg.on.validate().unwrap(),
                m.link.bus.log.len()
            );
        });
    }
}

/// A command-mode panel with batch flags. Every other `*-command` file of
/// the directory is sent while the panel runs.
fn paged(path: &std::path::Path, on: &[u8], off: &[u8]) {
    let mut cfg = Config::new(batch(on), batch(off));
    cfg.checks = &[POWER];
    let mut c = Controller::new(&cfg).unwrap();
    let s = Sim::new(sim::FlatRegs::new(0), DMA_BASE);
    let mut b = bus(Chip::Paged5aa5);
    c.prepared(&s);
    s.go(c.enable(&mut b, &s)).unwrap();
    s.go(c.post_enable(&mut b, &s)).unwrap();
    let mut sent = 0;
    for file in std::fs::read_dir(path).unwrap() {
        let file = file.unwrap().path();
        let name = file.file_name().unwrap().to_str().unwrap();
        if !name.ends_with("-command") || matches!(name, "on-command" | "off-command") {
            continue;
        }
        let data = std::fs::read(&file).unwrap();
        s.go(c.apply(&mut b, &s, batch(&data)))
            .unwrap_or_else(|e| panic!("{name} {e}"));
        sent += 1;
    }
    // Page programs for status reads leave another page selected.
    let page = std::fs::read(path.join("qcom_mdss-dsi-default-switch-page-command")).unwrap();
    s.go(c.apply(&mut b, &s, batch(&page))).unwrap();
    let g = b.target::<Glass>(CHANNEL).unwrap();
    assert!(g.panel.display && !g.panel.sleeping);
    println!(
        "{} initialization packets, {sent} programs",
        cfg.on.validate().unwrap()
    );
    s.go(c.disable(&mut b, &s)).unwrap();
    assert!(b.target::<Glass>(CHANNEL).unwrap().panel.sleeping);
}

/// Every future ends within a minute of virtual time.
trait Bounded {
    fn go<F: Future>(&self, f: F) -> F::Output;
}
impl<D: sim::Device> Bounded for Sim<D> {
    fn go<F: Future>(&self, f: F) -> F::Output {
        self.run_within(core::time::Duration::from_secs(60), f)
            .expect("bounded")
    }
}
