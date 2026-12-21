//! Shared channel, routing and timing invariants.
use crate::{Channels, Dai, Params, Port, Variant, regs};
use slimbus::{Data, Disconnect, Flow, Timing};

fn interface() -> Dai {
    match kani::any::<u8>() & 3 {
        0 => Dai::FmTx,
        1 => Dai::ScoTx,
        2 => Dai::ScoA2dpRx,
        _ => Dai::SplitA2dpRx,
    }
}
#[kani::proof]
#[kani::unwind(7)]
fn shared_channels() {
    let channels = Channels {
        rx: kani::any(),
        tx: kani::any(),
    };
    if channels.validate().is_ok() {
        let [a, b] = channels.rx;
        let [c, d, e] = channels.tx;
        assert!(a >= 128 && b >= 128 && c >= 128 && d >= 128 && e >= 128);
        assert!(
            a != b
                && a != c
                && a != d
                && a != e
                && b != c
                && b != d
                && b != e
                && c != d
                && c != e
                && d != e
        );
    }
}

#[kani::proof]
fn samples_and_direction() {
    let dai = interface();
    let params = Params {
        dai,
        rate: kani::any(),
        feedback: kani::any(),
    };
    if let Ok(format) = params.format() {
        assert_eq!(format.bits, 16);
        assert_eq!(format.data, Data::Undefined);
        assert!(dai.supports(format.rate));
        assert!(!params.feedback || params == Params::FEEDBACK);
        if params.fractional() {
            let sink = dai.flow() == Flow::Sink;
            assert_eq!(
                format.timing,
                if sink { Timing::Pushed } else { Timing::Pulled }
            );
            assert_eq!(params.disconnect() == Disconnect::First, sink);
        }
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn physical_ports() {
    let variant = Variant::for_soc(kani::any());
    let dai = interface();
    let ports = variant.ports(dai);
    assert_eq!(ports.len(), if dai == Dai::FmTx { 2 } else { 1 });
    for &port in ports {
        assert_eq!((port as u8) < 16, dai.flow() == Flow::Source);
        let setup = port.setup(Params::new(dai, kani::any()));
        assert_eq!(setup.enable.offset, setup.disable.offset);
        assert!((regs::RX_CFG..regs::TX_CFG + 16).contains(&setup.enable.offset));
        assert_eq!(setup.enable.value & 1, 1);
        assert_eq!(setup.disable.value & 1, 0);
        assert_eq!(
            setup.recovery.is_none(),
            matches!(port, Port::ScoRx | Port::SplitRx)
        );
    }
}
