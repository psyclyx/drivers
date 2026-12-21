//! PD input share calculations.
use charger::pd::Contract;
use qcom_smb5::{Allowance, Input, policy::Setting};
use usb_pd::power::{Draw, Offer, Request};
fn contract(offer: Offer, draw: Draw) -> Contract {
    Contract {
        offer,
        request: Request {
            position: 2,
            draw,
            usb: true,
            no_suspend: true,
            mismatch: false,
        },
    }
}
#[test]
fn battery_uses_upper_voltage_for_power_limit() {
    let offer = Offer::Battery {
        min: 5000,
        max: 10000,
        mw: 18000,
    };
    let c = contract(offer, Draw::Power(12750, 18000));
    assert_eq!(
        Setting::for_contract(c, 3000, false),
        Ok(Setting {
            allowance: Allowance::Continuous(4000),
            input: Input::Current(1250)
        })
    );
    assert_eq!(
        Setting::for_contract(c, 39, false).unwrap().input,
        Input::Suspend
    );
    assert!(
        Setting::for_contract(contract(offer, Draw::Power(20000, 20000)), 1500, false).is_err()
    );
}
#[test]
fn variable_and_adjustable_supplies_obey_range() {
    let offer = Offer::Variable {
        min: 8500,
        max: 10500,
        ma: 2500,
    };
    let c = contract(offer, Draw::Current(2410, 2500));
    assert_eq!(
        Setting::for_contract(c, 2500, false),
        Ok(Setting {
            allowance: Allowance::Continuous(7400),
            input: Input::Current(2400)
        })
    );
    assert_eq!(
        Setting::for_contract(c, 2500, true).unwrap().allowance,
        Allowance::Continuous(5000)
    );
    let high = Offer::Fixed {
        mv: 15000,
        ma: 3000,
        flags: 0,
    };
    assert!(Setting::for_contract(contract(high, c.request.draw), 2500, false).is_err());
    assert!(Setting::for_contract(c, 5001, false).is_err());
}
