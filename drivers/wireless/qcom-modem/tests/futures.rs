//! Movable service transactions with caller-owned buffers.
mod common;
use common::pair;
use hw::NopHal;
use qcom_modem::{cards, configs, messages, network};
use qcom_modem_model::{Cards, Configs, Messages, Network};
use qmi::{
    nas, pdc,
    radio::{Empty, Octets},
    uim,
};
fn ignore_network(_: network::Event<'_>) {}
fn ignore_cards(_: cards::Event<'_>) {}
fn ignore_messages(_: messages::Event<'_>) {}
fn ignore_configs(_: configs::Event<'_>) {}
#[test]
fn movable_futures() {
    let (_, mut c, mut p) = pair::<Network>();
    let mut events = ignore_network;
    {
        let f = c.execute(&mut p, &NopHal, nas::GetServing, Empty, &mut events);
        hw::testing::assert_send(&f);
        println!("serving {}", size_of_val(&f));
    }
    {
        let f = c.finish(&mut p, &NopHal, nas::GetServing, &mut events);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
    let (_, mut c, mut p) = pair::<Cards>();
    let mut events = ignore_cards;
    {
        let f = c.execute(&mut p, &NopHal, uim::GetCards, Empty, &mut events);
        hw::testing::assert_send(&f);
        println!("cards {}", size_of_val(&f));
    }
    {
        let f = c.finish_apdu(&mut p, &NopHal, &mut events);
        hw::testing::assert_send(&f);
        println!("finish_apdu {}", size_of_val(&f));
    }
    let (_, mut c, mut p) = pair::<Messages>();
    let mut events = ignore_messages;
    {
        let f = c.drain(&mut p, &NopHal, &mut events);
        hw::testing::assert_send(&f);
        println!("drain {}", size_of_val(&f));
    }
    let (_, mut c, mut p) = pair::<Configs>();
    let mut events = ignore_configs;
    let mut cursor = configs::Upload::new(
        pdc::Id {
            kind: pdc::SOFTWARE,
            id: Octets(b"mock"),
        },
        b"settings",
        4,
        7,
    )
    .unwrap();
    {
        let f = c.upload(&mut p, &NopHal, &mut cursor, &mut events);
        hw::testing::assert_send(&f);
        println!("upload {}", size_of_val(&f));
    }
}
