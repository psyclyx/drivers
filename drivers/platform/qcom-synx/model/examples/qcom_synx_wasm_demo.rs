//! The camera and the video unit end two fences, and the processors that
//! wait hear of it. Then the vision unit crashes.
use qcom_synx::{Core, Table, status};
use qcom_synx_model::{Firmware, Region, STRIDE};

fn main() {
    let region = Region::phone(1);
    let mut t = Table::new(region.clone(), STRIDE).expect("the phone's region");
    t.start();
    let (camera, video) = (
        Firmware::new(&region, Core::Icp),
        Firmware::new(&region, Core::Iris),
    );
    let a = camera.create();
    let a = t.import(a).expect("the camera has made it");
    let b = t.create(0).expect("room");
    video.import(b.number(), true);
    let both = t.merge(&[a, b], 0).expect("two fences");
    assert_eq!(t.wait(both), Ok(None));
    camera.signal(a.number(), status::SUCCESS);
    assert_eq!(region.told(), []);
    video.signal(b.number(), status::SUCCESS);
    let told = region.told();
    assert_eq!(told, [(Core::Apps, both.number(), status::SUCCESS)]);
    println!("both ended, and the message says {told:x?}");

    let vision = Firmware::new(&region, Core::Eva);
    let c = t.create(0).expect("room");
    vision.import(c.number(), true);
    assert_eq!(t.wait(c), Ok(None));
    region.crash(Core::Eva);
    t.recover(Core::Eva, |_| ()).expect("its locks are free");
    assert_eq!(t.status(c), Ok(Some(status::CRASHED)));
    println!("the vision unit crashed, and its fence ended");
    for h in [a, b, both, c] {
        t.release(h).expect("held");
    }
    camera.release(a.number());
    video.release(b.number());
    assert_eq!(region.taken(), []);
    assert_eq!(region.wrong(), [] as [String; 0]);
}
