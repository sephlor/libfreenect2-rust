use std::error::Error;

use libfreenect2_rust::{Kinect, list_kinects};

fn main() -> Result<(), Box<dyn Error>> {
    env_logger::Builder::new()
        .filter_level(log::LevelFilter::Info)
        .filter_module("nusb", log::LevelFilter::Info)
        .parse_env(env_logger::Env::default())
        .init();

    for k in list_kinects()? {
        println!("found:    {}", k.serial());
    }

    let kinect = Kinect::open_default()?;
    println!("serial:   {}", kinect.serial().unwrap_or("unknown"));
    println!("firmware: {}", kinect.firmware().unwrap_or("unknown"));
    println!(
        "color camera params: {:?}",
        kinect.color_camera_params().unwrap()
    );
    println!("IR camera params: {:?}", kinect.ir_camera_params().unwrap());

    kinect.close()?;
    Ok(())
}
