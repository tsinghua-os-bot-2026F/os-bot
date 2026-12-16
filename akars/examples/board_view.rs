//! One unscaled luma plane per request. The host supplies backpressure over SSH.
use akars::camera::{CameraFrame, UsbCamera};
use akars::config::ChassisConfig;
use std::io::{self, Read, Write};

fn main() -> io::Result<()> {
    let mut camera = UsbCamera::open("/dev/cvi-usb-camera0")?;
    let info = camera.info();
    if (info.width, info.height) != (640, 360) {
        return Err(io::Error::other(format!(
            "unexpected frame size {}x{}",
            info.width, info.height
        )));
    }
    camera.prepare(&ChassisConfig::default())?;
    let mut frame = CameraFrame::default();
    for _ in 0..8 {
        camera.get_frame_into(&mut frame)?;
    }
    let mut input = io::stdin().lock();
    let mut output = io::stdout().lock();
    let mut request = [0u8];
    while input.read(&mut request)? == 1 && request == [b'F'] {
        camera.get_frame_into(&mut frame)?;
        output.write_all(b"Y640x360\n")?;
        output.write_all(&frame.pixels[..640 * 360])?;
        output.flush()?;
    }
    Ok(())
}
