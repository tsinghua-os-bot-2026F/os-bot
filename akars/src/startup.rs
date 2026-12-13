//! One-shot camera and TPU initialization for hunt.
use akars::camera::UsbCamera;
use akars::tpu::{open_model, YoloModel};
use std::path::Path;
use std::thread;
use std::time::Instant;

pub(super) fn open_vision(device: &str, path: &Path) -> Result<(UsbCamera, YoloModel), String> {
    let (camera, model) = load_pair(
        || UsbCamera::open(device).map_err(|e| format!("[camera] failed to open {device}: {e}")),
        || {
            open_model(path)
                .map_err(|e| format!("[tpu] failed to open model {}: {e}", path.display()))
        },
    )?;
    let info = camera.info();
    eprintln!(
        "[camera] opened {device}: {}x{} format={} connected={}",
        info.width, info.height, info.format, info.connected
    );
    Ok((camera, model))
}

fn timed<T>(open: impl FnOnce() -> T) -> (T, u128) {
    let start = Instant::now();
    let result = open();
    (result, start.elapsed().as_micros())
}

fn load_pair<C: Send, M>(
    camera: impl Fn() -> Result<C, String> + Sync,
    model: impl FnOnce() -> Result<M, String>,
) -> Result<(C, M), String> {
    // Keep the vendor runtime on the inference thread. Join the camera even
    // when model loading fails, so no worker outlives a failed startup.
    let start = Instant::now();
    let (parallel, (camera, camera_us), (model, model_us)) = thread::scope(|scope| {
        match thread::Builder::new()
            .name("camera-open".into())
            .spawn_scoped(scope, || timed(&camera))
        {
            Ok(worker) => {
                let loaded = timed(model);
                let opened = worker
                    .join()
                    .map_err(|_| "[camera] initialization panicked")?;
                Ok::<_, String>((true, opened, loaded))
            }
            Err(err) => {
                eprintln!("[hunt] cannot start camera thread ({err}), loading sequentially");
                Ok((false, timed(&camera), timed(model)))
            }
        }
    })?;
    eprintln!(
        "[hunt] parallel={parallel} camera_open_us={camera_us} model_open_us={model_us} vision_ready_us={}",
        start.elapsed().as_micros()
    );
    match (camera, model) {
        (Ok(cam), Ok(net)) => Ok((cam, net)),
        (Err(cam), Err(net)) => Err(format!("{cam}\n{net}")),
        (Err(err), _) | (_, Err(err)) => Err(err),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::mpsc;
    use std::time::Duration;

    #[test]
    fn camera_and_model_overlap_on_different_threads() {
        let main = thread::current().id();
        let (send, recv) = mpsc::sync_channel(0);
        let pair = load_pair(
            || {
                assert_ne!(thread::current().id(), main);
                send.send(()).unwrap();
                Ok(1)
            },
            move || {
                assert_eq!(thread::current().id(), main);
                recv.recv_timeout(Duration::from_secs(3)).unwrap();
                Ok(2)
            },
        );
        assert_eq!(pair, Ok((1, 2)));
    }

    #[test]
    fn either_failure_drops_the_other_device_before_returning() {
        use std::sync::Arc;
        let token = Arc::new(());
        let camera_failed = load_pair(|| Err::<(), _>("camera".into()), || Ok(token.clone()));
        assert_eq!(camera_failed.unwrap_err(), "camera");
        assert_eq!(Arc::strong_count(&token), 1);
        let model_failed = load_pair(|| Ok(token.clone()), || Err::<(), _>("model".into()));
        assert_eq!(model_failed.unwrap_err(), "model");
        assert_eq!(Arc::strong_count(&token), 1);
    }

    #[test]
    fn reports_both_missing_devices() {
        let failed = load_pair(
            || Err::<(), _>("camera".into()),
            || Err::<(), _>("tpu".into()),
        );
        assert_eq!(failed.unwrap_err(), "camera\ntpu");
    }
}
