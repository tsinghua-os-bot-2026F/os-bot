use std::fs;
use std::path::Path;

#[test]
fn camera_kernel_contract() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../workstream-c");
    let kernel = root.join("tgoskits/os/StarryOS/kernel/src/pseudofs/dev/cvi_usb_camera.rs");
    if !kernel.exists() {
        return;
    }
    let source = fs::read_to_string(kernel).unwrap();
    let hot_path = source
        .split("\"cvi-camera: JPU decode OK")
        .next()
        .unwrap()
        .trim_end();
    assert!(hot_path.ends_with("debug!(") || hot_path.ends_with("trace!("));
    let client = include_str!("../src/camera.rs");
    for name in ["CameraDiag", "CameraUvcCtrl", "MmapFrameMeta"] {
        let fields = |text: &str| {
            text.split_once(&format!("struct {name} {{"))
                .unwrap()
                .1
                .split_once('}')
                .unwrap()
                .0
                .split_whitespace()
                .filter(|word| *word != "pub")
                .collect::<String>()
        };
        assert_eq!(fields(&source), fields(client), "{name}");
    }
    for (name, number) in [
        ("SET_EXP_FIX", 5),
        ("SET_UVC_CTRL", 6),
        ("GET_DIAG", 7),
        ("CAPTURE_MMAP", 8),
    ] {
        for text in [&source[..], client] {
            assert!(text
                .split_once(&format!("CVI_CAMERA_IOCTL_{name}:"))
                .unwrap()
                .1
                .split_once(';')
                .unwrap()
                .0
                .ends_with(&format!("= {number}")));
        }
    }
}
