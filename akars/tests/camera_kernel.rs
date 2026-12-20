// The board builds apply phase0 first and layer the UVC controls on top.
// Check the versioned definitions even when no upstream checkout is present.
#[test]
fn camera_kernel_contract() {
    let diag = include_str!("../../kernel/patches/phase0-tgoskits.patch");
    let controls = include_str!("../../kernel/patches/feedback-tgoskits.patch");
    let source = diag
        .lines()
        .chain(controls.lines())
        .filter_map(|line| line.strip_prefix('+'))
        .collect::<Vec<_>>()
        .join("\n");
    assert!(diag.contains("+        debug!(\n             \"cvi-camera: JPU decode OK"));
    let client = include_str!("../src/camera.rs");
    for name in ["CameraDiag", "CameraUvcCtrl"] {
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
    for (name, number) in [("SET_EXP_FIX", 5), ("SET_UVC_CTRL", 6), ("GET_DIAG", 7)] {
        for text in [&source[..], client] {
            assert!(
                text.split_once(&format!("CVI_CAMERA_IOCTL_{name}:"))
                    .unwrap()
                    .1
                    .split_once(';')
                    .unwrap()
                    .0
                    .ends_with(&format!("= {number}"))
            );
        }
    }
}
