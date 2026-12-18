use std::env;
use std::path::{Path, PathBuf};
use std::process::Command;

const DEFAULT_TPU_SDK_DIR: &str = "toolchains/tpu-sdk-sg200x";

fn main() {
    println!("cargo:rerun-if-env-changed=AKARS_TPU_SDK_DIR");

    let target_arch = env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default();
    if target_arch != "riscv64" {
        return;
    }

    let manifest_dir = env_path("CARGO_MANIFEST_DIR").expect("cargo sets CARGO_MANIFEST_DIR");
    build_xthead(&manifest_dir);
    let tpu_sdk =
        env_path("AKARS_TPU_SDK_DIR").unwrap_or_else(|| manifest_dir.join(DEFAULT_TPU_SDK_DIR));
    let tpu_sdk_include = tpu_sdk.join("include");
    let tpu_sdk_lib = tpu_sdk.join("lib");

    require_dir("TPU SDK include", &tpu_sdk_include);
    require_dir("TPU SDK library", &tpu_sdk_lib);

    println!(
        "cargo:rerun-if-changed={}",
        tpu_sdk_include.join("cviruntime.h").display()
    );
    println!("cargo:rustc-link-search=native={}", tpu_sdk_lib.display());
    println!("cargo:rustc-link-lib=dylib=cviruntime");
    println!("cargo:rustc-link-lib=dylib=cvikernel");
    println!("cargo:rustc-link-lib=dylib=stdc++");
}

fn build_xthead(root: &Path) {
    // Use the board assembler for XTheadVector 0.7.1. Enabling LLVM's
    // standard V extension would instead generate incompatible RVV 1.0.
    let dir =
        env_path("AKARS_TOOLCHAIN_DIR").unwrap_or_else(|| root.join("toolchains/xuantie-v3.4.0"));
    let out = env_path("OUT_DIR").expect("cargo sets OUT_DIR");
    let archive = out.join("libakars_xthead.a");
    let objects = [out.join("i422.o"), out.join("memory.o")];
    println!("cargo:rerun-if-env-changed=AKARS_TOOLCHAIN_DIR");
    let tool = |name: &str| {
        let key = format!("{name}_riscv64gc_unknown_linux_musl");
        println!("cargo:rerun-if-env-changed={key}");
        let suffix = if name == "CC" { "gcc" } else { "ar" };
        env_path(&key)
            .unwrap_or_else(|| dir.join(format!("bin/riscv64-unknown-linux-musl-{suffix}")))
    };
    let cc = tool("CC");
    for (src, obj) in ["src/i422_xthead.S", "src/memory_xthead.S"]
        .iter()
        .zip(&objects)
    {
        println!("cargo:rerun-if-changed={src}");
        assert!(Command::new(&cc)
            .args(["-c", "-march=rv64gc_xtheadvector", "-mabi=lp64d", src, "-o"])
            .arg(obj)
            .status()
            .expect("Xuantie assembler")
            .success());
    }
    assert!(Command::new(tool("AR"))
        .arg("crs")
        .arg(archive)
        .args(&objects)
        .status()
        .expect("Xuantie archiver")
        .success());
    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=akars_xthead");
    for symbol in ["memcpy", "memmove", "memset", "memcmp", "strlen", "strcmp"] {
        println!("cargo:rustc-link-arg=-Wl,-u,{symbol},--export-dynamic-symbol={symbol}");
    }
}

fn env_path(name: &str) -> Option<PathBuf> {
    env::var_os(name)
        .filter(|value| !value.is_empty())
        .map(PathBuf::from)
}

fn require_dir(label: &str, path: &Path) {
    assert!(
        path.is_dir(),
        "{label} directory does not exist: {}",
        path.display()
    );
}
