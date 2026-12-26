#![allow(clippy::unwrap_used)] // the build script can panic

use std::{env, fmt::Write, path::Path, process::Command};
use toml::Table;

fn parse_kconfig(arch: &str) -> Option<()> {
    println!("cargo:rerun-if-changed=config.toml");
    println!("cargo:rerun-if-changed=config.toml.example");

    assert!(Path::new("config.toml.example").try_exists().unwrap());
    if !Path::new("config.toml").try_exists().unwrap() {
        std::fs::copy("config.toml.example", "config.toml").unwrap();
    }
    let config_str = std::fs::read_to_string("config.toml").unwrap();
    let root: Table = toml::from_str(&config_str).unwrap();
    let example_str = std::fs::read_to_string("config.toml.example").unwrap();
    let example: Table = toml::from_str(&example_str).unwrap();

    let features = |t: &Table| -> Option<Table> {
        t.get("arch")?
            .get(arch)?
            .get("features")?
            .as_table()
            .cloned()
    };
    let configured = features(&root).unwrap_or_default();
    let mut altfeatures = features(&example).unwrap_or_default();
    for (name, value) in &altfeatures {
        if !configured.contains_key(name) {
            println!(
                "cargo:warning=config.toml is missing arch.{arch}.features.{name}, \
                 using {value} from config.toml.example"
            );
        }
    }
    altfeatures.extend(configured);
    if altfeatures.is_empty() {
        return None;
    }

    let features_list = altfeatures.keys().fold(String::new(), |mut output, feat| {
        let _ = write!(output, ", {feat:?}");
        output
    });
    println!("cargo::rustc-check-cfg=cfg(cpu_feature_always, values(\"\"{features_list}))");
    println!("cargo::rustc-check-cfg=cfg(cpu_feature_auto, values(\"\"{features_list}))");
    println!("cargo::rustc-check-cfg=cfg(cpu_feature_never, values(\"\"{features_list}))");

    let self_modifying = env::var("CARGO_FEATURE_SELF_MODIFYING").is_ok();

    for (name, value) in &altfeatures {
        let mut choice = value.as_str().unwrap();
        assert!(matches!(choice, "always" | "never" | "auto"));

        if !self_modifying && choice == "auto" {
            choice = "never";
        }

        println!("cargo:rustc-cfg=cpu_feature_{choice}=\"{name}\"");
    }

    Some(())
}

/// Unique per-build ID (old-tracker#52): `<git short hash>-<random uuid>`.
fn build_id() -> String {
    use std::io::Read;
    let mut b = [0u8; 16];
    let mut ok = false;
    if let Ok(mut f) = std::fs::File::open("/dev/urandom") {
        ok = f.read_exact(&mut b).is_ok();
    }
    if !ok {
        let t = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        b.copy_from_slice(&t.to_le_bytes());
    }
    b[6] = (b[6] & 0x0f) | 0x40;
    b[8] = (b[8] & 0x3f) | 0x80;
    let h: String = b.iter().map(|x| format!("{x:02x}")).collect();
    let uuid = format!("{}-{}-{}-{}-{}", &h[0..8], &h[8..12], &h[12..16], &h[16..20], &h[20..32]);
    let git = Command::new("git")
        .args(["rev-parse", "--short=8", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .unwrap_or_else(|| "nogit".into());
    format!("{git}-{uuid}")
}

fn main() {
    // a path that never exists: the script runs on every build, so every build gets a fresh ID
    println!("cargo::rerun-if-changed=build-id.always-rerun");
    // Also rerun when the sources or the git state change, and on a build nonce: the ID must change whenever the
    // binary is rebuilt, even where the always-rerun path above is not enough (a branch switch left a stale ID).
    println!("cargo::rerun-if-changed=src");
    if let Ok(o) = Command::new("git").args(["rev-parse", "--git-dir"]).output() {
        if o.status.success() {
            let d = String::from_utf8_lossy(&o.stdout).trim().to_string();
            println!("cargo::rerun-if-changed={d}/HEAD");
            println!("cargo::rerun-if-changed={d}/index");
        }
    }
    println!("cargo::rerun-if-env-changed=KERNEL_BUILD_NONCE");
    println!("cargo::rustc-env=KERNEL_BUILD_ID={}", build_id());
    println!("cargo::rustc-env=TARGET={}", env::var("TARGET").unwrap());
    println!("cargo::rustc-check-cfg=cfg(dtb)");

    let out_dir = env::var("OUT_DIR").unwrap();
    let arch_str = env::var("CARGO_CFG_TARGET_ARCH").unwrap();

    match &*arch_str {
        "aarch64" => {
            println!("cargo::rustc-cfg=dtb");
        }
        "x86" => {
            println!("cargo::rerun-if-changed=src/asm/x86/trampoline.asm");

            let status = Command::new("nasm")
                .arg("-f")
                .arg("bin")
                .arg("-o")
                .arg(format!("{}/trampoline", out_dir))
                .arg("src/asm/x86/trampoline.asm")
                .status()
                .expect("failed to run nasm");
            if !status.success() {
                panic!("nasm failed with exit status {}", status);
            }
        }
        "x86_64" => {
            println!("cargo::rerun-if-changed=src/asm/x86_64/trampoline.asm");

            let status = Command::new("nasm")
                .arg("-f")
                .arg("bin")
                .arg("-o")
                .arg(format!("{}/trampoline", out_dir))
                .arg("src/asm/x86_64/trampoline.asm")
                .status()
                .expect("failed to run nasm");
            if !status.success() {
                panic!("nasm failed with exit status {}", status);
            }
        }
        "riscv64" => {
            println!("cargo::rustc-cfg=dtb");
        }
        _ => (),
    }

    let _ = parse_kconfig(&arch_str);
}
