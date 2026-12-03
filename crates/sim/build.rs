// Records the compiler that built the sim binaries, for provenance lines (CLAUDE.md rule 6).
// Cargo re-runs this whenever the toolchain changes, because that invalidates the whole build.
fn main() {
    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into());
    let v = std::process::Command::new(rustc)
        .arg("-V")
        .output()
        .ok()
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "UNKNOWN".into());
    println!("cargo:rustc-env=MURMUR_RUSTC={v}");
    println!("cargo:rerun-if-changed=build.rs");
}
