// Embeds the commit, tree state and compiler into the build (`sim_info`), since a .wasm can't run git at run time
// (CLAUDE.md rule 6). Re-runs whenever anything under the repository root changes, so `tree=` is never stale.
use std::process::Command;

fn out(cmd: &str, args: &[&str]) -> Option<String> {
    // The manifest dir at run time, not `env!` at compile time: with remapped paths and a shared target dir, cargo can
    // reuse a build script compiled in another checkout. One from a deleted worktree gave sha=UNKNOWN (session 26).
    let dir = std::env::var_os("CARGO_MANIFEST_DIR")?;
    let o = Command::new(cmd).args(args).current_dir(dir).output().ok()?;
    if !o.status.success() {
        return None;
    }
    Some(String::from_utf8_lossy(&o.stdout).trim().to_string())
}

fn main() {
    let sha = out("git", &["rev-parse", "HEAD"]).unwrap_or_else(|| "UNKNOWN".into());
    let tree = match out("git", &["status", "--porcelain"]) {
        Some(s) if s.is_empty() => "clean",
        Some(_) => "dirty",
        None => "UNKNOWN",
    };
    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into());
    let v = out(&rustc, &["-V"]).filter(|s| !s.is_empty()).unwrap_or_else(|| "UNKNOWN".into());
    println!("cargo:rustc-env=MURMUR_WASM_SHA={sha}");
    println!("cargo:rustc-env=MURMUR_WASM_TREE={tree}");
    println!("cargo:rustc-env=MURMUR_WASM_RUSTC={v}");
    if let Some(root) = out("git", &["rev-parse", "--show-toplevel"]) {
        println!("cargo:rerun-if-changed={root}");
    }
    if let Some(g) = out("git", &["rev-parse", "--git-common-dir"]) {
        println!("cargo:rerun-if-changed={g}");
    }
    println!("cargo:rerun-if-changed=build.rs");
}
