//! Provenance line printed in the same output as every measurement (CLAUDE.md rule 6). Read at run
//! time from the checkout the binary was built in; `cargo run` rebuilds first, so they agree.
//! Fails loud, not silent: anything it cannot determine prints as UNKNOWN.
use std::process::Command;

fn git(args: &[&str]) -> Option<String> {
    let o = Command::new("git").args(args).current_dir(env!("CARGO_MANIFEST_DIR")).output().ok()?;
    if !o.status.success() {
        return None;
    }
    Some(String::from_utf8_lossy(&o.stdout).trim().to_string())
}

/// `sha=<HEAD> tree=<clean|dirty|UNKNOWN> rustc=<version> profile=<release|debug> bin=<path>`
pub fn line() -> String {
    let sha = git(&["rev-parse", "HEAD"]).unwrap_or_else(|| "UNKNOWN".into());
    let tree = match git(&["status", "--porcelain"]) {
        Some(s) if s.is_empty() => "clean",
        Some(_) => "dirty",
        None => "UNKNOWN",
    };
    let profile = if cfg!(debug_assertions) { "debug" } else { "release" };
    let bin = std::env::current_exe().map(|p| p.display().to_string()).unwrap_or_else(|_| "UNKNOWN".into());
    format!("sha={sha} tree={tree} rustc={} profile={profile} bin={bin}", env!("MURMUR_RUSTC"))
}
