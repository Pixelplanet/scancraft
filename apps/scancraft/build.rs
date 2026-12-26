//! Embeds the git commit the app is built from, so every capture record names the code that made
//! it (`src/capture.rs`). `SCANCRAFT_GIT_COMMIT` overrides the commit (builds outside a checkout;
//! `SCANCRAFT_GIT_DIRTY=1` then says the sources were changed, when git cannot tell).
//! `SCANCRAFT_GIT_MARKER`, set only by `tools/test/run.sh`, embeds a fixed name instead and
//! watches no git file, so a commit does not rebuild the app for a test run; a normal build or
//! the installer build never sets it and keeps the exact commit and dirty flag.
//!
//! On Windows it also embeds the program icon (`packaging/icons/scancraft.ico`, shown by Explorer,
//! shortcuts and the taskbar) and the version information as a resource (`winresource`, a build
//! dependency only for Windows targets).

use std::process::Command;

include!("src/build_info.rs");

fn git(args: &[&str]) -> Option<String> {
    let out = Command::new("git").args(args).output().ok()?;
    out.status.success().then(|| String::from_utf8_lossy(&out.stdout).trim().to_string())
}

fn main() {
    println!("cargo:rerun-if-env-changed=SCANCRAFT_GIT_COMMIT");
    println!("cargo:rerun-if-env-changed=SCANCRAFT_GIT_DIRTY");
    println!("cargo:rerun-if-env-changed=SCANCRAFT_GIT_MARKER");
    let marker = std::env::var("SCANCRAFT_GIT_MARKER").ok();
    let marked = marker.as_deref().map(str::trim).filter(|m| !m.is_empty()).is_some();
    // A test run embeds its marker and asks git nothing; anything else reads the checkout.
    let (head, status) = if marked {
        (None, None)
    } else {
        let head = git(&["rev-parse", "HEAD"]);
        // Tracked files changed (untracked ones do not change the build).
        let status = git(&["status", "--porcelain", "--untracked-files=no"]);
        (head, status)
    };
    let e = embed(
        std::env::var("SCANCRAFT_GIT_COMMIT").ok().as_deref(),
        std::env::var("SCANCRAFT_GIT_DIRTY").ok().as_deref(),
        marker.as_deref(),
        head.as_deref(),
        status.as_deref(),
    );
    if e.watch_git {
        // Look again when the commit changes (a worktree's HEAD lives in its own git dir), when the
        // index changes, and when any source changes (an unstaged edit touches no git file).
        let mut git_files = Vec::new();
        git_files.extend(git(&["rev-parse", "--git-path", "HEAD"]));
        git_files.extend(git(&["rev-parse", "--symbolic-full-name", "HEAD"]).and_then(|r| git(&["rev-parse", "--git-path", &r])));
        git_files.extend(git(&["rev-parse", "--git-path", "index"]));
        let top = git(&["rev-parse", "--show-toplevel"]).map(std::path::PathBuf::from).unwrap_or_else(|| std::path::PathBuf::from("../.."));
        for path in rerun_paths(&top, &git_files) {
            println!("cargo:rerun-if-changed={}", path.display());
        }
    }
    println!("cargo:rustc-env=SCANCRAFT_GIT_COMMIT={}", e.commit);
    println!("cargo:rustc-env=SCANCRAFT_GIT_DIRTY={}", if e.dirty { "1" } else { "0" });
    println!("cargo:rustc-env=SCANCRAFT_BUILD_TARGET={}", std::env::var("TARGET").unwrap_or_default());
    println!("cargo:rustc-env=SCANCRAFT_BUILD_PROFILE={}", std::env::var("PROFILE").unwrap_or_default());
    windows_resource();
}

/// The exe's icon and version information. Decided by the target, not the host, so a Windows exe
/// cross-compiled on Linux (`packaging/cross/build_windows.sh`) gets its resource too; `winresource`
/// then calls `windres` (or `llvm-rc`/`rc.exe`). A missing resource compiler warns and builds
/// without the icon instead of failing the build.
fn windows_resource() {
    const ICON: &str = "../../packaging/icons/scancraft.ico";
    println!("cargo:rerun-if-changed={ICON}");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("windows") {
        return;
    }
    let mut res = winresource::WindowsResource::new();
    res.set_icon(ICON);
    res.set("ProductName", "ScanCraft");
    res.set("FileDescription", "ScanCraft");
    res.set("CompanyName", "ScanCraft contributors");
    res.set("LegalCopyright", "Copyright (c) 2026 ScanCraft contributors. MIT or Apache-2.0");
    if let Err(e) = res.compile() {
        println!("cargo:warning=scancraft.exe is built without its icon: {e}");
    }
}
