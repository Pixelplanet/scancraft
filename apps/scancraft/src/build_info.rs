// Shared by `build.rs` (included there) and the app's tests: what the build script embeds about
// the code an app was built from, and when it must look again.
//
// `SCANCRAFT_GIT_MARKER` (set only by `tools/test/run.sh`) makes a test build embed a fixed
// name instead of the commit and watch no git file, so a commit does not rebuild the app for
// a test run; a normal build or the installer build never sets it and keeps the exact commit
// and dirty flag.

/// The files whose change must make the build script look at the checkout again, given the
/// top-level folder of the checkout. Cargo reruns a build script that names any file only when
/// one of those changes, not on edits of the package's sources, so the sources are named too
/// (folders: Cargo scans them for any modified file): an edit that is not committed and not
/// staged changes none of the git files, and the app would claim a clean commit.
pub fn rerun_paths(top: &std::path::Path, git_files: &[String]) -> Vec<std::path::PathBuf> {
    let mut paths: Vec<std::path::PathBuf> = git_files.iter().map(std::path::PathBuf::from).collect();
    for p in ["apps", "crates", "Cargo.toml", "Cargo.lock"] {
        let p = top.join(p);
        if p.exists() {
            paths.push(p);
        }
    }
    paths
}

/// Commit and dirty flag to embed. `commit_override` / `dirty_override`: the
/// `SCANCRAFT_GIT_COMMIT` / `SCANCRAFT_GIT_DIRTY` variables (a build outside a checkout says
/// itself whether its sources were changed: `1` or `0`); `head` and `status`: what git says
/// (`status` is the porcelain list of changed tracked files). The dirty flag comes from git
/// whenever git can tell, also with a commit override.
pub fn commit_and_dirty(commit_override: Option<&str>, dirty_override: Option<&str>, head: Option<&str>, status: Option<&str>) -> (String, bool) {
    let commit = match commit_override.map(str::trim).filter(|c| !c.is_empty()) {
        Some(c) => c.to_string(),
        None => head.map(str::trim).filter(|h| !h.is_empty()).unwrap_or("unknown").to_string(),
    };
    let dirty = match (status, dirty_override.map(str::trim)) {
        (Some(s), _) => !s.trim().is_empty(),
        (None, Some(d)) => d == "1" || d.eq_ignore_ascii_case("true"),
        (None, None) => false,
    };
    (commit, dirty)
}

/// What the build script embeds about the code, and whether it watches the checkout's git
/// files. `marker` is `SCANCRAFT_GIT_MARKER`: a test build embeds that fixed name instead of
/// the commit, claims a fixed clean state, and watches no git file, so a commit does not
/// rebuild the app for a test run. Without it the commit and dirty flag are exactly what
/// `commit_and_dirty` says and the git files stay watched.
pub struct Embed {
    pub commit: String,
    pub dirty: bool,
    pub watch_git: bool,
}

pub fn embed(commit_override: Option<&str>, dirty_override: Option<&str>, marker: Option<&str>, head: Option<&str>, status: Option<&str>) -> Embed {
    if let Some(m) = marker.map(str::trim).filter(|m| !m.is_empty()) {
        return Embed { commit: m.to_string(), dirty: false, watch_git: false };
    }
    let (commit, dirty) = commit_and_dirty(commit_override, dirty_override, head, status);
    Embed { commit, dirty, watch_git: true }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_unstaged_edit_of_any_source_makes_the_build_script_look_again() {
        let top = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let paths = rerun_paths(&top, &["/repo/.git/HEAD".into(), "/repo/.git/index".into()]);
        for wanted in ["apps", "crates", "Cargo.toml", "Cargo.lock"] {
            assert!(paths.iter().any(|p| p.ends_with(wanted)), "{wanted} is not watched: {paths:?}");
        }
        assert!(paths.iter().any(|p| p.ends_with("index")), "the git files stay watched");
    }

    #[test]
    fn the_dirty_flag_comes_from_git_also_with_a_commit_override() {
        let changed = Some(" M crates/scancraft-driver/src/recording.rs");
        assert_eq!(commit_and_dirty(None, None, Some("abc123"), changed), ("abc123".into(), true));
        assert_eq!(commit_and_dirty(None, None, Some("abc123"), Some("")), ("abc123".into(), false));
        assert_eq!(commit_and_dirty(Some("release-1"), None, Some("abc123"), changed), ("release-1".into(), true), "an override does not hide changes");
        // Outside a checkout the build says it itself.
        assert_eq!(commit_and_dirty(Some("release-1"), Some("1"), None, None), ("release-1".into(), true));
        assert_eq!(commit_and_dirty(Some("release-1"), None, None, None), ("release-1".into(), false));
        assert_eq!(commit_and_dirty(None, None, None, None).0, "unknown");
    }

    #[test]
    fn a_test_run_embeds_its_marker_and_watches_no_git_file() {
        // The marker wins over everything git says, and no git file is watched: a commit
        // must not rerun the build script for a test run.
        let e = embed(None, None, Some("test-run"), Some("abc123"), Some(" M apps/scancraft/src/app.rs"));
        assert_eq!(e.commit, "test-run");
        assert!(!e.dirty, "a test build claims a fixed state, not the checkout's");
        assert!(!e.watch_git);
        // A blank marker is no marker, and without one everything is as it was.
        let e = embed(None, None, Some("  "), Some("abc123"), Some(""));
        assert_eq!((e.commit.as_str(), e.dirty, e.watch_git), ("abc123", false, true));
        let e = embed(Some("release-1"), None, None, Some("abc123"), Some(" M x"));
        assert_eq!((e.commit.as_str(), e.dirty, e.watch_git), ("release-1", true, true), "an override does not hide changes");
        let e = embed(None, Some("1"), None, None, None);
        assert_eq!((e.commit.as_str(), e.dirty, e.watch_git), ("unknown", true, true));
    }
}
