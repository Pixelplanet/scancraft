//! The command line.
//!
//! ```text
//! scancraft [<project>] [--mock | --connect <ip> | --replay <recording.bin> <camparam.yaml>]
//!           [--new-instance] [--auto <steps>] [--mock-modes pop4] [--open <project>]
//! scancraft --demo-project <dir>
//! scancraft --replay-pass <project> <pass id> [--all-frames] [--out <folder>]
//!     [--colour-geometry <spec>] [--colour-diag <csv>] [--cg-tracker <key=value,...>]
//!     [--after-pass | --check-pass | --check-stored]
//! ```
//!
//! `--replay-pass` replays a pass of a project (folder, `.scancraft` file or bundle) from its raw
//! recording, headless (no window), and prints how the poses compare with the live run
//! (`crate::replay::replay_pass`).
//!
//! `<project>` is a project file (`.scancraft`), a bundle (`.scancraftz`) or a project folder; it
//! opens in a tab. Explorer passes it on a double-click (the file association of
//! `packaging/windows/install.ps1`). `--open <project>` is the older spelling. Without
//! `--new-instance` (or `--auto`, a development run), a start while ScanCraft is already running
//! hands the project to that instance and ends (`crate::single_instance`).
//!
//! Such a second start passes on **only its project**. The options that set up a new app
//! (`--mock`, `--connect`, `--replay`, `--mock-modes`) are not applied to the running one, which
//! may be connected or capturing already: they are named in its status bar instead
//! ([`Cli::new_app_options`]), so the user knows to connect from the Connect stage. `--new-instance`
//! starts a second app that does use them (the driver's scanner lock still allows only one
//! stream).

use std::path::PathBuf;

use crate::app::StartConnection;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Cli {
    /// The project to open (absolute).
    pub project: Option<PathBuf>,
    pub start: StartConnection,
    /// Development: a scripted run (`dev::Script`).
    pub auto: Option<String>,
    /// Development: write a demo project and end.
    pub demo_project: Option<String>,
    /// Development: the simulator reports this scanner's mode table (`pop4`).
    pub mock_modes: Option<String>,
    /// Start a second app even when one is running.
    pub new_instance: bool,
    /// The options that set up a new app, as given (`--mock`, `--connect <ip>`, `--replay <a>
    /// <b>`, `--mock-modes <m>`): what a start that hands over to a running app does not apply.
    pub new_app_options: Vec<String>,
    /// Arguments that were not understood (reported, then ignored).
    pub unknown: Vec<String>,
    /// `--replay-pass <project> <id>`: replay that pass headless and end.
    pub replay_pass: Option<(PathBuf, u32)>,
    /// With `--replay-pass`: every recorded frame instead of the ones the live run processed.
    pub all_frames: bool,
    /// With `--replay-pass`: where the replay's tracking log and points are written.
    pub out: Option<PathBuf>,
    /// With `--replay-pass`: overrides the recorded colour-geometry version for every session
    /// (a `ColourGeometryOptions::parse` spec, e.g. `anchor,edge`; off when absent).
    pub colour_geometry: Option<String>,
    /// With `--replay-pass`: writes the per-frame colour diagnostics CSV to this path.
    pub colour_diag: Option<PathBuf>,
    /// With `--replay-pass`: overrides tracker weights of the colour-geometry joint fit
    /// (`key=value,...`: `kappa`, `keep_share`, `fit_weight`; see `scancraft_slam::JointColourConfig`).
    pub cg_tracker: Option<String>,
    /// With `--replay-pass`: runs after-stop loop closure (`scancraft_refine::close_pass`) on
    /// the replay's stored frames and RGB pictures, and (with `--out`) writes the closed poses CSV,
    /// rebuilt cloud PLY, and `after-pass.json`.
    pub after_pass: bool,
    /// Run the app's Check Pass using replayed or saved frames.
    pub check_pass: Option<crate::replay::CheckSource>,
}

impl Cli {
    /// Whether this start may hand its project to a running ScanCraft and end instead.
    pub fn single_instance(&self) -> bool {
        !self.new_instance && self.auto.is_none() && self.demo_project.is_none() && self.replay_pass.is_none()
    }
}

/// Parses the arguments after the program name.
pub fn parse(args: &[String]) -> Cli {
    let mut cli = Cli {
        project: None,
        start: StartConnection::None,
        auto: None,
        demo_project: None,
        mock_modes: None,
        new_instance: false,
        new_app_options: Vec::new(),
        unknown: Vec::new(),
        replay_pass: None,
        all_frames: false,
        out: None,
        colour_geometry: None,
        colour_diag: None,
        cg_tracker: None,
        after_pass: false,
        check_pass: None,
    };
    let (mut replay, mut mock, mut connect) = (None, false, None);
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        let mut value = || it.next().cloned();
        match arg.as_str() {
            "--demo-project" => cli.demo_project = value(),
            "--open" => cli.project = value().map(PathBuf::from).or(cli.project.take()),
            "--auto" => cli.auto = value(),
            "--mock-modes" => {
                cli.mock_modes = value();
                cli.new_app_options.push(format!("--mock-modes {}", cli.mock_modes.as_deref().unwrap_or_default()));
            }
            "--connect" => {
                connect = value();
                cli.new_app_options.push(format!("--connect {}", connect.as_deref().unwrap_or_default()));
            }
            "--replay" => {
                let recording = value().unwrap_or_default();
                let camparam = it.next().cloned().unwrap_or_default();
                cli.new_app_options.push(format!("--replay {recording} {camparam}"));
                replay = Some((recording, camparam));
            }
            "--mock" => {
                mock = true;
                cli.new_app_options.push("--mock".into());
            }
            "--new-instance" => cli.new_instance = true,
            "--replay-pass" => {
                let project = value().map(PathBuf::from);
                let id = it.next().and_then(|v| v.parse::<u32>().ok());
                match (project, id) {
                    (Some(p), Some(id)) => cli.replay_pass = Some((std::path::absolute(&p).unwrap_or(p), id)),
                    _ => cli.unknown.push("--replay-pass needs <project> <pass id>".into()),
                }
            }
            "--all-frames" => cli.all_frames = true,
            "--out" => cli.out = value().map(PathBuf::from),
            "--colour-geometry" => cli.colour_geometry = value(),
            "--colour-diag" => cli.colour_diag = value().map(PathBuf::from),
            "--cg-tracker" => cli.cg_tracker = value(),
            "--after-pass" => cli.after_pass = true,
            "--check-pass" => cli.check_pass = Some(crate::replay::CheckSource::Replay),
            "--check-stored" => cli.check_pass = Some(crate::replay::CheckSource::Stored),
            a if a.starts_with("--") => cli.unknown.push(a.to_string()),
            a if cli.project.is_none() && !a.is_empty() => cli.project = Some(PathBuf::from(a)),
            a => cli.unknown.push(a.to_string()),
        }
    }
    // The same precedence as before: a replay, then the simulator, then an address.
    cli.start = match (replay, mock, connect) {
        (Some((recording, camparam)), _, _) => StartConnection::Replay(recording.into(), camparam.into()),
        (None, true, _) => StartConnection::Mock,
        (None, false, Some(ip)) => StartConnection::Ip(ip),
        (None, false, None) => StartConnection::None,
    };
    cli.project = cli.project.map(|p| std::path::absolute(&p).unwrap_or(p));
    cli
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(a: &[&str]) -> Vec<String> {
        a.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn a_project_path_opens_and_the_flags_keep_working() {
        // An absolute project path passes through unchanged (a drive path on Windows, a rooted one elsewhere).
        #[cfg(windows)]
        let absolute = PathBuf::from(r"C:\Scans\Bracket\Bracket.scancraft");
        #[cfg(not(windows))]
        let absolute = PathBuf::from("/scans/bracket/Bracket.scancraft");
        assert!(absolute.is_absolute());
        let cli = parse(&args(&[absolute.to_str().unwrap()]));
        assert_eq!(cli.project, Some(absolute));
        assert_eq!(cli.start, StartConnection::None);
        assert!(cli.single_instance());

        let cli = parse(&args(&["--mock", "Part.scancraftz", "--auto", "wait:2,shot:a.png"]));
        assert_eq!(cli.start, StartConnection::Mock);
        assert_eq!(cli.project, Some(std::path::absolute("Part.scancraftz").unwrap()), "relative paths are made absolute");
        assert_eq!(cli.auto.as_deref(), Some("wait:2,shot:a.png"));
        assert!(!cli.single_instance(), "scripted runs never hand over");

        let cli = parse(&args(&["--connect", "192.168.1.20", "--new-instance", "--mock-modes", "pop4"]));
        assert_eq!(cli.start, StartConnection::Ip("192.168.1.20".into()));
        assert_eq!(cli.mock_modes.as_deref(), Some("pop4"));
        assert!(cli.project.is_none() && !cli.single_instance());

        let cli = parse(&args(&["--replay", "rec.bin", "cam.yaml", "--mock"]));
        assert_eq!(cli.start, StartConnection::Replay("rec.bin".into(), "cam.yaml".into()), "a replay wins over the simulator");

        #[cfg(windows)]
        let old_project = PathBuf::from(r"D:\old project");
        #[cfg(not(windows))]
        let old_project = PathBuf::from("/old project");
        assert!(old_project.is_absolute());
        let cli = parse(&args(&["--open", old_project.to_str().unwrap(), "--frobnicate", "extra"]));
        assert_eq!(cli.project, Some(old_project));
        assert_eq!(cli.unknown, vec!["--frobnicate".to_string(), "extra".to_string()]);

        // What a second start that hands over does not apply, as given.
        let cli = parse(&args(&["Part.scancraftz", "--mock", "--connect", "10.0.0.7", "--mock-modes", "pop4"]));
        assert_eq!(cli.new_app_options, vec!["--mock".to_string(), "--connect 10.0.0.7".into(), "--mock-modes pop4".into()]);
        assert!(cli.single_instance(), "options alone still hand over (and are reported)");
        assert!(parse(&args(&["Part.scancraft"])).new_app_options.is_empty());

        let cli = parse(&args(&["--replay-pass", "Part", "3", "--all-frames", "--out", "E:/r", "--after-pass"]));
        assert_eq!(cli.replay_pass, Some((std::path::absolute("Part").unwrap(), 3)));
        assert!(cli.all_frames && cli.after_pass && cli.out == Some(PathBuf::from("E:/r")) && !cli.single_instance());
        assert!(cli.unknown.is_empty());
        assert!(parse(&args(&["--replay-pass", "Part"])).replay_pass.is_none());
        for (flag, source) in [
            ("--check-pass", crate::replay::CheckSource::Replay),
            ("--check-stored", crate::replay::CheckSource::Stored),
        ] {
            let cli = parse(&args(&["--replay-pass", "Part", "3", flag, "--out", "out"]));
            assert_eq!(cli.check_pass, Some(source));
            assert!(cli.unknown.is_empty() && !cli.single_instance());
        }

        let cli = parse(&args(&["--demo-project", "E:/demo"]));
        assert_eq!(cli.demo_project.as_deref(), Some("E:/demo"));
        assert!(!cli.single_instance());
        assert_eq!(parse(&[]).project, None);
    }
}
