//! Checks that the browser crates' lock files match their manifests.
//!
//! The crates under `web/` are workspaces of their own, so building the root
//! workspace never looks at their `Cargo.lock`. The Pages deployment builds them
//! with `--locked` and stops when an engine crate has gained a dependency that
//! those files do not list.

use std::path::{Path, PathBuf};
use std::process::Command;

/// Checks every standalone crate under `web/` and returns how many there are.
///
/// Nothing is compiled: `cargo metadata --locked` only resolves the graph. All
/// crates are checked before failing, so one run names every stale file.
pub(crate) fn check(root: &Path) -> anyhow::Result<usize> {
    let manifests = standalone_manifests(root)?;
    let problems: Vec<String> = manifests
        .iter()
        .filter_map(|manifest| lock_problem(root, manifest).transpose())
        .collect::<anyhow::Result<_>>()?;
    anyhow::ensure!(problems.is_empty(), "{}", problems.join("\n"));
    Ok(manifests.len())
}

/// Tracked manifests under `web/` that start their own workspace, relative to `root`.
fn standalone_manifests(root: &Path) -> anyhow::Result<Vec<PathBuf>> {
    let tracked = crate::git_stdout(root, &["ls-files", "--", "web/**/Cargo.toml"])?;
    let mut manifests = Vec::new();
    for path in tracked.lines().map(PathBuf::from) {
        let manifest: toml::Value = toml::from_str(&std::fs::read_to_string(root.join(&path))?)?;
        if manifest.get("workspace").is_some() {
            manifests.push(path);
        }
    }
    anyhow::ensure!(
        !manifests.is_empty(),
        "no standalone crate found under web/"
    );
    Ok(manifests)
}

/// What is wrong with the lock file beside `manifest`, or `None` when it is up to date.
fn lock_problem(root: &Path, manifest: &Path) -> anyhow::Result<Option<String>> {
    let output = Command::new("cargo")
        .current_dir(root)
        .args(["metadata", "--locked", "--format-version", "1"])
        .arg("--manifest-path")
        .arg(manifest)
        .output()?;
    if output.status.success() {
        return Ok(None);
    }
    let shown = manifest.display();
    Ok(Some(format!(
        "the lock file of {shown} does not resolve with --locked:\n{}\n\
         If it is out of date, run `cargo update --workspace --manifest-path {shown}` \
         and commit the Cargo.lock beside it.",
        String::from_utf8_lossy(&output.stderr).trim()
    )))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    fn write_crate(dir: &Path, name: &str, rest: &str) {
        fs::create_dir_all(dir.join("src")).expect("crate directory");
        fs::write(dir.join("src/lib.rs"), "").expect("crate source");
        fs::write(
            dir.join("Cargo.toml"),
            format!(
                "[package]\nname = \"{name}\"\nversion = \"0.1.0\"\nedition = \"2021\"\n{rest}"
            ),
        )
        .expect("crate manifest");
    }

    #[test]
    fn a_dependency_added_to_an_engine_crate_makes_the_lock_stale() {
        let root = std::env::temp_dir().join(format!("rne-xtask-web-locks-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let manifest = Path::new("web/sim/Cargo.toml");
        write_crate(&root.join("extra"), "extra", "");
        write_crate(&root.join("engine"), "engine", "");
        write_crate(
            &root.join("web/sim"),
            "sim",
            "[dependencies]\nengine = { path = \"../../engine\" }\n[workspace]\n",
        );

        let missing = lock_problem(&root, manifest).expect("run cargo");
        assert!(missing.is_some(), "a missing lock file must be reported");

        let locked = Command::new("cargo")
            .current_dir(&root)
            .args(["generate-lockfile", "--offline", "--manifest-path"])
            .arg(manifest)
            .output()
            .expect("run cargo");
        assert!(locked.status.success());
        assert_eq!(lock_problem(&root, manifest).expect("run cargo"), None);

        write_crate(
            &root.join("engine"),
            "engine",
            "[dependencies]\nextra = { path = \"../extra\" }\n",
        );
        let stale = lock_problem(&root, manifest)
            .expect("run cargo")
            .expect("the engine's new dependency is not in the lock file");
        assert!(stale.contains("cargo update --workspace --manifest-path"));

        fs::remove_dir_all(&root).expect("clean up");
    }

    #[test]
    fn the_browser_crates_are_found() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
        let manifests = standalone_manifests(&root).expect("list manifests");
        assert!(manifests.contains(&PathBuf::from("web/rne_web_viewer/Cargo.toml")));
    }
}
