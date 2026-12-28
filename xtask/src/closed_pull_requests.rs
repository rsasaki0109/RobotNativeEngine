//! Checks that a pull request's workflow runs stop when it closes.
//!
//! Runners are few, and the checks of merged pull requests kept main's waiting for hours. Each
//! workflow therefore also runs for `closed`: that run takes the place of the others through
//! `concurrency`, and skips every job, so it needs no runner itself. A job that forgets the
//! condition would run once more on every merge.

use std::path::Path;

const TYPES: &str = "    types: [opened, synchronize, reopened, closed]";
const NOT_CLOSED: &str = "github.event.action != 'closed'";
const NUMBER: &str = "github.event.pull_request.number ||";

/// Checks every workflow that runs for pull requests and returns how many there are.
pub(crate) fn check(root: &Path) -> anyhow::Result<usize> {
    let mut checked = 0;
    let mut problems = Vec::new();
    let mut paths = std::fs::read_dir(root.join(".github/workflows"))?
        .map(|entry| Ok(entry?.path()))
        .collect::<anyhow::Result<Vec<_>>>()?;
    paths.sort();
    for path in paths {
        let text = std::fs::read_to_string(&path)?;
        if !text.lines().any(|line| line.starts_with("  pull_request:")) {
            continue;
        }
        checked += 1;
        let name = path.file_name().unwrap_or_default().to_string_lossy();
        problems.extend(
            workflow_problems(&text)
                .into_iter()
                .map(|problem| format!("{name}: {problem}")),
        );
    }
    anyhow::ensure!(problems.is_empty(), "{}", problems.join("\n"));
    Ok(checked)
}

/// What keeps the runs of a workflow for pull requests from stopping when one closes.
fn workflow_problems(text: &str) -> Vec<String> {
    let mut problems = Vec::new();
    let (head, jobs) = text.split_once("\njobs:\n").unwrap_or((text, ""));
    if !head.lines().any(|line| line == TYPES) {
        problems.push(format!("`pull_request` needs `{}`", TYPES.trim()));
    }
    // Once merged, the pull request's `github.ref` is main: only its number names its runs.
    if !head
        .lines()
        .any(|line| line.starts_with("  group:") && line.contains(NUMBER))
    {
        problems.push(format!(
            "the `concurrency` group must start from `{NUMBER} ...`"
        ));
    }
    if !head
        .lines()
        .any(|line| line.starts_with("  cancel-in-progress:"))
    {
        problems.push("`concurrency` needs `cancel-in-progress`".to_string());
    }

    let mut lines = jobs.lines().peekable();
    while let Some(line) = lines.next() {
        let Some(job) = job_name(line) else { continue };
        let mut condition = None;
        let mut needs = false;
        while let Some(line) = lines.next_if(|line| job_name(line).is_none()) {
            if let Some(value) = line.strip_prefix("    if:") {
                condition = Some(value.trim());
            }
            needs |= line.starts_with("    needs:");
        }
        // Without a condition, a job is skipped with the ones it needs.
        let skipped = match condition {
            Some(condition) => {
                condition.contains(NOT_CLOSED)
                    || condition.contains("github.event_name != 'pull_request'")
                    || condition.contains("startsWith(github.ref, 'refs/tags/')")
            }
            None => needs,
        };
        if !skipped {
            problems.push(format!("job `{job}` needs `if: {NOT_CLOSED}`"));
        }
        if condition.is_some_and(|condition| condition.contains("always()")) {
            problems.push(format!(
                "job `{job}`: `always()` runs even when cancelled; use `!cancelled()`"
            ));
        }
    }
    problems
}

/// The name of the job that starts on `line`.
fn job_name(line: &str) -> Option<&str> {
    let name = line.strip_prefix("  ")?.strip_suffix(':')?;
    name.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_')
        .then_some(name)
}

#[cfg(test)]
mod tests {
    use super::*;

    const GOOD: &str = "\
on:
  pull_request:
    types: [opened, synchronize, reopened, closed]
concurrency:
  group: ci-${{ github.event.pull_request.number || github.ref }}
  cancel-in-progress: true
jobs:
  build:
    if: github.event.action != 'closed'
    runs-on: ubuntu-latest
  after:
    needs: build
    runs-on: ubuntu-latest
  verdict:
    needs: build
    if: ${{ !cancelled() && github.event.action != 'closed' }}
    steps:
      - if: always()
";

    #[test]
    fn a_workflow_that_stops_has_no_problem() {
        assert_eq!(workflow_problems(GOOD), Vec::<String>::new());
    }

    #[test]
    fn what_would_keep_running_is_named() {
        let without = |from: &str, to: &str| {
            assert!(GOOD.contains(from));
            workflow_problems(&GOOD.replacen(from, to, 1)).join("\n")
        };
        assert!(without(", closed]", "]").contains("types:"));
        assert!(without("github.event.pull_request.number || ", "").contains("group"));
        assert!(without("  cancel-in-progress: true\n", "").contains("cancel-in-progress"));
        assert!(without("    if: github.event.action != 'closed'\n", "").contains("`build`"));
        let always = without(
            "${{ !cancelled() && github.event.action != 'closed' }}",
            "always()",
        );
        assert!(always.contains("`verdict` needs"));
        assert!(always.contains("use `!cancelled()`"));
    }

    #[test]
    fn the_repository_s_workflows_stop() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
        assert!(check(&root).expect("workflows that stop") >= 9);
    }
}
