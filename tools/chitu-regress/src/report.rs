// SPDX-License-Identifier: GPL-3.0-or-later
//! Structured regression reporting (ANSI console table, JSON, and Markdown acceptance report).

use anyhow::{Context, Result};
use chrono::Local;
use serde::{Deserialize, Serialize};
use std::fmt::Write as _;
use std::fs;
use std::io::IsTerminal;
use std::path::Path;
use std::time::Instant;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "UPPERCASE")]
pub enum CheckStatus {
    Pass,
    Fail,
    Skip,
}

impl CheckStatus {
    pub fn as_str(&self) -> &'static str {
        match self {
            CheckStatus::Pass => "PASS",
            CheckStatus::Fail => "FAIL",
            CheckStatus::Skip => "SKIP",
        }
    }

    pub fn md_badge(&self) -> &'static str {
        match self {
            CheckStatus::Pass => "PASS",
            CheckStatus::Fail => "**FAIL**",
            CheckStatus::Skip => "SKIP",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CheckResult {
    pub id: String,
    pub title: String,
    pub status: CheckStatus,
    pub detail: String,
    pub duration_ms: u64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SuiteReport {
    pub suite: String,
    pub transport: String,
    pub passed: usize,
    pub failed: usize,
    pub skipped: usize,
    pub duration_ms: u64,
    pub checks: Vec<CheckResult>,
}

impl SuiteReport {
    pub fn new(suite: impl Into<String>, transport: impl Into<String>) -> Self {
        Self {
            suite: suite.into(),
            transport: transport.into(),
            passed: 0,
            failed: 0,
            skipped: 0,
            duration_ms: 0,
            checks: Vec::new(),
        }
    }

    pub fn push(&mut self, check: CheckResult) {
        match check.status {
            CheckStatus::Pass => self.passed += 1,
            CheckStatus::Fail => self.failed += 1,
            CheckStatus::Skip => self.skipped += 1,
        }
        self.duration_ms = self.duration_ms.saturating_add(check.duration_ms);
        self.checks.push(check);
    }

    pub fn record_pass(
        &mut self,
        id: impl Into<String>,
        title: impl Into<String>,
        detail: impl Into<String>,
        duration_ms: u64,
    ) {
        let check = CheckResult {
            id: id.into(),
            title: title.into(),
            status: CheckStatus::Pass,
            detail: detail.into(),
            duration_ms,
        };
        print_live_check(&check);
        self.push(check);
    }

    pub fn record_fail(
        &mut self,
        id: impl Into<String>,
        title: impl Into<String>,
        detail: impl Into<String>,
        duration_ms: u64,
    ) {
        let check = CheckResult {
            id: id.into(),
            title: title.into(),
            status: CheckStatus::Fail,
            detail: detail.into(),
            duration_ms,
        };
        print_live_check(&check);
        self.push(check);
    }

    pub fn record_skip(
        &mut self,
        id: impl Into<String>,
        title: impl Into<String>,
        detail: impl Into<String>,
    ) {
        let check = CheckResult {
            id: id.into(),
            title: title.into(),
            status: CheckStatus::Skip,
            detail: detail.into(),
            duration_ms: 0,
        };
        print_live_check(&check);
        self.push(check);
    }

    pub fn run_check<F>(&mut self, id: &str, title: &str, f: F)
    where
        F: FnOnce() -> Result<String>,
    {
        let t0 = Instant::now();
        match f() {
            Ok(detail) => {
                self.record_pass(id, title, detail, t0.elapsed().as_millis() as u64);
            }
            Err(err) => {
                self.record_fail(id, title, format!("{err:#}"), t0.elapsed().as_millis() as u64);
            }
        }
    }

    pub fn all_passed(&self) -> bool {
        self.failed == 0
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RegressionReport {
    pub tool: String,
    pub tool_version: String,
    pub generated_at: String,
    pub os: String,
    pub arch: String,
    pub suites: Vec<SuiteReport>,
    pub total_passed: usize,
    pub total_failed: usize,
    pub total_skipped: usize,
}

impl RegressionReport {
    pub fn new() -> Self {
        Self {
            tool: "chitu-regress".to_string(),
            tool_version: env!("CARGO_PKG_VERSION").to_string(),
            generated_at: Local::now().to_rfc3339(),
            os: std::env::consts::OS.to_string(),
            arch: std::env::consts::ARCH.to_string(),
            suites: Vec::new(),
            total_passed: 0,
            total_failed: 0,
            total_skipped: 0,
        }
    }

    pub fn add_suite(&mut self, suite: SuiteReport) {
        self.total_passed += suite.passed;
        self.total_failed += suite.failed;
        self.total_skipped += suite.skipped;
        self.suites.push(suite);
    }

    pub fn all_passed(&self) -> bool {
        self.total_failed == 0
    }

    pub fn to_markdown(&self) -> String {
        let mut md = String::new();
        let overall = if self.all_passed() { "PASS" } else { "FAIL" };
        let _ = writeln!(md, "# chitu-pro2-cfw Functional Regression Report\n");
        let _ = writeln!(md, "- **Overall Verdict**: `{overall}`");
        let _ = writeln!(md, "- **Generated At**: `{}`", self.generated_at);
        let _ = writeln!(md, "- **Host Platform**: `{}` / `{}`", self.os, self.arch);
        let _ = writeln!(md, "- **Tool**: `{} v{}`", self.tool, self.tool_version);
        let _ = writeln!(
            md,
            "- **Totals**: {} passed, {} failed, {} skipped\n",
            self.total_passed, self.total_failed, self.total_skipped
        );

        for s in &self.suites {
            let _ = writeln!(
                md,
                "## Suite: `{}` ({}) — {} pass / {} fail / {} skip ({} ms)\n",
                s.suite, s.transport, s.passed, s.failed, s.skipped, s.duration_ms
            );
            let _ = writeln!(md, "| ID | Check | Status | Time (ms) | Detail |");
            let _ = writeln!(md, "| --- | --- | :---: | ---: | --- |");
            for c in &s.checks {
                let clean_detail = c.detail.replace('\n', " ").replace('|', "\\|");
                let _ = writeln!(
                    md,
                    "| `{}` | {} | {} | {} | {} |",
                    c.id,
                    c.title.replace('|', "\\|"),
                    c.status.md_badge(),
                    c.duration_ms,
                    clean_detail
                );
            }
            let _ = writeln!(md);
        }
        md
    }

    pub fn write_json(&self, path: &Path) -> Result<()> {
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)
                    .with_context(|| format!("creating directory {}", parent.display()))?;
            }
        }
        let body = serde_json::to_string_pretty(self)?;
        fs::write(path, body).with_context(|| format!("writing JSON report to {}", path.display()))
    }

    pub fn write_markdown(&self, path: &Path) -> Result<()> {
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)
                    .with_context(|| format!("creating directory {}", parent.display()))?;
            }
        }
        let body = self.to_markdown();
        fs::write(path, body)
            .with_context(|| format!("writing Markdown report to {}", path.display()))
    }

    pub fn print_summary(&self) {
        let color = use_ansi_color();
        println!("{}", "=".repeat(78));
        for s in &self.suites {
            let status_tag = if !s.all_passed() {
                paint(color, "\x1b[31mFAIL\x1b[0m", "FAIL")
            } else if s.passed == 0 && s.skipped > 0 {
                paint(color, "\x1b[33mSKIP\x1b[0m", "SKIP")
            } else {
                paint(color, "\x1b[32mPASS\x1b[0m", "PASS")
            };
            println!(
                "[{}] {:<12} ({:<18})  pass={:<2} fail={:<2} skip={:<2}  ({} ms)",
                status_tag, s.suite, s.transport, s.passed, s.failed, s.skipped, s.duration_ms
            );
        }
        println!("{}", "-".repeat(78));
        let verdict = if self.all_passed() {
            paint(color, "\x1b[1;32mOVERALL: PASS\x1b[0m", "OVERALL: PASS")
        } else {
            paint(color, "\x1b[1;31mOVERALL: FAIL\x1b[0m", "OVERALL: FAIL")
        };
        println!(
            "{}  (passed={}, failed={}, skipped={})",
            verdict, self.total_passed, self.total_failed, self.total_skipped
        );
        println!("{}", "=".repeat(78));
    }
}

impl Default for RegressionReport {
    fn default() -> Self {
        Self::new()
    }
}

fn use_ansi_color() -> bool {
    std::env::var_os("NO_COLOR").is_none() && std::io::stdout().is_terminal()
}

fn paint<'a>(color: bool, colored: &'a str, plain: &'a str) -> &'a str {
    if color {
        colored
    } else {
        plain
    }
}

pub fn print_live_check(c: &CheckResult) {
    let color = use_ansi_color();
    let plain = c.status.as_str();
    let tag = match c.status {
        CheckStatus::Pass => paint(color, "\x1b[32mPASS\x1b[0m", plain),
        CheckStatus::Fail => paint(color, "\x1b[31mFAIL\x1b[0m", plain),
        CheckStatus::Skip => paint(color, "\x1b[33mSKIP\x1b[0m", plain),
    };
    println!("[{}] {:<6} {}: {}", tag, c.id, c.title, c.detail);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn report_counts_and_markdown_render() {
        let mut rpt = RegressionReport::new();
        let mut s = SuiteReport::new("hil", "CDC COM3");
        s.push(CheckResult {
            id: "G1".into(),
            title: "Clock & Timer0".into(),
            status: CheckStatus::Pass,
            detail: "CPU=96MHz LSB=32MHz".into(),
            duration_ms: 1200,
        });
        s.push(CheckResult {
            id: "G3".into(),
            title: "WS2812 Reset".into(),
            status: CheckStatus::Fail,
            detail: "pa7=11us | < 300us".into(),
            duration_ms: 10,
        });
        s.push(CheckResult {
            id: "G8".into(),
            title: "BT EDR".into(),
            status: CheckStatus::Skip,
            detail: "not paired".into(),
            duration_ms: 0,
        });
        rpt.add_suite(s);

        assert_eq!(rpt.total_passed, 1);
        assert_eq!(rpt.total_failed, 1);
        assert_eq!(rpt.total_skipped, 1);
        assert!(!rpt.all_passed());

        let md = rpt.to_markdown();
        assert!(md.contains("Overall Verdict**: `FAIL`"));
        assert!(md.contains("pa7=11us \\| < 300us"));
        assert!(md.contains("| `G1` | Clock & Timer0 | PASS | 1200 |"));

        let json = serde_json::to_string(&rpt).unwrap();
        let back: RegressionReport = serde_json::from_str(&json).unwrap();
        assert_eq!(back.total_failed, 1);
        assert_eq!(back.suites[0].checks.len(), 3);
    }
}
