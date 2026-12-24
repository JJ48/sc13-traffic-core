//! The report writer: Markdown tables for files under `docs/`.

use std::fmt::Write as _;
use std::path::Path;

/// A Markdown document built section by section.
#[derive(Default)]
pub struct Report {
    out: String,
}

/// One table: a header row and rows of cells, all already formatted.
pub struct Table {
    header: Vec<String>,
    rows: Vec<Vec<String>>,
}

impl Table {
    pub fn new<S: AsRef<str>>(header: &[S]) -> Self {
        Table {
            header: header.iter().map(|s| s.as_ref().to_string()).collect(),
            rows: Vec::new(),
        }
    }

    pub fn row<S: ToString>(&mut self, cells: &[S]) -> &mut Self {
        assert_eq!(
            cells.len(),
            self.header.len(),
            "a row has as many cells as the header"
        );
        self.rows
            .push(cells.iter().map(|c| c.to_string()).collect());
        self
    }

    pub fn len(&self) -> usize {
        self.rows.len()
    }

    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }

    pub fn to_markdown(&self) -> String {
        let esc = |s: &str| s.replace('|', "\\|");
        let mut s = String::new();
        let _ = writeln!(
            s,
            "| {} |",
            self.header
                .iter()
                .map(|h| esc(h))
                .collect::<Vec<_>>()
                .join(" | ")
        );
        let _ = writeln!(
            s,
            "|{}|",
            self.header
                .iter()
                .map(|_| "---")
                .collect::<Vec<_>>()
                .join("|")
        );
        for r in &self.rows {
            let _ = writeln!(
                s,
                "| {} |",
                r.iter().map(|c| esc(c)).collect::<Vec<_>>().join(" | ")
            );
        }
        s
    }
}

impl Report {
    pub fn new(title: &str) -> Self {
        let mut r = Report::default();
        let _ = writeln!(r.out, "# {title}\n");
        r
    }

    pub fn heading(&mut self, text: &str) -> &mut Self {
        let _ = writeln!(self.out, "## {text}\n");
        self
    }

    pub fn para(&mut self, text: &str) -> &mut Self {
        let _ = writeln!(self.out, "{text}\n");
        self
    }

    pub fn table(&mut self, t: &Table) -> &mut Self {
        let _ = writeln!(self.out, "{}", t.to_markdown());
        self
    }

    pub fn as_str(&self) -> &str {
        &self.out
    }

    pub fn write_to(&self, path: &Path) -> std::io::Result<()> {
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        std::fs::write(path, &self.out)
    }
}

/// Format a number with a fixed number of decimals.
pub fn f(x: f64, decimals: usize) -> String {
    format!("{x:.decimals$}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_markdown() {
        let mut t = Table::new(&["a", "b|c"]);
        t.row(&[1, 2]).row(&[3, 4]);
        let md = t.to_markdown();
        assert_eq!(md, "| a | b\\|c |\n|---|---|\n| 1 | 2 |\n| 3 | 4 |\n");
    }
}
