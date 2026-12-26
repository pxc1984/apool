use std::fs;
use std::path::Path;

pub const HEADER: &str = "# apool-sim — шар с внутренней массой на rapier3d\n";

pub fn emit(id: &str, body: &str) {
    println!("{body}");
    write(id, body);
}

/// Same as `emit`, but a section that does not exist yet lands at the TOP of the
/// document, right under the header — for the owner-facing summary, which nobody
/// should have to scroll to the end to find.
pub fn emit_top(id: &str, body: &str) {
    println!("{body}");
    write_top(id, body);
}

pub fn write_top(id: &str, body: &str) {
    let path = Path::new("results.md");
    let doc = match fs::read_to_string(path) {
        Ok(d) => d,
        Err(_) => HEADER.to_string(),
    };
    let doc = if doc.contains("# apool-sim") {
        doc
    } else {
        format!("{HEADER}\n{doc}")
    };
    let begin = format!("<!-- BEGIN:{id} -->");
    let end = format!("<!-- END:{id} -->");
    let section = format!("{begin}\n{}\n{end}", body.trim_end());
    let out = if let (Some(a), Some(b)) = (doc.find(&begin), doc.find(&end)) {
        let mut d = doc.clone();
        d.replace_range(a..b + end.len(), &section);
        d
    } else {
        let cut = doc.find('\n').map(|i| i + 1).unwrap_or(doc.len());
        format!("{}\n{section}\n{}", &doc[..cut], &doc[cut..])
    };
    fs::write(path, out).expect("write results.md");
}

/// Same as `emit` without the stdout copy — used for checkpoints during a long
/// sweep, so an interrupted run still leaves a coherent section on disk.
pub fn write(id: &str, body: &str) {
    let path = Path::new("results.md");
    let mut doc = match fs::read_to_string(path) {
        Ok(d) => d,
        Err(_) => HEADER.to_string(),
    };
    if !doc.contains("# apool-sim") {
        doc = format!("{HEADER}\n{doc}");
    }
    let begin = format!("<!-- BEGIN:{id} -->");
    let end = format!("<!-- END:{id} -->");
    let section = format!("{begin}\n{}\n{end}", body.trim_end());
    if let (Some(a), Some(b)) = (doc.find(&begin), doc.find(&end)) {
        doc.replace_range(a..b + end.len(), &section);
    } else {
        if !doc.ends_with('\n') {
            doc.push('\n');
        }
        doc.push('\n');
        doc.push_str(&section);
        doc.push('\n');
    }
    fs::write(path, doc).expect("write results.md");
}

pub fn table(headers: &[&str], rows: &[Vec<String>]) -> String {
    let mut col = vec![0usize; headers.len()];
    for (i, h) in headers.iter().enumerate() {
        col[i] = h.chars().count();
    }
    for r in rows {
        for (i, c) in r.iter().enumerate() {
            col[i] = col[i].max(c.chars().count());
        }
    }
    let line = |cells: Vec<String>| -> String {
        let mut s = String::from("|");
        for (i, c) in cells.iter().enumerate() {
            s.push(' ');
            s.push_str(&format!("{:<w$}", c, w = col[i]));
            s.push_str(" |");
        }
        s.push('\n');
        s
    };
    let mut out = String::new();
    out.push_str(&line(headers.iter().map(|h| h.to_string()).collect()));
    out.push('|');
    for (i, _) in headers.iter().enumerate() {
        out.push_str(&format!("{}|", "-".repeat(col[i] + 2)));
        let _ = i;
    }
    out.push('\n');
    for r in rows {
        out.push_str(&line(r.clone()));
    }
    out
}
