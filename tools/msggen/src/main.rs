//! msggen: generates the C++ and Rust packet codecs, the message reference and
//! the cross-language golden vectors from `interface/messages.toml`.
//!
//! ```text
//! cargo run -p msggen            # regenerate everything
//! cargo run -p msggen -- --check # fail if any generated file is stale
//! ```

mod cpp;
mod docs;
mod golden;
mod rust;
mod schema;

use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use anyhow::{Context, Result};
use clap::Parser;

use crate::schema::Schema;

#[derive(Debug, Parser)]
#[command(version, about = "hoverslam interface code generator")]
struct Cli {
    /// Repository root. Defaults to the workspace this binary was built from.
    #[arg(long)]
    root: Option<PathBuf>,
    /// Schema path, relative to the root.
    #[arg(long, default_value = "interface/messages.toml")]
    schema: PathBuf,
    /// Do not write; exit 1 if any generated file differs from the committed one.
    #[arg(long)]
    check: bool,
    /// Print the canonical layout string that the schema hash is computed from.
    #[arg(long)]
    print_canonical: bool,
}

/// Every generated file as (repo-relative path, contents).
fn render(schema: &Schema) -> Vec<(&'static str, String)> {
    let goldens: Vec<_> = schema
        .messages
        .iter()
        .enumerate()
        .map(|(i, m)| golden::build(schema, i, m))
        .collect();
    vec![
        (
            "fsw/include/hoverslam/msgs/wire.hpp",
            cpp::WIRE_HPP.to_string(),
        ),
        (
            "fsw/include/hoverslam/msgs/messages.hpp",
            cpp::messages_hpp(schema),
        ),
        (
            "fsw/tests/generated/golden_vectors.hpp",
            cpp::golden_hpp(schema, &goldens),
        ),
        (
            "crates/hs-msgs/src/generated.rs",
            rust::generated_rs(schema),
        ),
        (
            "crates/hs-msgs/tests/golden_vectors/mod.rs",
            rust::golden_rs(schema, &goldens),
        ),
        (
            "interface/golden/vectors.toml",
            docs::golden_toml(schema, &goldens),
        ),
        ("docs/messages.md", docs::messages_md(schema)),
    ]
}

fn default_root() -> PathBuf {
    // tools/msggen -> repo root
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn run(cli: &Cli) -> Result<bool> {
    let root = cli.root.clone().unwrap_or_else(default_root);
    let schema_path = root.join(&cli.schema);
    let text = fs::read_to_string(&schema_path)
        .with_context(|| format!("reading {}", schema_path.display()))?;
    // Hash and parse independent of checkout line endings.
    let schema = Schema::parse(&text.replace("\r\n", "\n"))?;
    if cli.print_canonical {
        print!("{}", schema.canonical());
        return Ok(true);
    }

    let mut clean = true;
    for (rel, contents) in render(&schema) {
        let path = root.join(rel);
        let current = fs::read_to_string(&path)
            .ok()
            .map(|s| s.replace("\r\n", "\n"));
        if current.as_deref() == Some(contents.as_str()) {
            continue;
        }
        if cli.check {
            eprintln!("stale: {rel}");
            clean = false;
        } else {
            if let Some(dir) = path.parent() {
                fs::create_dir_all(dir).with_context(|| format!("creating {}", dir.display()))?;
            }
            fs::write(&path, contents).with_context(|| format!("writing {}", path.display()))?;
            println!("wrote {rel}");
        }
    }
    if cli.check && !clean {
        eprintln!("generated files are out of date; run `cargo run -p msggen`");
    }
    println!(
        "schema: {} messages, {} enums, hash 0x{:016X}",
        schema.messages.len(),
        schema.enums.len(),
        schema.hash
    );
    Ok(clean)
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    match run(&cli) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(e) => {
            eprintln!("msggen: {e:#}");
            ExitCode::from(2)
        }
    }
}
