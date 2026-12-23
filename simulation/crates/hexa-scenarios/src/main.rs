//! `hexa-scenarios [ids…|all] [--out DIR] [--seed N] [--no-record]`
//!
//! Runs scenarios, prints a summary, writes `<out>/results/<id>.json`, `<out>/recordings/<id>.jsonl`
//! and `<out>/summary.md`. Exit code 1 if any criterion fails.

use std::fs;
use std::path::PathBuf;

use hexa_scenarios::{RunOptions, build, catalog, params, run};

fn main() {
    let mut ids: Vec<String> = Vec::new();
    let mut out = PathBuf::from("simulation/output");
    let mut seed = 1u64;
    let mut record = true;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--out" => out = PathBuf::from(args.next().expect("--out DIR")),
            "--seed" => seed = args.next().expect("--seed N").parse().expect("seed is a number"),
            "--no-record" => record = false,
            _ => ids.push(a),
        }
    }
    if ids.is_empty() || ids.iter().any(|i| i == "all") {
        ids = catalog::all().into_iter().map(|(k, _)| k.to_string()).collect();
    }
    let p = params::load();
    let mass_src = if p.notes.iter().any(|n| n.contains("mass:mass_kg")) {
        "ASSUMED fallback, CAD mass properties missing"
    } else {
        "engineering/generated/module_mass_properties.json (CAD)"
    };
    println!("module mass {:.4} kg from {mass_src}", p.module.mass);
    fs::create_dir_all(out.join("results")).expect("create results dir");
    fs::create_dir_all(out.join("recordings")).expect("create recordings dir");
    let mut summary =
        String::from("# Scenario results (simulated)\n\n| ID | Scenario | Result | Sim time | Wall time |\n|---|---|---|---|---|\n");
    let mut failed = 0;
    for id in &ids {
        let Some(setup) = build(id, &p, seed) else {
            eprintln!("unknown scenario {id}");
            failed += 1;
            continue;
        };
        let r = run(setup, &RunOptions { record, ..Default::default() }, p.notes.clone());
        println!("{} {} — {}", r.id, if r.passed { "PASS" } else { "FAIL" }, r.title);
        for c in &r.criteria {
            println!("    [{}] {} ({}) — {}", if c.passed { "x" } else { " " }, c.name, c.verifies, c.detail);
        }
        println!("    sim {:.1} s in {:.1} s wall", r.metrics.sim_time, r.metrics.wall_time);
        summary.push_str(&format!(
            "| {} | {} | {} | {:.1} s | {:.1} s |\n",
            r.id,
            r.title,
            if r.passed { "PASS" } else { "FAIL" },
            r.metrics.sim_time,
            r.metrics.wall_time
        ));
        if !r.passed {
            failed += 1;
        }
        fs::write(out.join("results").join(format!("{}.json", r.id)), serde_json::to_string_pretty(&r).expect("serialise"))
            .expect("write result");
        if let Some(rec) = &r.recording {
            fs::write(out.join("recordings").join(format!("{}.jsonl", r.id)), rec.to_jsonl()).expect("write recording");
        }
    }
    fs::write(out.join("summary.md"), summary).expect("write summary");
    std::process::exit(if failed > 0 { 1 } else { 0 });
}
