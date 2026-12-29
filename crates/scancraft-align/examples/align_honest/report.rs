//! Compare the same moving passes, so a new Good cannot hide a lost one.
use serde_json::Value;
use std::collections::BTreeMap;
use std::io::{BufRead, BufReader};

fn label(r: &Value) -> &'static str {
    let (Some(angle), Some(mm)) = (r["deg"].as_f64(), r["mm"].as_f64()) else {
        return "not placed";
    };
    // As in near_ties and real_data_scraper.
    match (angle <= 1.0 && mm <= 1.5, r["good"].as_bool().unwrap()) {
        (true, true) => "right Good",
        (true, false) => "right other",
        (false, true) => "wrong Good",
        (false, false) => "wrong other",
    }
}

fn read(path: &str) -> BTreeMap<(u64, u64), Value> {
    let mut rows = BTreeMap::new();
    for line in BufReader::new(std::fs::File::open(path).unwrap()).lines() {
        let row: Value = serde_json::from_str(&line.unwrap()).unwrap();
        let key = (row["id"].as_u64().unwrap(), row["k"].as_u64().unwrap());
        assert!(rows.insert(key, row).is_none(), "duplicate pass {key:?}");
    }
    println!("{path}");
    for scans in [2, 3, 0] {
        let mut counts = BTreeMap::new();
        let mut time = 0.;
        for row in rows.values().filter(|r| scans == 0 || r["scans"] == scans) {
            let r = &row["result"];
            *counts.entry(label(r)).or_insert(0) += 1;
            time += r["seconds"].as_f64().unwrap();
        }
        let name = match scans {
            2 => "pairs",
            3 => "triples",
            _ => "all",
        };
        println!("{name} {counts:?} {time:.2} s");
    }
    rows
}

pub fn compare(path: &str, other: Option<String>) {
    let before = read(path);
    let Some(other) = other else { return };
    let after = read(&other);
    assert!(before.keys().eq(after.keys()), "different passes");
    let mut changes = BTreeMap::new();
    for (key, mut a) in before {
        let mut b = after[&key].clone();
        let old = label(&a["result"].take());
        let new = label(&b["result"].take());
        assert_eq!(a, b, "different scenes at {key:?}");
        if old != new {
            println!("{key:?} {} {old} -> {new}", a["part"]);
            *changes.entry((old, new)).or_insert(0) += 1;
        }
    }
    println!("{changes:?}");
}
