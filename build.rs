fn main() {
    let mut proto_files = get_proto_files("proto/foxglove").unwrap();
    proto_files.extend_from_slice(&get_proto_files("proto/hopper").unwrap());

    prost_reflect_build::Builder::new()
        .descriptor_pool("crate::DESCRIPTOR_POOL")
        .compile_protos(&proto_files, &["./proto"])
        .unwrap();

    embed_web_assets();
}

/// Generate a list of the built frontend files in `web/dist` for `src/web/assets.rs`
///
/// The frontend is built separately with `make web` (or in the Docker build).
/// Without it the binary serves a page saying so.
fn embed_web_assets() {
    let dist = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("web/dist");
    println!("cargo:rerun-if-changed=web/dist");

    let mut entries = String::new();
    if dist.join("index.html").is_file() {
        let mut files: Vec<_> = walk_files(&dist);
        files.sort();
        for file in files {
            let relative = file
                .strip_prefix(&dist)
                .unwrap()
                .to_string_lossy()
                .replace('\\', "/");
            entries.push_str(&format!(
                "    ({relative:?}, include_bytes!({:?})),\n",
                file.to_string_lossy()
            ));
        }
    } else {
        println!("cargo:warning=web/dist not found, run `make web` to build the web interface");
        entries.push_str(&format!(
            "    (\"index.html\", {:?}.as_bytes()),\n",
            "<!doctype html><title>Hopper</title>\
             <p>The web interface wasn't built. Run <code>make web</code> and rebuild.</p>"
        ));
    }

    let out = std::path::Path::new(&std::env::var("OUT_DIR").unwrap()).join("web_assets.rs");
    std::fs::write(
        out,
        format!("pub static ASSETS: &[(&str, &[u8])] = &[\n{entries}];\n"),
    )
    .unwrap();
}

fn walk_files(dir: &std::path::Path) -> Vec<std::path::PathBuf> {
    let mut files = Vec::new();
    for entry in std::fs::read_dir(dir).unwrap().flatten() {
        let path = entry.path();
        if path.is_dir() {
            files.extend(walk_files(&path));
        } else {
            files.push(path);
        }
    }
    files
}

fn get_proto_files(dir: &str) -> std::io::Result<Vec<String>> {
    let mut files = Vec::new();

    for entry in std::fs::read_dir(dir)?.flatten() {
        // If the entry is a file and its extension is 'proto'
        if entry.path().is_file() && entry.path().extension() == Some(std::ffi::OsStr::new("proto"))
        {
            // Add the file name to the list
            files.push(String::from(entry.path().to_string_lossy()));
        }
    }

    Ok(files)
}
