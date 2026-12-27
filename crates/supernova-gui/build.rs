fn main() {
    let emit_debug = std::env::var("PROFILE").as_deref() == Ok("debug");
    let config = slint_build::CompilerConfiguration::new()
        .embed_resources(slint_build::EmbedResourcesKind::EmbedFiles)
        .with_debug_info(emit_debug);
    slint_build::compile_with_config("ui/main.slint", config)
        .expect("failed to compile ui/main.slint");
}
