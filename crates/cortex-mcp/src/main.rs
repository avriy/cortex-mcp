use tracing_subscriber::EnvFilter;

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    // CRITICAL for stdio MCP servers: stdout carries JSON-RPC 2.0 frames exclusively;
    // all diagnostic tracing MUST be written to stderr.
    tracing_subscriber::fmt()
        .with_env_filter(
            EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("warn")),
        )
        .with_writer(std::io::stderr)
        .with_ansi(false)
        .init();

    cortex_mcp::run_stdio_server().await
}
