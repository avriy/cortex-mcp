use thiserror::Error;

/// Errors returned by `qc-proto` framing, descriptor, compression, and catalog operations.
#[derive(Debug, Error)]
pub enum ProtoError {
    #[error("message frame too short ({len} bytes; need at least 8-byte trailer)")]
    FrameTooShort { len: usize },

    #[error("invalid HID report: {reason}")]
    InvalidReport { reason: String },

    #[error(
        "reassembly buffer overflow: attempted {attempted} bytes exceeds max {max_bytes} bytes"
    )]
    ReassemblyOverflow { max_bytes: usize, attempted: usize },

    #[error("gzip decompression exceeded maximum size ({max_bytes} bytes)")]
    DecompressedTooLarge { max_bytes: usize },

    #[error("gzip decode error: {0}")]
    GzipDecode(String),

    #[error("unknown command id: {0}")]
    UnknownCommandId(u16),

    #[error("unknown command name: {0:?}")]
    UnknownCommandName(String),

    #[error("unknown feature gate: {0:?}")]
    UnknownFeature(String),

    #[error("{what} needs CorOS {required} or newer; active protocol generation is {active}")]
    UnsupportedFeature {
        what: String,
        required: &'static str,
        active: &'static str,
    },

    #[error("descriptor decode error: {0}")]
    DescriptorPool(#[from] prost_reflect::DescriptorError),

    #[error("protobuf decode error: {0}")]
    ProtobufDecode(#[from] prost::DecodeError),

    #[error("protobuf message type {0:?} not found in descriptor pool ({1})")]
    MessageDescriptorNotFound(String, &'static str),

    #[error("unknown field {field:?} on message {message}")]
    UnknownField { message: String, field: String },

    #[error("invalid JSON value for {context}: {reason}")]
    JsonConversion { context: String, reason: String },

    #[error("catalog XML parse error: {0}")]
    CatalogXml(String),
}

pub type Result<T> = std::result::Result<T, ProtoError>;
