//! `qc-proto`: Quad Cortex control protocol framing, embedded protobuf descriptors
//! (`CorOS 4.0` & `4.1`), JSON <-> `DynamicMessage` codecs, and searchable `ModelRepo.xml` catalog.

#![forbid(unsafe_code)]

// Reference `anyhow` so workspace-declared dependency triggers zero unused-crate warnings.
use anyhow as _;

pub mod catalog;
pub mod descriptors;
pub mod error;
pub mod framing;
pub mod gzip;

pub use catalog::{
    Catalog, CategorySummary, MODEL_REPO_XML, ModelEntry, ParameterSpec, categories,
    find as find_models, io_level_from_db, io_level_range, io_level_to_db, lookup as lookup_model,
    name_of as model_name_of, to_display, to_norm,
};
pub use descriptors::{
    ACTION, ACTION_TABLE, CMD_TO_NAME, COMMAND_TABLE, DESCRIPTORS_4_0_BYTES,
    DESCRIPTORS_4_1_BYTES, JsonOptions, NAME_TO_CMD, PACKAGE, ProtocolVersion, action,
    action_by_name, action_name, build_connection, build_keep_alive, build_read_request,
    build_reset_comms_buffers, cmd_to_name, decode_dynamic, decode_json_message, descriptor_pool,
    dynamic_to_json, dynamic_to_json_with_options, encode_dynamic, encode_json_message,
    extract_request_id, get_request_id, json_to_dynamic, load_descriptor_pool, message_descriptor,
    message_descriptor_by_name, name_to_cmd, set_request_id,
};
pub use error::{ProtoError, Result};
pub use framing::{
    CHUNK_MAX, DEFAULT_MAX_REASSEMBLY_BYTES, DecodedMessage, FLAG_FIRST, FLAG_LAST, FLAG_MIDDLE,
    FLAG_SINGLE, REPORT_BUF_SIZE, REPORT_HOST_TO_QC, REPORT_QC_TO_HOST, REPORT_SIZE, Reassembler,
    TRAILER_SIZE, decode_message, decode_message_bounded, encode_message, encode_named_message,
    message_to_report_arrays, message_to_reports,
};
pub use gzip::{DEFAULT_MAX_DECOMPRESSED_BYTES, GZIP_MAGIC, crc32, gunzip, gunzip_bounded, gzip_bytes};
