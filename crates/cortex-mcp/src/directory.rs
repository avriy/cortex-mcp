//! On-device Quad Cortex DIRECTORY (`File` command `4`) structuring, search, and empty-slot safety.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};
use serde_json::{Value as JsonValue, json};

use crate::preset::bank_label;

/// Single file entry within a Quad Cortex directory folder (`presets`, `irs`, or `captures`).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DirectoryFile {
    pub index: u32,
    pub name: String,
    pub key: String,
    #[serde(default)]
    pub cloud_id: String,
    #[serde(default)]
    pub author: String,
    #[serde(default)]
    pub version: String,
    #[serde(default)]
    pub instrument: i32,
    #[serde(default)]
    pub is_readonly: bool,
    #[serde(default)]
    pub date_ms: i64,
}

/// Folder within a Quad Cortex directory category.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DirectoryFolder {
    pub key: String,
    pub name: String,
    #[serde(default)]
    pub is_factory: bool,
    #[serde(default)]
    pub is_downloads: bool,
    #[serde(default)]
    pub is_user_default: bool,
    #[serde(default)]
    pub files: Vec<DirectoryFile>,
}

/// Complete structured on-device directory across `presets` (`type=0`), `irs` (`type=1`), and `captures` (`type=2`).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DirectoryCatalog {
    #[serde(default)]
    pub presets: Vec<DirectoryFolder>,
    #[serde(default)]
    pub irs: Vec<DirectoryFolder>,
    #[serde(default)]
    pub captures: Vec<DirectoryFolder>,
}

/// Flattened search hit returned by `DirectoryCatalog::search`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DirectoryHit {
    pub name: String,
    pub category: String,
    pub folder_name: String,
    pub setlist_key: String,
    pub position: u32,
    pub is_factory: bool,
    pub is_downloads: bool,
    pub downloads_cloud_id: String,
    pub author: String,
    pub key: String,
}

impl DirectoryCatalog {
    /// Construct a `DirectoryCatalog` from a sequence of decoded `FileMessage` JSON objects.
    pub fn from_file_messages(messages: &[JsonValue]) -> Self {
        let mut presets_map: BTreeMap<String, DirectoryFolder> = BTreeMap::new();
        let mut irs_map: BTreeMap<String, DirectoryFolder> = BTreeMap::new();
        let mut captures_map: BTreeMap<String, DirectoryFolder> = BTreeMap::new();

        for msg in messages {
            // In proto3, `type = 0` (`presets`) may be omitted when default values are elided.
            let file_type = msg.get("type").and_then(JsonValue::as_i64).unwrap_or(0);
            let Some(fo) = msg.get("folder").and_then(JsonValue::as_object) else {
                continue;
            };
            let key = fo
                .get("key")
                .and_then(JsonValue::as_str)
                .unwrap_or("")
                .to_string();
            if key.is_empty() {
                continue;
            }
            let name = fo
                .get("name")
                .and_then(JsonValue::as_str)
                .unwrap_or("")
                .to_string();
            let is_factory = fo
                .get("is_factory")
                .and_then(JsonValue::as_bool)
                .unwrap_or(false);
            let is_downloads = fo
                .get("is_downloads")
                .and_then(JsonValue::as_bool)
                .unwrap_or(false);
            let is_user_default = fo
                .get("is_user_default")
                .and_then(JsonValue::as_bool)
                .unwrap_or(false);

            let files: Vec<DirectoryFile> = fo
                .get("files")
                .and_then(JsonValue::as_array)
                .map(|arr| {
                    arr.iter()
                        .enumerate()
                        .map(|(pos, f)| DirectoryFile {
                            // Whole-read indexing rule (`PROTOCOL.md` §5): array position IS the slot index,
                            // unless sparse single-item delta specifies a non-zero `index`.
                            index: if arr.len() == 1 {
                                f.get("index")
                                    .and_then(JsonValue::as_i64)
                                    .filter(|&i| i >= 0)
                                    .map(|i| i as u32)
                                    .unwrap_or(pos as u32)
                            } else {
                                pos as u32
                            },
                            name: f
                                .get("name")
                                .and_then(JsonValue::as_str)
                                .unwrap_or("")
                                .to_string(),
                            key: f
                                .get("key")
                                .and_then(JsonValue::as_str)
                                .unwrap_or("")
                                .to_string(),
                            cloud_id: f
                                .get("cloud_id")
                                .and_then(JsonValue::as_str)
                                .unwrap_or("")
                                .to_string(),
                            author: f
                                .get("author")
                                .and_then(JsonValue::as_str)
                                .unwrap_or("")
                                .to_string(),
                            version: f
                                .get("coros_version")
                                .or_else(|| f.get("version"))
                                .and_then(JsonValue::as_str)
                                .unwrap_or("")
                                .to_string(),
                            instrument: f.get("instrument").and_then(JsonValue::as_i64).unwrap_or(0)
                                as i32,
                            is_readonly: f
                                .get("is_readonly")
                                .and_then(JsonValue::as_bool)
                                .unwrap_or(false),
                            date_ms: f
                                .get("date_ms_since_epoch")
                                .and_then(JsonValue::as_i64)
                                .unwrap_or(0),
                        })
                        .collect()
                })
                .unwrap_or_default();

            let folder = DirectoryFolder {
                key: key.clone(),
                name,
                is_factory,
                is_downloads,
                is_user_default,
                files,
            };

            match file_type {
                0 => {
                    presets_map.insert(key, folder);
                }
                1 => {
                    irs_map.insert(key, folder);
                }
                2 => {
                    captures_map.insert(key, folder);
                }
                _ => {}
            }
        }

        let sort_folders = |map: BTreeMap<String, DirectoryFolder>| -> Vec<DirectoryFolder> {
            let mut vec: Vec<DirectoryFolder> = map.into_values().collect();
            vec.sort_by(|a, b| {
                a.is_factory
                    .cmp(&b.is_factory)
                    .then_with(|| a.name.to_ascii_lowercase().cmp(&b.name.to_ascii_lowercase()))
            });
            vec
        };

        Self {
            presets: sort_folders(presets_map),
            irs: sort_folders(irs_map),
            captures: sort_folders(captures_map),
        }
    }

    /// Total number of file entries across all categories.
    pub fn total_files(&self) -> usize {
        self.presets.iter().map(|f| f.files.len()).sum::<usize>()
            + self.irs.iter().map(|f| f.files.len()).sum::<usize>()
            + self.captures.iter().map(|f| f.files.len()).sum::<usize>()
    }

    /// Per-category `{ folders, files }` counts.
    pub fn summary_counts(&self) -> JsonValue {
        let cat_json = |folders: &[DirectoryFolder]| {
            let named_files: usize = folders
                .iter()
                .map(|fo| fo.files.iter().filter(|fi| !fi.name.is_empty()).count())
                .sum();
            let total_entries: usize = folders.iter().map(|fo| fo.files.len()).sum();
            json!({
                "folders": folders.len(),
                "files": total_entries,
                "named_files": named_files,
            })
        };
        json!({
            "presets": cat_json(&self.presets),
            "irs": cat_json(&self.irs),
            "captures": cat_json(&self.captures),
        })
    }

    /// Case-insensitive substring search across file names and folder names.
    pub fn search(
        &self,
        query: Option<&str>,
        category: Option<&str>,
        limit: usize,
    ) -> Vec<DirectoryHit> {
        let q = query.unwrap_or("").trim().to_ascii_lowercase();
        let mut hits = Vec::new();

        let categories: &[(&str, &[DirectoryFolder])] = &[
            ("presets", &self.presets),
            ("irs", &self.irs),
            ("captures", &self.captures),
        ];

        for &(cat_name, folders) in categories {
            if let Some(filter) = category
                && !filter.is_empty()
                && !filter.eq_ignore_ascii_case(cat_name)
            {
                continue;
            }
            for folder in folders {
                for file in &folder.files {
                    if file.name.is_empty() && !q.is_empty() {
                        continue;
                    }
                    if q.is_empty()
                        || file.name.to_ascii_lowercase().contains(&q)
                        || folder.name.to_ascii_lowercase().contains(&q)
                    {
                        hits.push(DirectoryHit {
                            name: file.name.clone(),
                            category: cat_name.to_string(),
                            folder_name: folder.name.clone(),
                            setlist_key: folder.key.clone(),
                            position: file.index,
                            is_factory: folder.is_factory,
                            is_downloads: folder.is_downloads || folder.key.starts_with("cloud-0"),
                            downloads_cloud_id: file.cloud_id.clone(),
                            author: file.author.clone(),
                            key: file.key.clone(),
                        });
                    }
                }
            }
        }

        hits.sort_by(|a, b| {
            a.is_factory
                .cmp(&b.is_factory)
                .then_with(|| a.name.to_ascii_lowercase().cmp(&b.name.to_ascii_lowercase()))
        });
        hits.truncate(limit);
        hits
    }

    /// Look up the preset file currently occupying `(folder_key, position)`, if any.
    pub fn slot_occupant(&self, folder_key: &str, position: u32) -> Option<&DirectoryFile> {
        let folder = self.presets.iter().find(|f| f.key == folder_key)?;
        folder.files.iter().find(|fi| fi.index == position)
    }

    /// Record a freshly saved preset into the in-memory directory cache so subsequent safety checks stay coherent.
    pub fn record_saved_preset(&mut self, folder_key: &str, position: u32, name: &str) {
        if let Some(folder) = self.presets.iter_mut().find(|f| f.key == folder_key) {
            if let Some(existing) = folder.files.iter_mut().find(|fi| fi.index == position) {
                existing.name = name.to_string();
            } else {
                folder.files.push(DirectoryFile {
                    index: position,
                    name: name.to_string(),
                    key: format!("{folder_key}/{name}.pb"),
                    ..DirectoryFile::default()
                });
            }
        } else {
            self.presets.push(DirectoryFolder {
                key: folder_key.to_string(),
                name: folder_key
                    .rsplit('/')
                    .next()
                    .unwrap_or(folder_key)
                    .to_string(),
                is_factory: false,
                is_downloads: false,
                is_user_default: true,
                files: vec![DirectoryFile {
                    index: position,
                    name: name.to_string(),
                    key: format!("{folder_key}/{name}.pb"),
                    ..DirectoryFile::default()
                }],
            });
        }
    }

    /// List empty (`"Unsaved"`) 0-based positions in `setlist_key` (out of 256 setlist slots).
    pub fn list_empty_slots(
        &self,
        setlist_key: &str,
        current_open_pos: Option<u32>,
        device_type: Option<&str>,
        limit: usize,
        source: &str,
    ) -> Option<JsonValue> {
        let folder = self.presets.iter().find(|fo| fo.key == setlist_key)?;
        let mut present = BTreeSet::new();
        let mut free_set = BTreeSet::new();

        for f in &folder.files {
            present.insert(f.index);
            if f.name.trim().is_empty() {
                free_set.insert(f.index);
            }
        }
        for idx in 0..256u32 {
            if !present.contains(&idx) {
                free_set.insert(idx);
            }
        }

        let mut free: Vec<u32> = free_set.into_iter().collect();
        let mut recommended = JsonValue::Null;

        if let Some(cur) = current_open_pos
            && let Some(pos_in_free) = free.iter().position(|&x| x == cur)
        {
            free.remove(pos_in_free);
            free.insert(0, cur);
            recommended = json!({
                "position": cur,
                "slot": bank_label(cur, device_type),
                "why": "currently OPEN on the device and empty — safe to build here without recalling another slot",
            });
        }

        let empty_positions: Vec<JsonValue> = free
            .into_iter()
            .take(limit)
            .map(|pos| {
                json!({
                    "position": pos,
                    "slot": bank_label(pos, device_type),
                })
            })
            .collect();

        let mut out = json!({
            "setlist": setlist_key,
            "source": source,
            "empty_positions": empty_positions,
        });
        if !recommended.is_null()
            && let Some(obj) = out.as_object_mut()
        {
            obj.insert("recommended".into(), recommended);
        }
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn directory_whole_read_indexing_and_recommended_empty_slot() {
        let msgs = vec![json!({
            "action": "UPDATE",
            "type": 0,
            "folder": {
                "key": "/media/p4/Presets/My Presets",
                "name": "My Presets",
                "is_factory": false,
                "files": [
                    { "index": 0, "name": "Clean", "key": "c.pb" },
                    { "index": 0, "name": "", "key": "" },
                    { "index": 0, "name": "Lead", "key": "l.pb" },
                    { "index": 0, "name": "", "key": "" }
                ]
            }
        })];

        let dir = DirectoryCatalog::from_file_messages(&msgs);
        assert_eq!(
            dir.slot_occupant("/media/p4/Presets/My Presets", 2)
                .unwrap()
                .name,
            "Lead"
        );

        let empty = dir
            .list_empty_slots(
                "/media/p4/Presets/My Presets",
                Some(3),
                Some("ATMA"),
                3,
                "device",
            )
            .unwrap();
        // Open empty slot 3 ("1D" on ATMA Mini) is prioritized first and marked `recommended`.
        assert_eq!(empty["recommended"]["position"], 3);
        assert_eq!(empty["recommended"]["slot"], "1D");
        assert_eq!(empty["empty_positions"][0]["position"], 3);
        assert_eq!(empty["empty_positions"][1]["position"], 1);
    }
}

