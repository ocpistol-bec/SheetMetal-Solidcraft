//! Sheet Metal Tools: Cut, Corner Round, Corner Chamfer, Mark and a marked flat-pattern DXF
//! export on the Sheet Metal ribbon.

mod corners;
mod dxf;
mod entries;
mod geom;
mod reads;

wit_bindgen::generate!({ path: "wit", world: "command-dialog-plugin" });

use crate::craft::plugin::types::{FieldFailure, PluginError};
use exports::craft::plugin::dialog_provider::Guest as DialogGuest;
use exports::craft::plugin::entry::Guest as EntryGuest;
use serde_json::{Value, json};

struct Plugin;

impl EntryGuest for Plugin {
    fn execute(entry: String, params: String) -> Result<String, PluginError> {
        let params: Value = serde_json::from_str(&params)
            .map_err(|e| PluginError::InvalidInput(FieldFailure { field: "params".into(), reason: e.to_string() }))?;
        let reply = match entry.as_str() {
            "cut" => entries::cut(&params)?,
            "corner-round" => entries::corner(&params, false)?,
            "corner-chamfer" => entries::corner(&params, true)?,
            "mark" => entries::mark(&params)?,
            "export-marked-dxf" => entries::export_marked_dxf(&params)?,
            _ => {
                return Err(PluginError::InvalidInput(FieldFailure {
                    field: "entry".into(),
                    reason: format!("no entry `{entry}`"),
                }));
            }
        };
        Ok(reply.to_string())
    }
}

impl DialogGuest for Plugin {
    fn update_fields(entry: String, values: String) -> Result<String, PluginError> {
        let values: Value = serde_json::from_str(&values)
            .map_err(|e| PluginError::InvalidInput(FieldFailure { field: "values".into(), reason: e.to_string() }))?;
        // A failed update leaves Run off, so keep the hook total: on any surprise, patch nothing.
        let fields = match entry.as_str() {
            "cut" => entries::cut_hook(&values),
            "mark" => entries::mark_hook(&values),
            _ => json!({}),
        };
        Ok(fields.to_string())
    }
}

export!(Plugin);
