//! Project 3 parameter semantics, independent of transport and URDF parsing.
use serde_json::{json, Value};
use std::collections::HashMap;

#[derive(Default)]
pub struct ParamServer {
    parameters: HashMap<String, (Value, u64)>,
}

pub fn reply(values: Value, result: bool, status: &str) -> Value {
    json!({"values": values, "result": result, "status": status})
}

impl ParamServer {
    /// Borrow value and version together; the single-owner router cannot mutate mid-call.
    pub fn snapshot(&self, name: &str) -> Option<(&Value, u64)> {
        self.parameters
            .get(name)
            .map(|(value, version)| (value, *version))
    }

    pub fn set(&mut self, args: &Value) -> Value {
        let Some(name) = args.get("name").and_then(Value::as_str) else {
            return reply(json!({}), false, "name must be a string");
        };
        let previous = self.parameters.get(name).map_or(0, |entry| entry.1);
        let Some(version) = previous.checked_add(1) else {
            return reply(json!({}), false, "parameter version exhausted");
        };
        self.parameters.insert(
            name.to_owned(),
            (args.get("value").cloned().unwrap_or(Value::Null), version),
        );
        reply(json!({"version": version}), true, "")
    }

    pub fn get(&self, args: &Value) -> Value {
        let absent = json!({"value": null, "version": 0});
        let Some(name) = args.get("name").and_then(Value::as_str) else {
            return reply(absent, false, "name must be a string");
        };
        match self.parameters.get(name) {
            Some((value, version)) => reply(json!({"value": value, "version": version}), true, ""),
            None => reply(absent, false, "parameter has not been set"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_and_independent_versions() {
        let mut store = ParamServer::default();
        let values = [
            json!(null),
            json!(true),
            json!(9007199254740993u64),
            json!(1.2345678901234567),
            json!("坏 XML <"),
            json!([1, false]),
            json!({"x": [null]}),
        ];
        for (i, value) in values.into_iter().enumerate() {
            assert_eq!(
                store.set(&json!({"name":"a", "value":value}))["values"]["version"],
                i + 1
            );
            assert_eq!(store.get(&json!({"name":"a"}))["values"]["value"], value);
        }
        assert_eq!(store.set(&json!({"name":"b"}))["values"]["version"], 1);
        assert_eq!(
            store.get(&json!({"name":"b"}))["values"]["value"],
            Value::Null
        );
    }

    #[test]
    fn errors_do_not_mutate_and_recover() {
        let mut store = ParamServer::default();
        let response = store.get(&json!({"name":"robot_description"}));
        assert_eq!(response["values"], json!({"value":null,"version":0}));
        assert_eq!(response["result"], false);
        assert!(!response["status"].as_str().unwrap().is_empty());
        for args in [json!({}), json!({"name":false}), json!(null)] {
            let response = store.set(&args);
            assert_eq!(response["result"], false);
            assert!(!response["status"].as_str().unwrap().is_empty());
        }
        assert!(store.parameters.is_empty());
        assert_eq!(
            store.set(&json!({"name":"robot_description","value":"<bad"}))["values"]["version"],
            1
        );
    }
}
