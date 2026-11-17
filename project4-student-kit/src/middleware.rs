//! Transport-independent translation of Project 3's endpoint/service router.
use crate::param_server::{reply, ParamServer};
use serde_json::{json, Value};
use std::collections::{HashMap, HashSet};
use std::time::{Duration, Instant};

pub type Endpoint = u64;
pub type Delivery = (Endpoint, Value);
struct Pending {
    caller: Endpoint,
    provider: Endpoint,
    id: Value,
    service: String,
    deadline: Instant,
}
#[derive(Default)]
pub struct Router {
    parameters: ParamServer,
    ik: crate::ik::IkService,
    services: HashMap<String, Endpoint>,
    subscriptions: HashMap<Endpoint, HashSet<String>>,
    pending: HashMap<String, Pending>,
    next_call: u64,
}
fn text<'a>(message: &'a Value, key: &str) -> Result<&'a str, String> {
    message
        .get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| format!("{key} must be a string"))
}
fn required<'a>(message: &'a Value, key: &str) -> Result<&'a Value, String> {
    message.get(key).ok_or_else(|| format!("missing {key}"))
}
fn status(request: &Value, level: &str, message: &str) -> Value {
    let mut value = json!({"op":"status", "level":level, "msg":message});
    if let Some(id) = request.get("id") {
        value["id"] = id.clone();
    }
    value
}
fn response(service: &str, id: Value, mut payload: Value) -> Value {
    payload["op"] = json!("service_response");
    payload["service"] = json!(service);
    payload["id"] = id;
    payload
}
fn failure(call: Pending, reason: &str) -> Delivery {
    (
        call.caller,
        response(&call.service, call.id, reply(json!({}), false, reason)),
    )
}
fn builtin(service: &str) -> bool {
    matches!(
        service,
        "/param_server/set_param"
            | "/param_server/get_param"
            | "/ik/robot_jacobian"
            | "/ik/solve_robot_step"
            | "/ik/solve_robot"
    )
}
impl Router {
    pub fn receive(&mut self, endpoint: Endpoint, message: Value) -> Vec<Delivery> {
        match self.dispatch(endpoint, &message) {
            Ok(deliveries) => deliveries,
            Err(error) => vec![(endpoint, status(&message, "error", &error))],
        }
    }
    fn dispatch(&mut self, endpoint: Endpoint, m: &Value) -> Result<Vec<Delivery>, String> {
        if !m.is_object() {
            return Err("protocol message must be an object".into());
        }
        let mut out = Vec::new();
        match text(m, "op")? {
            "advertise" | "unadvertise" | "subscribe" | "unsubscribe" | "publish" => {
                let op = text(m, "op")?;
                let topic = text(m, "topic")?;
                if matches!(op, "advertise" | "subscribe") {
                    text(m, "type")?;
                }
                match op {
                    "subscribe" => {
                        self.subscriptions
                            .entry(endpoint)
                            .or_default()
                            .insert(topic.into());
                        out.push((
                            endpoint,
                            status(m, "info", &format!("subscribed to {topic}")),
                        ));
                    }
                    "unsubscribe" => {
                        if let Some(topics) = self.subscriptions.get_mut(&endpoint) {
                            topics.remove(topic);
                        }
                    }
                    "publish" => {
                        let payload = required(m, "msg")?;
                        for (&peer, topics) in &self.subscriptions {
                            if topics.contains(topic) {
                                out.push((
                                    peer,
                                    json!({"op":"publish", "topic":topic, "msg":payload}),
                                ));
                            }
                        }
                    }
                    // Publisher registrations have no delivery effect in this protocol.
                    _ => {}
                }
            }
            "advertise_service" => {
                let service = text(m, "service")?;
                text(m, "type")?;
                if builtin(service) {
                    return Err("built-in service is already registered".into());
                }
                self.services.insert(service.into(), endpoint);
                out.push((
                    endpoint,
                    status(m, "info", &format!("advertised service {service}")),
                ));
            }
            "unadvertise_service" => {
                let service = text(m, "service")?;
                if self.services.get(service) == Some(&endpoint) {
                    self.services.remove(service);
                }
            }
            "call_service" => {
                let service = text(m, "service")?;
                let id = required(m, "id")?.clone();
                let args = required(m, "args")?;
                let payload = match service {
                    "/param_server/set_param" => Some(self.parameters.set(args)),
                    "/param_server/get_param" => Some(self.parameters.get(args)),
                    "/ik/robot_jacobian" => Some(
                        self.ik
                            .jacobian(args, self.parameters.snapshot("robot_description")),
                    ),
                    "/ik/solve_robot_step" => Some(
                        self.ik
                            .step(args, self.parameters.snapshot("robot_description")),
                    ),
                    "/ik/solve_robot" => Some(
                        self.ik
                            .solve_robot(args, self.parameters.snapshot("robot_description")),
                    ),
                    _ => None,
                };
                if let Some(payload) = payload {
                    out.push((endpoint, response(service, id, payload)));
                } else if let Some(&provider) = self.services.get(service) {
                    if self.pending.len() >= 4096 {
                        out.push((
                            endpoint,
                            response(
                                service,
                                id,
                                reply(json!({}), false, "too many pending calls"),
                            ),
                        ));
                    } else {
                        self.next_call = self
                            .next_call
                            .checked_add(1)
                            .ok_or("call counter exhausted")?;
                        let key = format!("provider_call_{}", self.next_call);
                        self.pending.insert(
                            key.clone(),
                            Pending {
                                caller: endpoint,
                                provider,
                                id,
                                service: service.into(),
                                deadline: Instant::now() + Duration::from_secs(5),
                            },
                        );
                        out.push((
                            provider,
                            json!({"op":"call_service", "service":service,"id":key,"args":args}),
                        ));
                    }
                } else {
                    out.push((
                        endpoint,
                        response(
                            service,
                            id,
                            reply(json!({}), false, "no provider for service"),
                        ),
                    ));
                }
            }
            "service_response" => {
                let service = text(m, "service")?;
                let key = text(m, "id")?;
                required(m, "values")?;
                required(m, "result")?;
                let call = self.pending.get(key).ok_or("unknown service response ID")?;
                if call.provider != endpoint || call.service != service {
                    return Err("wrong provider or service".into());
                }
                let call = self.pending.remove(key).expect("checked pending call");
                let mut value = m.clone();
                value["id"] = call.id;
                if value.get("status").is_none() {
                    value["status"] = json!("");
                }
                out.push((call.caller, value));
            }
            _ => return Err("unknown operation".into()),
        }
        Ok(out)
    }
    pub fn disconnect(&mut self, endpoint: Endpoint) -> Vec<Delivery> {
        self.subscriptions.remove(&endpoint);
        self.services.retain(|_, owner| *owner != endpoint);
        let keys: Vec<_> = self
            .pending
            .iter()
            .filter(|(_, c)| c.caller == endpoint || c.provider == endpoint)
            .map(|(k, _)| k.clone())
            .collect();
        keys.into_iter()
            .filter_map(|key| {
                let call = self.pending.remove(&key)?;
                (call.caller != endpoint).then(|| failure(call, "service provider disconnected"))
            })
            .collect()
    }
    pub fn expire(&mut self) -> Vec<Delivery> {
        let now = Instant::now();
        let keys: Vec<_> = self
            .pending
            .iter()
            .filter(|(_, c)| c.deadline <= now)
            .map(|(k, _)| k.clone())
            .collect();
        keys.into_iter()
            .filter_map(|key| self.pending.remove(&key))
            .map(|c| failure(c, "service call timed out"))
            .collect()
    }
    pub fn has_pending(&self, endpoint: Endpoint) -> bool {
        self.pending.values().any(|c| c.caller == endpoint)
    }
}
