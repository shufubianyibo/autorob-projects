//! Nonblocking standard-library TCP gateway; buffers and fairness mirror Project 3.
use crate::middleware::{Delivery, Endpoint, Router};
use serde_json::json;
use std::collections::{HashMap, VecDeque};
use std::io::{self, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::time::Duration;

const MAX_FRAME: usize = 4 * 1024 * 1024;
const MAX_OUTPUT: usize = 8 * 1024 * 1024;
const IO_BUDGET: usize = 64 * 1024;
struct Client {
    stream: TcpStream,
    input: Vec<u8>,
    output: VecDeque<Vec<u8>>,
    offset: usize,
    queued: usize,
    eof: bool,
    closing: bool,
}
impl Client {
    fn read(&mut self) {
        let mut buffer = [0; 16384];
        let mut count = 0;
        // Drain complete frames before accepting more input from this connection.
        if self.input.contains(&b'\n') {
            return;
        }
        while count < IO_BUDGET && !self.eof && !self.closing {
            match self.stream.read(&mut buffer) {
                Ok(0) => self.eof = true,
                Ok(n) => {
                    count += n;
                    self.input.extend_from_slice(&buffer[..n]);
                    if self.input.len() > MAX_FRAME + IO_BUDGET {
                        self.closing = true;
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(_) => self.closing = true,
            }
        }
    }
    fn write(&mut self) {
        let mut budget = IO_BUDGET;
        while budget > 0 && !self.closing {
            let Some(line) = self.output.front() else {
                break;
            };
            let end = line.len().min(self.offset + budget);
            match self.stream.write(&line[self.offset..end]) {
                Ok(0) => self.closing = true,
                Ok(n) => {
                    self.offset += n;
                    self.queued -= n;
                    budget -= n;
                    if self.offset == line.len() {
                        self.output.pop_front();
                        self.offset = 0;
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(_) => self.closing = true,
            }
        }
    }
}
fn deliver(clients: &mut HashMap<Endpoint, Client>, deliveries: Vec<Delivery>) {
    for (peer, value) in deliveries {
        if let Some(client) = clients.get_mut(&peer) {
            if client.closing {
                continue;
            }
            match serde_json::to_vec(&value) {
                Ok(mut line) => {
                    line.push(b'\n');
                    if line.len() > MAX_OUTPUT - client.queued {
                        client.closing = true;
                    } else {
                        client.queued += line.len();
                        client.output.push_back(line);
                    }
                }
                Err(_) => client.closing = true,
            }
        }
    }
}
pub fn run() -> io::Result<()> {
    let listener = TcpListener::bind(("127.0.0.1", 9095))?;
    listener.set_nonblocking(true)?;
    let mut router = Router::default();
    let mut clients = HashMap::<Endpoint, Client>::new();
    let mut next_peer = 0u64;
    eprintln!("Project 4 checkpoint runtime ready on 127.0.0.1:9095");
    loop {
        for _ in 0..32 {
            match listener.accept() {
                Ok((stream, _)) => {
                    if clients.len() >= 256 {
                        continue;
                    }
                    if stream.set_nonblocking(true).is_err() {
                        continue;
                    }
                    let _ = stream.set_nodelay(true);
                    next_peer = next_peer
                        .checked_add(1)
                        .ok_or_else(|| io::Error::other("endpoint counter exhausted"))?;
                    clients.insert(
                        next_peer,
                        Client {
                            stream,
                            input: Vec::new(),
                            output: VecDeque::new(),
                            offset: 0,
                            queued: 0,
                            eof: false,
                            closing: false,
                        },
                    );
                }
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                // Resource exhaustion must not terminate existing clients.
                Err(_) => break,
            }
        }
        let peers: Vec<_> = clients.keys().copied().collect();
        for peer in peers {
            clients.get_mut(&peer).unwrap().read();
            for _ in 0..64 {
                let client = clients.get_mut(&peer).unwrap();
                if client.closing {
                    break;
                }
                let Some(end) = client.input.iter().position(|&b| b == b'\n') else {
                    if client.input.len() > MAX_FRAME {
                        client.closing = true;
                    }
                    break;
                };
                if end > MAX_FRAME {
                    client.closing = true;
                    break;
                }
                let line: Vec<_> = client.input.drain(..=end).collect();
                if line.iter().all(u8::is_ascii_whitespace) {
                    continue;
                }
                let deliveries = match serde_json::from_slice(&line) {
                    Ok(value) => router.receive(peer, value),
                    Err(error) => vec![(
                        peer,
                        json!({"op":"status", "level":"error", "msg":error.to_string()}),
                    )],
                };
                deliver(&mut clients, deliveries);
            }
        }
        deliver(&mut clients, router.expire());
        for (&peer, client) in &mut clients {
            client.write();
            if client.eof
                && client.output.is_empty()
                && !client.input.contains(&b'\n')
                && !router.has_pending(peer)
            {
                client.closing = true;
            }
        }
        // Cleanup can enqueue failures or overflow another client's output queue.
        loop {
            let closed: Vec<_> = clients
                .iter()
                .filter(|(_, c)| c.closing)
                .map(|(&p, _)| p)
                .collect();
            if closed.is_empty() {
                break;
            }
            for peer in closed {
                clients.remove(&peer);
                deliver(&mut clients, router.disconnect(peer));
            }
        }
        std::thread::sleep(Duration::from_millis(2));
    }
}
