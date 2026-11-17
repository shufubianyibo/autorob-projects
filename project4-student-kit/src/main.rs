mod gateway;
mod ik;
mod middleware;
mod param_server;

fn main() {
    if let Err(error) = gateway::run() {
        eprintln!("runtime failed: {error}");
        std::process::exit(1);
    }
}
