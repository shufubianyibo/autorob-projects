.PHONY: build test demo plan-demo collision-demo robot-demo robot-export clean fmt lint

SEED ?= 42
SCENE ?= detour
ROBOT_SCENE ?= arm

build:
	cargo build --offline --locked --all-targets

test:
	cargo test --offline --locked

demo:
	cargo run --offline --locked --example sample2d -- $(SEED)

plan-demo:
	cargo run --offline --locked --example rrt2d -- $(SEED) $(SCENE) output/rrt2d.html

collision-demo:
	cargo run --offline --locked --example collision3d -- output/collision3d.html

robot-demo:
	cargo run --offline --locked --example robot_plan -- --serve 8766 $(ROBOT_SCENE)

robot-export:
	cargo run --offline --locked --example robot_plan -- --export $(SEED) $(ROBOT_SCENE) output/robot-plan.json

clean:
	cargo clean

fmt:
	cargo fmt --check

lint:
	cargo clippy --offline --locked --all-targets -- -D warnings
