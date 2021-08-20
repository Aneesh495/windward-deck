.PHONY: all bootstrap build test lint-docs diagrams demo acceptance verify release clean

all: build test

bootstrap:
	@echo "Checking Windward Deck build toolchain..."
	cargo --version
	rustc --version
	python3 --version
	@command -v dot >/dev/null 2>&1 && dot -V || echo "graphviz dot not found (diagram rendering skipped)"
	cargo fetch --locked 2>/dev/null || cargo fetch

build:
	cargo build --workspace --release

test:
	cargo test --workspace --release

lint-docs:
	python3 scripts/lint_docs.py

diagrams:
	python3 scripts/render_diagrams.py

demo: build
	./target/release/windward demo --out-dir evidence/demo

acceptance: build
	./target/release/windward acceptance --out-dir evidence/acceptance

verify: build
	./target/release/windward verify --bundle evidence/acceptance --out evidence/verification_report.json
	./target/release/windward neg-controls --bundle evidence/acceptance --out evidence/negative_controls.json

release: build
	./target/release/windward release --tag v0.1.0 --out-dir dist_pkg/release-v0.1.0

clean:
	cargo clean
	rm -rf evidence dist_pkg
