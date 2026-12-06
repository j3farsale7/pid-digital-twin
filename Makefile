# PID digital twin: common tasks. Run `make help` for the list.
PYTHON ?= python3
NODE   ?= node
PORT   ?= 8000
CASES  ?= 300

.PHONY: help all serve test verify mutate figures screenshot ci clean

help:
	@echo "make serve      run the web app at http://localhost:$(PORT)"
	@echo "make test       unit tests with analytic expectations (Node only)"
	@echo "make verify     random differential test against the Python reference ($(CASES) cases)"
	@echo "make mutate     bug injection: every planted bug must be caught"
	@echo "make figures    regenerate docs/*.svg and docs/results/results.md from real runs"
	@echo "make all        test, verify, mutate and figures"
	@echo "make clean      remove caches"

all: test verify mutate figures

serve:
	@echo "Open http://localhost:$(PORT) in your browser (Ctrl+C to stop)"
	$(PYTHON) -m http.server $(PORT)

test:
	$(NODE) --test tests/engine.test.mjs

verify:
	@mkdir -p docs/results
	$(PYTHON) verify/differential.py --cases $(CASES) --json docs/results/differential.json

mutate:
	@mkdir -p docs/results
	$(PYTHON) verify/mutate.py --json docs/results/mutation.json

figures:
	$(PYTHON) tools/figures.py

screenshot:
	$(NODE) tools/screenshot.mjs http://localhost:$(PORT)/ docs/screenshot.png

ci: test verify mutate

clean:
	rm -rf reference/__pycache__ verify/__pycache__ tools/__pycache__ .pytest_cache
