PYTHON  ?= python3
MAP     ?= maps/hard/03_ultimate_challenge.txt
ARGS    ?= --visual
MAIN    := fly_in.py

.PHONY: install run debug clean lint lint-strict test bench

install:
	$(PYTHON) -m pip install -r requirements.txt

run:
	$(PYTHON) $(MAIN) $(MAP) $(ARGS)

debug:
	$(PYTHON) -m pdb $(MAIN) $(MAP) $(ARGS)

clean:
	find . -type d \( -name "__pycache__" -o -name ".mypy_cache" \
		-o -name ".pytest_cache" \) -prune -exec rm -rf {} +
	find . -type f -name "*.pyc" -delete

lint:
	$(PYTHON) -m flake8 . --exclude .venv,venv
	$(PYTHON) -m mypy . --warn-return-any --warn-unused-ignores \
		--ignore-missing-imports --disallow-untyped-defs \
		--check-untyped-defs --exclude '(\.venv|venv)/'

lint-strict:
	$(PYTHON) -m flake8 . --exclude .venv,venv
	$(PYTHON) -m mypy . --strict --exclude '(\.venv|venv)/'

test:
	$(PYTHON) -m pytest -q tests

bench:
	@for map in maps/*/*.txt; do \
		printf "%-45s " $$map; \
		$(PYTHON) $(MAIN) $$map --no-color | wc -l; \
	done
