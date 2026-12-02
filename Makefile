.PHONY: format format-check lint lint-check

format:
	uv run black .

format-check:
	uv run black --check --diff .

lint:
	uv run ruff check --fix .

lint-check:  
	uv run ruff check .
