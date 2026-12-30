.PHONY: install-hooks format format-check lint lint-check

install-hooks:
	uv sync --locked
	uv run pre-commit install

format:
	uv run black .

format-check:
	uv run black --check --diff .

lint:
	uv run ruff check --fix .

lint-check:
	uv run ruff check .
