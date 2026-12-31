# Bitcraze Crazyflie drone control SDK

We are building a Python SDK for flying a single Bitcraze Crazyflie drone or coordinating
a swarm. Applications use `SwarmSDK`, `Drone`, and `Swarm` in `user_api/` to issue flight
commands and monitor telemetry. The SDK separates that public API from the hardware so
developers can test flight logic without connecting a drone.

Under `src/sdk_bitcraze_drone_control/`, `backend/` defines the contracts shared by
`cflib_backend/` for real drones and `mock_drone_backend/` for hardware-free tests.
`data_model/` defines shared flight data, and `flight_logging/` records it. Start with
`examples/demo_single.py` or `examples/demo_swarm.py` to see the API in use.

# Writing clear Python

Write code a teammate can follow from top to bottom. Prefer the simplest solution that makes
the behavior, assumptions, and failure cases clear.

## Names and types

- Use `snake_case` for functions and variables, `PascalCase` for classes, and `UPPER_CASE`
  for constants. Follow the surrounding package's file naming convention.
- Name actions with verbs and boolean values with predicates: `read_position()`, `is_connected`.
- Include units where a number could be ambiguous: `altitude_m`, `timeout_s`, `yaw_deg`.
  Name the coordinate frame when it matters, such as `velocity_body_m_s`.
- Annotate function parameters and return values. Use Python 3.14 syntax such as `list[float]`
  and `Position | None`. Reuse existing domain types instead of passing unlabeled tuples.

## Functions and control flow

- Give each function one clear job. Keep calculations separate from hardware calls, logging,
  and file I/O so the calculations can be tested independently.
- Use guard clauses for invalid inputs and early exits. Keep the main path easy to find.
- Use a comprehension for a simple transformation or filter. Use a loop when the operation
  has several steps, side effects, or error handling.
- Give meaningful thresholds and timeouts names. Use keyword arguments when adjacent values
  are easy to swap, such as `hover(altitude_m=0.5, duration_s=2.0)`.
- Extract a helper when its name clarifies a step or it keeps a shared rule in one place.
  Avoid adding abstractions for hypothetical future uses.

## Function documentation

Give every function and method, including private helpers, a Google-style docstring.
Start with a one-sentence description, then include these sections in order:

- `Args:` Describe each argument except `self` and `cls`, including units and constraints.
- `Returns:` Describe the result and when it can be `None`. Use `Yields:` for generators.
- `Raises:` List the exceptions callers can expect and what triggers each one.

Write `None.` in any section that does not apply. Keep types in the signature. Use inline
comments to explain non-obvious decisions and constraints.

In tests, leave out sections that do not apply instead of writing `None.`. A test without
arguments needs only the one-sentence description.

```python
def validate_altitude(altitude_m: float) -> None:
    """Check that the requested altitude is above the takeoff point.

    Args:
        altitude_m: Height above the takeoff point in meters.

    Returns:
        None.

    Raises:
        ValueError: If the altitude is zero or negative.
    """
    if altitude_m <= 0:
        raise ValueError("Altitude must be positive")
```

## Contracts and failures

- Catch specific exceptions where you can recover or add useful context. When translating an
  exception, preserve the cause with `raise ... from exc`.
- Keep missing sensor readings distinct from valid zero values. Check `reading is None`
  rather than `if not reading` when zero is valid.
- Keep `cflib` calls in `cflib_backend`. Make the mock backend follow the same public contracts
  so callers can switch backends without changing their control logic.

## Checking Python changes

Add or update focused tests for behavior changes. Use the mock backend for hardware-independent
tests. Cover relevant edge cases such as missing readings, timeouts, and boundary values.

Run these checks from the repository root:

```sh
make format-check
make lint-check
uv run mypy
uv run pytest
```

Run `make install-hooks` once per clone. Git then runs all four checks before every commit and
rejects the commit if any of them fails. Fix the cause instead of using `--no-verify`.

Black and Ruff use a 100-character line length. Follow `pyproject.toml` for tool settings.

## Improving and committing changes

- Follow the Boy Scout Rule: leave the code you touch cleaner than you found it. Make small,
  local improvements when they clearly improve correctness, readability, or efficiency.
  Keep unrelated refactors out of the change.
- Commit each logical change after checking it. Review the staged diff and include only
  files or hunks that belong to that change.
- Write a descriptive commit message in the imperative mood, such as
  `Preserve zero altitude readings in the lidar controller`. Explain why in the body
  when the reason is not obvious from the subject.
