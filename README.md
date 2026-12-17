# Bitcraze Crazyflie Drone Control SDK

Fly a single Bitcraze Crazyflie or coordinate a swarm from Python. Use the same API to
send flight commands and monitor telemetry on real drones or test with simulated drones.

## Download and build

Install [Git](https://git-scm.com/downloads) and [uv](https://docs.astral.sh/uv/getting-started/installation/).
The SDK requires Python 3.14 or newer. `uv` can download a compatible Python version for you.

```sh
git clone https://github.com/p-pawe-l/sdk-bitcraze-drone-control.git
cd sdk-bitcraze-drone-control
uv sync --locked
uv build --wheel
```

`uv sync` creates a local `.venv` and installs the dependencies. The build writes an
installable Python wheel (`.whl`) to `dist/`. You don't need a drone to build the SDK.
