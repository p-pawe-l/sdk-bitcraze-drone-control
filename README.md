<!-- Drone photo: Bitcraze, https://www.bitcraze.io/images/crazyflie2-1brushless/brushless_585px.jpg -->
<h1 align="center">
  <img src="assets/readme-banner.png" alt="Bitcraze SDK — Python flight control for Crazyflie drones" width="100%">
</h1>

<p align="center">
  <a href="#download"><b>Download</b></a>
  &nbsp;·&nbsp;
  <a href="#build"><b>Build</b></a>
</p>

<p align="center">
  Fly one Crazyflie or coordinate a swarm in Python, on real or simulated drones.
</p>

## Download

Clone the repository with [Git](https://git-scm.com/downloads):

```sh
git clone https://github.com/p-pawe-l/sdk-bitcraze-drone-control.git
cd sdk-bitcraze-drone-control
```

## Build

Install [uv](https://docs.astral.sh/uv/getting-started/installation/), then run the following
commands from the project directory. `uv` can download Python 3.14 or newer if needed.

```sh
uv sync --locked
uv build --wheel
```

`uv sync` creates a local `.venv` and installs the dependencies. The build writes an
installable Python wheel (`.whl`) to `dist/`. You don't need a drone to build the SDK.
