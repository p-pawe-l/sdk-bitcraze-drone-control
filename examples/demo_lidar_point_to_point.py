"""test fly lab
"""

import argparse

import cflib.crtp

from sdk_bitcraze_drone_control import ConsoleLogger, Position, SwarmSDK
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneFactory import CflibDroneFactory
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType
from sdk_bitcraze_drone_control.cflib_backend.Room import Room

HEIGHT = 0.3
WALL_MARGIN = 0.5  # m, every point must be at least this far from the walls
POINTS = [Position(2.0, 1.0, HEIGHT), Position(2.0, 2.0, HEIGHT)]
CONNECT_TIMEOUT_SECONDS = 20.0

parser = argparse.ArgumentParser()
parser.add_argument("uri", nargs="?", default="radio://0/80/2M/E7E7E7E701")
parser.add_argument("--length", type=float, required=True, help="room size along +x, m")
parser.add_argument("--width", type=float, required=True, help="room size along +y, m")
args = parser.parse_args()
for point in POINTS:
    if not (
        WALL_MARGIN <= point.x <= args.length - WALL_MARGIN
        and WALL_MARGIN <= point.y <= args.width - WALL_MARGIN
    ):
        parser.error(f"({point.x}, {point.y}) is too close to a wall: change POINTS")

cflib.crtp.init_drivers()  # sdk.scan() would do it, but it misses drones with their own address
room = Room(length=args.length, width=args.width)
with SwarmSDK(CflibDroneFactory(room=room), ConsoleLogger()) as sdk:
    drone = sdk.connect(CflibDroneInfo(args.uri, DeckType.LIDAR), CONNECT_TIMEOUT_SECONDS)
    print(f"Battery {drone.state().readings.battery_v:.2f} V, room {args.length} x {args.width} m")
    input("Area clear? Enter = fly, Ctrl+C = cancel ")
    if not drone.prepare():
        raise SystemExit("Preflight check failed, not taking off")
    start = drone.state().readings.position
    print(f"Start: x={start.x:.2f} y={start.y:.2f}")

    drone.takeoff(HEIGHT)
    for point in POINTS:
        drone.goto(point)
    drone.goto(Position(start.x, start.y, HEIGHT))
    drone.land()
    drone.wait()
