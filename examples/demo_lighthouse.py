import time

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneFactory import CflibDroneFactory
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.flight_logging.ConsoleLogger import ConsoleLogger
from sdk_bitcraze_drone_control.user_api.SwarmSDK import SwarmSDK


def main():
    with SwarmSDK(CflibDroneFactory(), ConsoleLogger()) as sdk:
        drone_infos = sdk.scan()
        print(drone_infos)
        drone = sdk.connect(drone_infos[0])

        drone._ctrl.lazy_init()
        drone.prepare()
        drone.takeoff()
        time.sleep(2)
        drone.goto(Position(1, 1, 1))
        time.sleep(10)
        drone.land()


if __name__ == "__main__":
    main()
