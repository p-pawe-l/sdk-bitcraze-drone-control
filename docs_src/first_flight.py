from sdk_bitcraze_drone_control import ConsoleLogger, MockDroneFactory, Position, SwarmSDK

factory = MockDroneFactory()
factory.add_drone("cf1", start=Position(0, 0, 0))

with SwarmSDK(factory, ConsoleLogger()) as sdk:
    drone = sdk.connect(sdk.scan()[0])
    if not drone.prepare():
        raise SystemExit("Preflight check failed, not taking off")

    drone.takeoff(height=0.5)
    drone.wait()

    drone.land()
    drone.wait()
