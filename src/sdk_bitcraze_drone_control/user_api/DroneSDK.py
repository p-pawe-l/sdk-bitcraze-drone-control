class DroneSDK:
    def __init__(self, factory, logger):
        self._factory = factory
        self._logger = logger
        
    def scan(self) -> list:
        ...
    
    def connect(self, info):
        ...
    
    def connect_swarm(self, info: list):
        ...
        
    def close_all_connections(self) -> None:
        ...