class NoLighthouseDeckException(RuntimeError):
    """The firmware has not detected a Lighthouse deck on the drone."""

    def __init__(self, drone_id: str) -> None:
        """Explain how to fix the missing deck.

        Args:
            drone_id: Drone without the deck.

        Returns:
            None.

        Raises:
            None.
        """
        super().__init__(
            f"{drone_id}: no Lighthouse deck detected, "
            "mount the Lighthouse positioning deck and restart the drone"
        )
