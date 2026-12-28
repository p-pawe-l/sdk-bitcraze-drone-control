class UnsupportedDeckException(RuntimeError):
    """The drone has a known deck, but no controller can fly with it yet."""
