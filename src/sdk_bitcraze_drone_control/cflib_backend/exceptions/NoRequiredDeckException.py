from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType


class NoRequiredDeckException(RuntimeError):
    def __init__(self, deck_type: DeckType, missing_decks: list[str]) -> None:
        super().__init__(
            f"The firmware has not detected the {deck_type.name} decks: {', '.join(missing_decks)}"
        )
        self.deck_type = deck_type
        self.missing_decks = missing_decks
