class NoOp:
    """Accepts any constructor arguments; every method call does nothing and returns None."""

    def __init__(self, *args, **kwargs):
        pass

    def __getattr__(self, name):
        return lambda *args, **kwargs: None
