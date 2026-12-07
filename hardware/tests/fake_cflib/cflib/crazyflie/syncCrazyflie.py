class SyncCrazyflie:
    def __init__(self, uri, cf=None):
        self.cf = cf
        self.cf.link_uri = uri
        self._is_open = False

    def open_link(self):
        from cflib import _world
        _world.world().attach(self.cf.link_uri)
        self._is_open = True

    def close_link(self):
        self._is_open = False

    def _disconnected(self, link_uri):
        pass

    def __enter__(self):
        self.open_link()
        return self

    def __exit__(self, *exc):
        self.close_link()
        return False
