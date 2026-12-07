class _Callback:
    def __init__(self):
        self.cbs = []

    def add_callback(self, cb):
        self.cbs.append(cb)

    def call(self, *args):
        for cb in list(self.cbs):
            cb(*args)


class LogConfig:
    def __init__(self, name, period_in_ms):
        self.name = name
        self.period_in_ms = period_in_ms
        self.variables = []
        self.data_received_cb = _Callback()
        self.cf = None
        self.started = False

    def add_variable(self, name, fetch_as=None):
        self.variables.append(name)

    def start(self):
        from cflib import _world
        self.started = True
        _world.world().add_logger(self.cf.link_uri, self)

    def stop(self):
        self.started = False

    def delete(self):
        self.started = False
