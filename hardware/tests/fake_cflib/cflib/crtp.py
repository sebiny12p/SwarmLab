from cflib import _world


def init_drivers(*args, **kwargs):
    _world.world().start()
