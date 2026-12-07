"""Fake Crazyflie object: every call is forwarded to the simulated drone in cflib._world (with command delay)."""
from cflib import _world


class _Param:
    def __init__(self, cf):
        self.cf = cf

    def get_value(self, name, timeout=None):
        if name == 'deck.bcLighthouse4':
            return '1'
        if name == 'deck.bcFlow2':
            return '0'
        if name == 'commander.enHighLevel':
            return '1'
        return '0'

    def set_value(self, name, value):
        return None


class _Toc:
    def get_element_by_complete_name(self, name):
        return object()


class _Log:
    def __init__(self, cf):
        self.cf = cf
        self.toc = _Toc()

    def add_config(self, lg):
        lg.cf = self.cf

    def reset(self):
        return None


class _Commander:
    def __init__(self, cf):
        self.cf = cf

    def _send(self, kind, *args):
        _world.world().command(self.cf.link_uri, kind, args)

    def send_setpoint(self, roll, pitch, yawrate, thrust):
        self._send('raw', thrust)

    def send_stop_setpoint(self):
        self._send('stop')

    def send_notify_setpoint_stop(self, remain_valid_milliseconds=0):
        self._send('notify_stop')

    def send_position_setpoint(self, x, y, z, yaw):
        self._send('pos', x, y, z)

    def send_velocity_world_setpoint(self, vx, vy, vz, yawrate):
        self._send('vel', vx, vy, vz)


class _HighLevel:
    def __init__(self, cf):
        self.cf = cf

    def _send(self, kind, *args):
        _world.world().command(self.cf.link_uri, kind, args)

    def takeoff(self, absolute_height_m, duration_s, group_mask=0, yaw=0.0):
        self._send('takeoff', absolute_height_m, duration_s)

    def land(self, absolute_height_m, duration_s, group_mask=0, yaw=0.0):
        self._send('land', absolute_height_m, duration_s)

    def go_to(self, x, y, z, yaw, duration_s, relative=False, group_mask=0):
        self._send('go_to', x, y, z, duration_s, relative)

    def stop(self, group_mask=0):
        self._send('hl_stop')


class _Supervisor:
    def __init__(self, cf):
        self.cf = cf

    def send_arming_request(self, do_arm):
        _world.world().command(self.cf.link_uri, 'arm', (bool(do_arm),))

    @property
    def is_armed(self):
        return _world.world().is_armed(self.cf.link_uri)

    @property
    def can_be_armed(self):
        return True


class Crazyflie:
    def __init__(self, link=None, ro_cache=None, rw_cache=None):
        self.link_uri = ''
        self.param = _Param(self)
        self.log = _Log(self)
        self.commander = _Commander(self)
        self.high_level_commander = _HighLevel(self)
        self.supervisor = _Supervisor(self)
