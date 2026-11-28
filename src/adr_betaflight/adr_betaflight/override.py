"""Pilot handoff and freshness checks for MSP stick commands."""
import json
import math
from uuid import uuid4


MAX_ACTION_AGE_NS = 50_000_000
HANDOFF_TIMEOUT_NS = 250_000_000
HOVER_REFRESH_NS = 100_000_000


def rc_from_action(action):
    """Map the onboard policy's throttle, roll, pitch and yaw to AETR pulses."""
    if (not isinstance(action, (tuple, list)) or len(action) != 4
            or any(type(value) not in (int, float) or not -1 <= value <= 1 for value in action)):
        raise ValueError('Expected four normalized policy actions')
    throttle, roll, pitch, yaw = action
    return (round(1500 + 500 * roll), round(1500 - 500 * pitch),
            round(1000 + 500 * (throttle + 1)), round(1500 + 500 * yaw))


class Override:
    def __init__(self, hover_throttle_us=0, *, rc_update_timeout_s=0.15):
        if hover_throttle_us and not 1000 <= hover_throttle_us <= 2000:
            raise ValueError('hover_throttle_us must be 0 or between 1000 and 2000')
        if not math.isfinite(rc_update_timeout_s) or rc_update_timeout_s <= 0:
            raise ValueError('rc_update_timeout_s must be finite and positive')
        self.rc_update_timeout_ns = round(rc_update_timeout_s * 1e9)
        self.hover_channels = (1500, 1500, hover_throttle_us, 1500) if hover_throttle_us else None
        self.session = None
        self.state = 'waiting_for_disarm'
        self.started_ns = 0
        self.last_sent_ns = None
        self.last_stamp_ns = 0
        self.pending = None

    def receive(self, data, now_ns):
        if self.session is None:
            return
        try:
            command = json.loads(data)
            if not isinstance(command, dict) or command.get('session') != self.session:
                return
            stamp = command.get('stamp_ns')
            if (type(stamp) is not int or stamp <= self.last_stamp_ns
                    or not self.started_ns <= stamp <= now_ns
                    or now_ns - stamp > MAX_ACTION_AGE_NS):
                return
            channels = rc_from_action(command['action'])
        except (ValueError, TypeError, KeyError):
            return
        self.last_stamp_ns = stamp
        self.pending = stamp, channels

    def stop(self, state):
        self.session = None
        self.pending = None
        self.last_sent_ns = None
        self.state = state

    def link_lost(self):
        if self.session is not None or self.state in ('hover_hold', 'restart_required'):
            self.stop('restart_required')
        else:
            self.stop('waiting_for_disarm')

    def send_hover(self, client, now_ns):
        client.write_rc(self.hover_channels)
        self.last_sent_ns = now_ns

    def tick(self, client, mode, now_ns):
        hovering = self.state == 'hover_hold'
        if mode.override is False or (hovering and mode.armed is False):
            client.prepare_manual_rc()
        if self.state == 'restart_required':
            return
        if self.session is None and not hovering:
            if not mode.armed:
                self.state = 'waiting_for_disarm' if mode.override or mode.failsafe else 'ready'
            elif self.state == 'ready' and mode.override:
                if mode.angle and not mode.failsafe:
                    self.session = uuid4().hex
                    self.started_ns = now_ns
                    self.last_stamp_ns = 0
                    self.state = 'waiting_for_action'
                else:
                    self.state = 'waiting_for_disarm'
            return

        if mode.failsafe or not (mode.armed and mode.angle and mode.override):
            client.release_rc()
            self.stop('restart_required' if hovering or mode.failsafe else 'waiting_for_disarm')
            return

        receiver_ok = mode.failsafe is False and mode.rx_loss is False and mode.failsafe_switch is False
        if hovering:
            if not receiver_ok:
                client.release_rc()
                self.stop('restart_required')
            elif client.rc_frame_expiry and now_ns - self.last_sent_ns >= HOVER_REFRESH_NS:
                self.send_hover(client, now_ns)
            return

        expired = (now_ns - self.started_ns > HANDOFF_TIMEOUT_NS if self.last_sent_ns is None
                   else now_ns - self.last_sent_ns > self.rc_update_timeout_ns)
        if expired:
            if self.last_sent_ns is not None and self.hover_channels is not None and receiver_ok:
                self.stop('hover_hold')
                self.send_hover(client, now_ns)
            else:
                client.release_rc()
                self.stop('restart_required')
            return

        if self.pending is not None:
            stamp, channels = self.pending
            self.pending = None
            if now_ns - stamp <= MAX_ACTION_AGE_NS:
                client.write_rc(channels)
                self.last_sent_ns = now_ns
                self.state = 'active'
