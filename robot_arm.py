#!/usr/bin/env python3
"""
Robot-arm control for the Stockfish chess player.

Drives the arm's servos straight from the Raspberry Pi's GPIO pins, so the arm
can carry out a chess move: plain moves, captures, en passant, castling and
promotion. Two kinds of servo are supported, chosen per servo in
arm_config.json with "type":

  * "positional" (the base: a 9 g micro servo). The pulse sets an ANGLE, so the
    code just tells it where to point and always knows where it is. It is
    moved in small steps so it turns smoothly at max_speed_deg_s.
  * "continuous" (the default; shoulder, forearm and claw: FS90R servos).
    These can't be told an angle: the pulse sets a SPEED (stop_us = stop,
    above or below it = turn one way or the other), and without sensors
    nothing reports where the joint is. So they are positioned by timing:
    each joint's speed is measured once (the `speed` command), a move runs
    the servo for |angle change| / speed seconds, and the code keeps a
    running estimate of its angle. Each session starts by lining the arm up
    in a known "reference pose"; during a game, `sync` re-lines it up if it
    drifts.

Servo pulses (Pi 4):
  * GPIO 18 and 19 use the Pi's two hardware PWM channels (steady pulses).
    Enable them once with `dtoverlay=pwm-2chan` in /boot/firmware/config.txt
    (/boot/config.txt on older Raspberry Pi OS), then reboot.
  * Any other pin uses lgpio's software-timed pulses (python3-lgpio).

Joint angles (degrees), as used everywhere in the code and config:
    base      0 = pointing straight across the board, + = turning left
    shoulder  angle of the upper arm above level: 90 = straight up,
              more = leaning back
    elbow     elbow_mode "absolute": forearm angle from level, + = tipped up
              (elbow_mode "relative": 0 = in line with the upper arm)

Calibration / test commands (add --sim to try them with no hardware):
    python3 robot_arm.py check            # is every square reachable?
    python3 robot_arm.py servo base       # find the base servo's offset
    python3 robot_arm.py trim elbow       # find a servo's exact stop pulse
    python3 robot_arm.py speed shoulder   # measure a joint's speed
    python3 robot_arm.py jog              # nudge joints by hand
    python3 robot_arm.py home | hover e4 | touch e8 king | claw open|close
    python3 robot_arm.py move e7 e5

How the claw hangs off the forearm (geometry.claw_mount):
    "level"  the claw keeps the same angle to the table however the arm moves
             (parallel-linkage arms). tool_forward / tool_down are the claw
             tip's offset from the forearm's end joint, in mm.
    "rigid"  the claw is fixed to the forearm and tilts with it. Measure from
             the elbow pivot along the forearm's centre line: tool_length is how
             far past the forearm's length the claw tip reaches along that line,
             and tool_drop is how far the tip sits below that line.
    "wrist"  a wrist servo keeps the claw pointing straight down.

Optional geometry.elbow_bend_limits = [min, max] limits the angle between the
upper arm and forearm (180 = straight), for arms whose rods or brackets
collide when folded too far or opened too wide.
"""

import argparse
import atexit
import json
import math
import os
import re
import signal
import sys
import time
from abc import ABC, abstractmethod

import chess

DEFAULT_CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "arm_config.json")
JOINTS = ("base", "shoulder", "elbow", "wrist")


class ArmError(Exception):
    """Raised when the arm cannot do what was asked."""


class UnreachableError(ArmError):
    """A position is outside the arm's reach or a servo's allowed range."""


# --------------------------------------------------------------------------- #
# Servo drivers: the only classes that touch hardware.
# --------------------------------------------------------------------------- #
class ServoDriver(ABC):
    @abstractmethod
    def set_pulse(self, name: str, us: int) -> None:
        """Send servo `name` pulses `us` microseconds wide (500-2500)."""

    def release(self) -> None:
        """Stop sending pulses (an FS90R stops turning with no pulses)."""


class SimulatedDriver(ServoDriver):
    """Stands in for real servos: remembers the pulses and prints nothing."""

    def __init__(self, servos_cfg: dict):
        self.pulses = {name: None for name in servos_cfg}

    def set_pulse(self, name, us):
        self.pulses[name] = us

    def release(self):
        self.pulses = {name: None for name in self.pulses}


class HardwarePwmChannel:
    """One of the Pi's hardware PWM channels, through the kernel's sysfs files.

    Needs `dtoverlay=pwm-2chan` in config.txt (GPIO 18 = channel 0,
    GPIO 19 = channel 1). Raspberry Pi OS lets the `gpio` group use these
    files, so no sudo is needed for the default user.
    """

    PERIOD_NS = 20_000_000  # 50 Hz, the standard servo frame

    def __init__(self, chip_dir: str, channel: int):
        self.dir = os.path.join(chip_dir, f"pwm{channel}")
        if not os.path.isdir(self.dir):
            self._write(os.path.join(chip_dir, "export"), channel)
        # udev takes a moment to create the files and set their permissions.
        for _ in range(50):
            try:
                self._write(os.path.join(self.dir, "period"), self.PERIOD_NS)
                break
            except OSError:
                time.sleep(0.05)
        else:
            raise ArmError(f"Cannot set up hardware PWM at {self.dir}. Is your user "
                           "in the 'gpio' group? (or try running with sudo)")
        self._enabled = False

    @staticmethod
    def _write(path, value):
        with open(path, "w") as f:
            f.write(str(value))

    def set_pulse_us(self, us: int):
        self._write(os.path.join(self.dir, "duty_cycle"), us * 1000)
        if not self._enabled:
            self._write(os.path.join(self.dir, "enable"), 1)
            self._enabled = True

    def stop(self):
        try:
            self._write(os.path.join(self.dir, "enable"), 0)
        except OSError:
            pass
        self._enabled = False


class GpioDriver(ServoDriver):
    """Servos wired to GPIO pins (BCM numbering).

    Pins 18 and 19 use hardware PWM when it's enabled; every other pin uses
    lgpio's software-timed servo pulses.
    """

    HW_PWM_CHANNELS = {18: 0, 19: 1}
    PWM_SYSFS = "/sys/class/pwm"

    def __init__(self, servos_cfg: dict):
        self._servos = {}       # name -> pin
        self._hw = {}           # name -> HardwarePwmChannel
        self._last_us = {}      # name -> last pulse width sent
        self._lgpio = self._chip = None
        self._released = False
        chip_dir = self._find_pwm_chip()

        for name, cfg in servos_cfg.items():
            pin = cfg["pin"]
            self._servos[name] = pin
            if pin in self.HW_PWM_CHANNELS and chip_dir:
                self._hw[name] = HardwarePwmChannel(chip_dir, self.HW_PWM_CHANNELS[pin])
            else:
                if pin in self.HW_PWM_CHANNELS:
                    print(f"Note: hardware PWM is not enabled, so the {name} servo on "
                          f"GPIO {pin} uses software pulses. Add 'dtoverlay=pwm-2chan' "
                          "to /boot/firmware/config.txt and reboot.")
                self._open_lgpio()
                self._lgpio.gpio_claim_output(self._chip, pin)

    def _find_pwm_chip(self):
        """The sysfs folder of the Pi's 2-channel PWM, or None if not enabled."""
        try:
            chips = sorted(os.listdir(self.PWM_SYSFS))
        except OSError:
            return None
        for chip in chips:
            path = os.path.join(self.PWM_SYSFS, chip)
            try:
                with open(os.path.join(path, "npwm")) as f:
                    if int(f.read()) >= 2:
                        return path
            except (OSError, ValueError):
                continue
        return None

    def _open_lgpio(self):
        if self._lgpio is not None:
            return
        try:
            import lgpio
        except ImportError:
            raise ArmError("lgpio not installed: sudo apt install python3-lgpio")
        self._lgpio = lgpio
        try:
            self._chip = lgpio.gpiochip_open(0)
        except lgpio.error as err:
            raise ArmError(f"Cannot open the GPIO chip: {err}")

    def set_pulse(self, name, us):
        if self._released:
            return  # pins already let go: no pulses means the servos are stopped
        us = max(500, min(2500, int(round(us))))
        if self._last_us.get(name) == us:
            return  # unchanged: the pulse is still being sent
        self._last_us[name] = us
        if name in self._hw:
            self._hw[name].set_pulse_us(us)
        else:
            self._lgpio.tx_servo(self._chip, self._servos[name], us)

    def release(self):
        self._released = True
        for channel in self._hw.values():
            channel.stop()
        if self._lgpio is not None:
            for name, pin in self._servos.items():
                if name not in self._hw:
                    try:
                        self._lgpio.tx_servo(self._chip, pin, 0)  # 0 = stop pulses
                        self._lgpio.gpio_free(self._chip, pin)
                    except self._lgpio.error:
                        pass
            self._lgpio.gpiochip_close(self._chip)
            self._lgpio = None
        self._last_us.clear()


DRIVERS = {"gpio": GpioDriver, "sim": SimulatedDriver}


# --------------------------------------------------------------------------- #
# Geometry
# --------------------------------------------------------------------------- #
class Joint:
    """A joint turned by a continuous-rotation servo and positioned by timing.

    Config (all angles are joint angles in degrees):
        stop_us          pulse at which the servo stands still (see `trim`)
        drive_us         how far from stop_us to pulse while moving; bigger =
                         faster. Re-measure the speeds after changing it.
        direction        1 if a pulse above stop_us turns the joint the +
                         way, -1 if it turns it the - way
        deg_per_s_plus   measured speed in the + direction (see `speed`)
        deg_per_s_minus  measured speed in the - direction
        min_angle / max_angle   the joint is never driven outside these
    """

    kind = "continuous"

    def __init__(self, name: str, cfg: dict):
        self.name = name
        self.stop_us = cfg.get("stop_us", 1500)
        self.drive_us = cfg.get("drive_us", 80)
        self.direction = cfg.get("direction", 1)
        self.speed = {+1: cfg.get("deg_per_s_plus", 60),
                      -1: cfg.get("deg_per_s_minus", 60)}
        self.min_angle = cfg.get("min_angle", -180)
        self.max_angle = cfg.get("max_angle", 180)
        self.angle = None  # current estimate; None = unknown

    def check(self, deg: float) -> float:
        if not self.min_angle - 1e-6 <= deg <= self.max_angle + 1e-6:
            raise UnreachableError(f"{self.name} would need {deg:.1f}°, "
                                   f"allowed {self.min_angle} to {self.max_angle}°")
        return deg

    def run_pulse(self, sign: int) -> int:
        """Pulse that turns the joint the + (sign=1) or - (sign=-1) way."""
        return self.stop_us + self.direction * sign * self.drive_us


class PositionalJoint:
    """A joint turned by an ordinary (positional) servo, told its angle directly.

    Config (min_angle / max_angle are joint angles in degrees):
        offset           servo angle (0-180) at which the joint is at 0°;
                         for the base, the servo angle at which the arm points
                         straight across the board toward White (see `servo`)
        direction        1 if a bigger servo angle turns the joint the + way,
                         -1 if it turns it the - way
        min_pulse_us / max_pulse_us   pulses for servo angles 0° and 180°
        max_speed_deg_s  how fast the code turns it (it moves in small steps)
        min_angle / max_angle   the joint is never driven outside these
    """

    kind = "positional"

    def __init__(self, name: str, cfg: dict):
        self.name = name
        self.offset = cfg.get("offset", 90)
        self.direction = cfg.get("direction", 1)
        self.min_pulse_us = cfg.get("min_pulse_us", 500)
        self.max_pulse_us = cfg.get("max_pulse_us", 2500)
        self.max_speed = cfg.get("max_speed_deg_s", 60)
        self.min_angle = cfg.get("min_angle", -90)
        self.max_angle = cfg.get("max_angle", 90)
        self.angle = None  # last angle commanded; None = not commanded yet

    def servo_angle(self, deg: float) -> float:
        return self.offset + self.direction * deg

    def check(self, deg: float) -> float:
        if not self.min_angle - 1e-6 <= deg <= self.max_angle + 1e-6:
            raise UnreachableError(f"{self.name} would need {deg:.1f}°, "
                                   f"allowed {self.min_angle} to {self.max_angle}°")
        if not -1e-6 <= self.servo_angle(deg) <= 180 + 1e-6:
            raise UnreachableError(f"{self.name} would need {deg:.1f}°, which is servo angle "
                                   f"{self.servo_angle(deg):.1f}° (outside 0-180; check its offset)")
        return deg

    def clamp(self, deg: float) -> float:
        """The nearest angle to `deg` the joint is allowed to reach."""
        lo, hi = sorted(((0 - self.offset) * self.direction, (180 - self.offset) * self.direction))
        return max(self.min_angle, lo, min(self.max_angle, hi, deg))

    def pulse_for(self, deg: float) -> int:
        return servo_pulse(self.servo_angle(deg), self.min_pulse_us, self.max_pulse_us)


def servo_pulse(servo_deg: float, min_us: float = 500, max_us: float = 2500) -> int:
    """Pulse for a positional servo's angle (0-180)."""
    return int(round(min_us + (max_us - min_us) * servo_deg / 180))


def make_joint(name: str, cfg: dict):
    kind = cfg.get("type", "continuous")
    if kind == "positional":
        return PositionalJoint(name, cfg)
    if kind == "continuous":
        return Joint(name, cfg)
    raise ArmError(f'servo {name}: "type" must be "positional" or "continuous", not "{kind}"')


class ArmKinematics:
    """Inverse kinematics for base + shoulder + elbow (+ optional wrist)."""

    def __init__(self, cfg: dict):
        self.base_height = cfg["base_height"]
        self.l1 = cfg["upper_arm"]
        self.l2 = cfg["forearm"]
        self.elbow_mode = cfg.get("elbow_mode", "relative")
        self.claw_mount = cfg.get("claw_mount", "level")
        if self.claw_mount == "level":
            self.tool_forward = cfg.get("tool_forward", 0)
            self.tool_down = cfg.get("tool_down", 0)
        elif self.claw_mount == "rigid":
            # Treat forearm + claw as one straight "virtual" link from the elbow
            # pivot to the claw tip, angled tool_angle below the real forearm.
            along = self.l2 + cfg.get("tool_length", 0)
            drop = cfg.get("tool_drop", 0)
            self.l2 = math.hypot(along, drop)
            self.tool_angle = math.atan2(drop, along)
        elif self.claw_mount == "wrist":
            self.tool_length = cfg["tool_length"]
        else:
            raise ArmError(f"Unknown claw_mount '{self.claw_mount}'")
        self.bend_limits = cfg.get("elbow_bend_limits")

    def solve(self, x: float, y: float, z: float) -> dict:
        """Return joint angles in degrees that put the claw tip at (x, y, z)."""
        r = math.hypot(x, y)
        if r < 1e-6:
            raise UnreachableError("Cannot reach a point directly above the base.")
        base = math.atan2(y, x)

        # (wr, wz): where the forearm's far end must be, relative to the shoulder.
        if self.claw_mount == "level":
            wr, wz = r - self.tool_forward, z + self.tool_down - self.base_height
        elif self.claw_mount == "wrist":
            wr, wz = r, z + self.tool_length - self.base_height
        else:
            wr, wz = r, z - self.base_height

        cos_elbow = (wr * wr + wz * wz - self.l1 ** 2 - self.l2 ** 2) / (2 * self.l1 * self.l2)
        if wr <= 0 or abs(cos_elbow) > 1:
            raise UnreachableError(f"({x:.0f}, {y:.0f}, {z:.0f}) mm is out of reach.")

        elbow = -math.acos(cos_elbow)  # elbow-up solution
        shoulder = math.atan2(wz, wr) - math.atan2(self.l2 * math.sin(elbow),
                                                   self.l1 + self.l2 * math.cos(elbow))
        if self.claw_mount == "rigid":
            elbow += self.tool_angle  # from the virtual link back to the real forearm

        if self.bend_limits:
            bend = 180 + math.degrees(elbow)  # angle between upper arm and forearm
            lo, hi = self.bend_limits
            if not lo <= bend <= hi:
                raise UnreachableError(f"elbow would bend to {bend:.0f}°, "
                                       f"allowed {lo}-{hi}°")

        joints = {"base": math.degrees(base), "shoulder": math.degrees(shoulder)}
        if self.claw_mount == "wrist":
            joints["wrist"] = math.degrees(-math.pi / 2 - shoulder - elbow)
        if self.elbow_mode == "absolute":
            elbow = shoulder + elbow
        joints["elbow"] = math.degrees(elbow)
        return joints


class BoardGeometry:
    """Converts chess squares into (x, y) in mm (centre of the square).

    Two ways to describe the board in arm_config.json:

    1. Simple, from the square size and where the arm sits:
         "square_size": 20.9,
         "arm_side": "white",          # the arm sits behind white's side (rank 1),
                                       # or "black" (rank 8), "a-file" or "h-file"
         "near_edge_distance": 25,     # base axis -> nearest edge of the board's
                                       # playing area, mm
         "side_offset": 0              # board centre's shift to the arm's left
                                       # (+) or right (-), mm; 0 = centred
    2. Measured: the centres of a1, h1 and a8 as [x, y]. Use this if the board
       is rotated or the simple numbers don't land exactly on the squares.
    """

    def __init__(self, cfg: dict):
        if "square_size" in cfg:
            self.a1, self.h1, self.a8 = (self._centre(cfg, f, r)
                                         for f, r in ((0, 0), (7, 0), (0, 7)))
        else:
            self.a1, self.h1, self.a8 = cfg["a1"], cfg["h1"], cfg["a8"]

    @staticmethod
    def _centre(cfg, file, rank):
        s = cfg["square_size"]
        d = cfg.get("near_edge_distance", 0)
        off = cfg.get("side_offset", 0)
        side = cfg.get("arm_side", "white")
        # (steps away from the arm, steps to the arm's left), counted from the
        # near-left corner square, for each side the arm can sit on.
        away, left = {
            "white":  (rank,     7 - file),
            "black":  (7 - rank, file),
            "a-file": (file,     rank),
            "h-file": (7 - file, 7 - rank),
        }[side]
        return (d + (away + 0.5) * s, (left - 3.5) * s + off)

    def square_xy(self, square: int) -> tuple:
        f = chess.square_file(square) / 7
        r = chess.square_rank(square) / 7
        return tuple(self.a1[i] + f * (self.h1[i] - self.a1[i]) + r * (self.a8[i] - self.a1[i])
                     for i in (0, 1))


class Graveyard:
    """A grid of spots beside the board where captured pieces are put."""

    def __init__(self, cfg: dict):
        self.first = cfg["first"]
        self.col_step = cfg["col_step"]
        self.row_step = cfg["row_step"]
        self.columns = cfg["columns"]
        self.slots = cfg["slots"]
        self.used = 0

    def slot_xy(self, i: int) -> tuple:
        col, row = i % self.columns, i // self.columns
        return tuple(self.first[k] + col * self.col_step[k] + row * self.row_step[k]
                     for k in (0, 1))

    def next_slot(self) -> tuple:
        if self.used >= self.slots:
            raise ArmError("Graveyard is full.")
        xy = self.slot_xy(self.used)
        self.used += 1
        return xy

    def all_slots(self):
        return [self.slot_xy(i) for i in range(self.slots)]

    def reset(self):
        self.used = 0


# --------------------------------------------------------------------------- #
# The arm
# --------------------------------------------------------------------------- #
JOG_KEYS = {"b": "base", "s": "shoulder", "e": "elbow", "c": "claw"}
JOG_HELP = """Nudge a joint: a letter, + or -, and optionally how many seconds.
    b = base (+ turns left)       s = shoulder (+ leans back)
    e = forearm (+ tips up)       c = claw (+ closes)
  e.g.  s+   e-   b+0.5   c-
Press Enter on an empty line when you're done."""

REFERENCE_HELP = """Line the arm up in its reference pose:
    base      pointing straight across the board toward White
              (a positional base turns there by itself; if it's off,
              fix its offset with: python3 robot_arm.py servo base)
    shoulder  upper arm (mid arm) straight up
    forearm   level with the board
    claw      open"""


class RobotArm:
    """Moves the claw tip: positional servos by angle, continuous ones by timing."""

    def __init__(self, config: dict, driver: ServoDriver, simulate: bool = False,
                 verbose: bool = False, prompt=input):
        servos = config["servos"]
        self.driver = driver
        self.kinematics = ArmKinematics(config["geometry"])
        self.joints = {n: make_joint(n, servos[n]) for n in JOINTS if n in servos}
        self.claw_cfg = servos["claw"]
        self.reference = config.get("reference", {"base": 0, "shoulder": 90, "elbow": 0})
        self.home_xyz = tuple(config["home"])
        motion = config.get("motion", {})
        self.segment_mm = motion.get("segment_mm", 15)
        self.settle_s = motion.get("settle_s", 0.15)
        self.jog_s = motion.get("jog_s", 0.1)
        self.min_run_s = motion.get("min_run_s", 0.02)
        self.tick_s = motion.get("tick_s", 0.02)  # step time for positional servos
        self.simulate = simulate
        self.verbose = verbose or simulate
        self.prompt = prompt
        self.position = None     # claw tip (x, y, z) if known
        self.holding = False     # True while the claw is squeezing a piece
        self.claw_open = None    # True / False / None = unknown
        # Servos this program has sent pulses to. Until a servo is used it gets
        # no pulses at all (an FS90R with no pulses stays still), so e.g.
        # `servo base` can't make an untrimmed elbow creep.
        self.started = set()

    # -- basics ------------------------------------------------------------ #
    def _log(self, msg):
        if self.verbose:
            print(f"  [arm] {msg}")

    def _sleep(self, seconds):
        if not self.simulate and seconds > 0:
            time.sleep(seconds)

    def _claw_pulse(self, sign: int, us: int = None) -> int:
        c = self.claw_cfg
        return (c.get("stop_us", 1500)
                + c.get("direction", 1) * sign * (c.get("drive_us", 80) if us is None else us))

    def _pulse(self, name: str, us: int):
        self.started.add(name)
        self.driver.set_pulse(name, us)

    def stop_all(self):
        """Stop every servo that has been used (the claw keeps squeezing if
        it's holding a piece).

        Continuous servos get their stop pulse; positional servos keep holding
        the last angle they were given. Servos never used get nothing.
        """
        for name, joint in self.joints.items():
            if name not in self.started:
                continue
            if joint.kind == "continuous":
                self.driver.set_pulse(name, joint.stop_us)
            elif joint.angle is not None:
                self.driver.set_pulse(name, joint.pulse_for(joint.angle))
        if "claw" in self.started:
            self.driver.set_pulse("claw", self._claw_pulse(+1, self.claw_cfg.get("squeeze_us", 25))
                                  if self.holding else self.claw_cfg.get("stop_us", 1500))

    @property
    def known(self) -> bool:
        return all(j.angle is not None for j in self.joints.values())

    def joint_angles(self, x, y, z) -> dict:
        """Joint angles for a claw-tip point; raises UnreachableError if impossible."""
        deg = self.kinematics.solve(x, y, z)
        return {n: j.check(deg[n]) for n, j in self.joints.items()}

    # -- driving ----------------------------------------------------------- #
    def _set_positional(self, name: str, deg: float):
        """Point a positional servo at `deg` straight away."""
        j = self.joints[name]
        j.angle = deg
        self._pulse(name, j.pulse_for(deg))

    def _drive(self, targets: dict):
        """Move every joint toward its target at once.

        Continuous joints run at full speed, each for its own time. Positional
        joints step a little every tick_s, so they turn at max_speed_deg_s.
        """
        runs = {}    # continuous: name -> (seconds, sign)
        glides = {}  # positional: name -> (from, to, seconds)
        for name, target in targets.items():
            j = self.joints[name]
            delta = target - j.angle
            if j.kind == "continuous":
                sign = 1 if delta > 0 else -1
                seconds = abs(delta) / j.speed[sign]
                if seconds >= self.min_run_s:
                    runs[name] = (seconds, sign)
            elif abs(delta) > 1e-6:
                glides[name] = (j.angle, target, abs(delta) / j.max_speed)
        if not runs and not glides:
            return
        total = max(t[0] for t in runs.values()) if runs else 0
        total = max([total] + [g[2] for g in glides.values()])
        running = set(runs)
        start = time.monotonic()
        t = 0.0
        try:
            for name in runs:
                self._pulse(name, self.joints[name].run_pulse(runs[name][1]))
            while True:
                for name, (a0, a1, seconds) in glides.items():
                    self._set_positional(name, a1 if t >= seconds else a0 + (a1 - a0) * t / seconds)
                for name in sorted(running):
                    seconds, sign = runs[name]
                    if t >= seconds - 1e-9:
                        j = self.joints[name]
                        self._pulse(name, j.stop_us)
                        j.angle += sign * seconds * j.speed[sign]
                        running.discard(name)
                if t >= total - 1e-9:
                    break
                # Wake for the next positional step or the next servo to stop.
                nxt = min([total, (math.floor(t / self.tick_s + 1e-9) + 1) * self.tick_s]
                          + [runs[n][0] for n in running])
                if self.simulate:
                    t = nxt
                else:
                    wait = start + nxt - time.monotonic()
                    if wait > 0:
                        time.sleep(wait)
                    t = max(nxt, time.monotonic() - start)
        finally:
            for name in running:  # interrupted: stopped early, position unknown
                self._pulse(name, self.joints[name].stop_us)
                self.joints[name].angle = None

    def move_to(self, x, y, z) -> None:
        """Move the claw tip to (x, y, z), in short segments along a straight line."""
        target = self.joint_angles(x, y, z)  # check it's reachable before moving
        self.ensure_known()
        if self.position is None:
            waypoints = [target]
        else:
            n = max(1, math.ceil(math.dist(self.position, (x, y, z)) / self.segment_mm))
            waypoints = [self.joint_angles(*(p + (t - p) * i / n
                                             for p, t in zip(self.position, (x, y, z))))
                         for i in range(1, n + 1)]
        self._log(f"move to ({x:.0f}, {y:.0f}, {z:.0f}) mm  -> joints: "
                  + ", ".join(f"{n} {a:.1f}°" for n, a in target.items()))
        for angles in waypoints:
            self._drive(angles)
        self._sleep(self.settle_s)
        self.position = (x, y, z)

    def home(self):
        self.move_to(*self.home_xyz)

    # -- lining up --------------------------------------------------------- #
    def jog(self, name: str, sign: int, seconds: float):
        """Run one servo briefly (for lining up and calibration).

        A positional joint turns as far as it would in `seconds` at its
        max_speed_deg_s, stopping at its limits.
        """
        if name == "claw":
            self._pulse("claw", self._claw_pulse(sign))
            self._sleep(seconds)
            self._pulse("claw", self.claw_cfg.get("stop_us", 1500))
            self.claw_open, self.holding = None, False
            return
        j = self.joints[name]
        self.position = None
        if j.kind == "positional":
            if j.angle is None:
                self._set_positional(name, self.reference.get(name, 0))
            target = j.clamp(j.angle + sign * seconds * j.max_speed)
            if abs(target - j.angle) < 1e-6:
                print(f"{name} is at its limit ({j.angle:.0f}°).")
            self._drive({name: target})
            return
        self._pulse(name, j.run_pulse(sign))
        try:
            self._sleep(seconds)
        finally:
            self._pulse(name, j.stop_us)
        if j.angle is not None:
            j.angle += sign * seconds * j.speed[sign]

    def parse_jog(self, text: str):
        m = re.fullmatch(r"([bsec])([+-])(\d*\.?\d+)?", text.replace(" ", ""))
        if not m:
            raise ValueError("Type a letter (b, s, e, c), then + or -, e.g. s+ or e-0.3")
        seconds = float(m.group(3)) if m.group(3) else self.jog_s
        if not 0 < seconds <= 3:
            raise ValueError("Use 3 seconds or less per nudge.")
        return JOG_KEYS[m.group(1)], (1 if m.group(2) == "+" else -1), seconds

    def jog_loop(self, aligning: bool = False):
        print(JOG_HELP)
        while True:
            try:
                text = self.prompt("jog> ").strip().lower()
            except EOFError:
                break
            if not text:
                break
            try:
                name, sign, seconds = self.parse_jog(text)
                if aligning and self.joints.get(name) and self.joints[name].kind == "positional":
                    print(f"The {name} is a positional servo: it points where it's told, so it "
                          f"doesn't need lining up.\nIf it's off, fix its offset afterwards "
                          f"with: python3 robot_arm.py servo {name}")
                    continue
                self.jog(name, sign, seconds)
            except ValueError as err:
                print(err)

    def _positional_to_reference(self):
        for name, j in self.joints.items():
            if j.kind == "positional":
                if j.angle is None:
                    self._set_positional(name, self.reference.get(name, 0))
                else:
                    self._drive({name: self.reference.get(name, 0)})

    def align(self):
        """Have the person line the arm up in the reference pose, then trust it."""
        self._positional_to_reference()
        if self.simulate:
            print("  [arm] (simulated) arm lined up in the reference pose")
        else:
            print(REFERENCE_HELP)
            self.jog_loop(aligning=True)
        for name, j in self.joints.items():
            if j.kind == "continuous":
                j.angle = self.reference[name]
        self.position = None
        self.claw_open, self.holding = True, False

    def ensure_known(self):
        if self.known:
            return
        if all(j.angle is not None for j in self.joints.values() if j.kind == "continuous"):
            self._positional_to_reference()  # only positional servos not set yet
            self.position = None
            return
        if not self.simulate:
            print("The arm's position isn't known yet.")
        self.align()

    def sync(self):
        """Go to the reference pose by dead reckoning, then let the person correct it."""
        self.let_go_safely()
        if self.known:
            self._log("move to the reference pose")
            self._drive({n: self.reference[n] for n in self.joints})
        self.align()

    # -- claw -------------------------------------------------------------- #
    def open_claw(self):
        if self.claw_open:
            self.holding = False
            return
        self._log("open claw")
        self._pulse("claw", self._claw_pulse(-1))
        self._sleep(self.claw_cfg.get("open_s", 0.5))
        self._pulse("claw", self.claw_cfg.get("stop_us", 1500))
        self.claw_open, self.holding = True, False

    def close_claw(self, piece_type: int = None):
        """Close onto a piece, then keep a gentle squeeze until open_claw().

        The claw closes for close_s seconds (or the piece's entry in
        close_s_by_piece) so the jaws reach the piece and push against it,
        then keeps pulsing squeeze_us past stop_us: a constant, gentle grip.
        """
        name = chess.piece_name(piece_type) if piece_type else None
        c = self.claw_cfg
        seconds = c.get("close_s_by_piece", {}).get(name, c.get("close_s", 0.5))
        self._log(f"close claw for {seconds} s and hold" + (f" ({name})" if name else ""))
        self._pulse("claw", self._claw_pulse(+1))
        self._sleep(seconds)
        self._pulse("claw", self._claw_pulse(+1, c.get("squeeze_us", 25)))
        self.claw_open, self.holding = False, True
        self._sleep(0.2)

    def let_go_safely(self):
        """If holding a piece, have someone take it before the claw opens."""
        if self.holding:
            self.prompt("The claw is holding a piece. Hold it, then press Enter to open the claw...")
            self.open_claw()

    # -- shutting down ----------------------------------------------------- #
    def shutdown(self):
        try:
            self.let_go_safely()
            if self.known:
                self.home()
        finally:
            self.stop_all()
            self.driver.release()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.shutdown()


# --------------------------------------------------------------------------- #
# Chess moves -> arm motions
# --------------------------------------------------------------------------- #
class ChessMoveExecutor:
    """Carries out a python-chess Move on the physical board with the arm."""

    def __init__(self, arm: RobotArm, board: BoardGeometry, graveyard: Graveyard,
                 heights: dict, prompt=input):
        self.arm = arm
        self.board = board
        self.graveyard = graveyard
        # Travel height: either fixed ("travel"), or worked out per piece from
        # "tallest_piece" + "clearance" so a carried piece, hanging below the
        # claw tip, clears every piece standing on the board.
        self.fixed_travel = heights.get("travel")
        self.tallest = heights.get("tallest_piece")
        self.clearance = heights.get("clearance", 10)
        if self.fixed_travel is None and self.tallest is None:
            raise ArmError('heights needs "tallest_piece" (or a fixed "travel")')
        self.grip_z = heights["grip"]
        self.release_extra = heights.get("release_extra", 3)
        self.prompt = prompt

    def grip_height(self, piece_type: int) -> float:
        return self.grip_z[chess.piece_name(piece_type)]

    def travel_height(self, piece_type: int = None) -> float:
        """Claw-tip height for moving across the board while carrying piece_type."""
        if self.fixed_travel is not None:
            return self.fixed_travel
        carried = self.grip_height(piece_type) if piece_type else 0
        return self.tallest + self.clearance + carried

    # -- primitive pick/place ------------------------------------------------ #
    def _pick(self, xy, z, piece_type):
        travel = self.travel_height(piece_type)
        self.arm.move_to(*xy, travel)
        self.arm.open_claw()
        self.arm.move_to(*xy, z)
        self.arm.close_claw(piece_type)  # keeps squeezing until _place opens it
        self.arm.move_to(*xy, travel)

    def _place(self, xy, z, piece_type):
        travel = self.travel_height(piece_type)
        self.arm.move_to(*xy, travel)
        self.arm.move_to(*xy, z + self.release_extra)
        self.arm.open_claw()
        self.arm.move_to(*xy, travel)

    def move_piece(self, from_sq: int, to_sq: int, piece_type: int):
        z = self.grip_height(piece_type)
        self._pick(self.board.square_xy(from_sq), z, piece_type)
        self._place(self.board.square_xy(to_sq), z, piece_type)

    def remove_piece(self, square: int, piece_type: int):
        z = self.grip_height(piece_type)
        self._pick(self.board.square_xy(square), z, piece_type)
        self._place(self.graveyard.next_slot(), z, piece_type)

    # -- full chess move ----------------------------------------------------- #
    def execute(self, board: chess.Board, move: chess.Move):
        """`board` must be the position BEFORE `move` is played."""
        piece = board.piece_at(move.from_square)

        if board.is_capture(move):
            if board.is_en_passant(move):
                cap_sq = chess.square(chess.square_file(move.to_square),
                                      chess.square_rank(move.from_square))
            else:
                cap_sq = move.to_square
            self.remove_piece(cap_sq, board.piece_at(cap_sq).piece_type)

        self.move_piece(move.from_square, move.to_square, piece.piece_type)

        if board.is_castling(move):
            rank = chess.square_rank(move.from_square)
            if board.is_kingside_castling(move):
                rook_from, rook_to = chess.square(7, rank), chess.square(5, rank)
            else:
                rook_from, rook_to = chess.square(0, rank), chess.square(3, rank)
            self.move_piece(rook_from, rook_to, chess.ROOK)

        if move.promotion:
            self.remove_piece(move.to_square, chess.PAWN)
            self.arm.home()
            self.prompt(f"Place a {chess.piece_name(move.promotion)} on "
                        f"{chess.square_name(move.to_square)}, then press Enter...")

        self.arm.home()

    def verify(self) -> list:
        """Check that every square and graveyard slot is reachable. Returns problems."""
        problems = []
        heights = {self.travel_height(), *self.grip_z.values(),
                   *(z + self.release_extra for z in self.grip_z.values()),
                   *(self.travel_height(p) for p in chess.PIECE_TYPES)}
        spots = [(chess.square_name(s), self.board.square_xy(s)) for s in chess.SQUARES]
        spots += [(f"graveyard slot {i + 1}", xy)
                  for i, xy in enumerate(self.graveyard.all_slots())]
        for label, (x, y) in spots:
            for z in sorted(heights):
                try:
                    self.arm.joint_angles(x, y, z)
                except UnreachableError as err:
                    problems.append(f"{label} at z={z}: {err}")
                    break
        try:
            self.arm.joint_angles(*self.arm.home_xyz)
        except UnreachableError as err:
            problems.append(f"home: {err}")
        return problems


# --------------------------------------------------------------------------- #
# Setup helpers
# --------------------------------------------------------------------------- #
def load_config(path: str = DEFAULT_CONFIG) -> dict:
    with open(path) as f:
        return json.load(f)


def build_arm(config_path: str = DEFAULT_CONFIG, simulate: bool = False,
              verbose: bool = False):
    """Create (arm, executor) from a config file."""
    config = load_config(config_path)
    driver_name = "sim" if simulate else config.get("driver", "gpio")
    if driver_name not in DRIVERS:
        raise ArmError(f"Unknown driver '{driver_name}'. Use one of: {', '.join(DRIVERS)}")
    driver = DRIVERS[driver_name](config["servos"])
    arm = RobotArm(config, driver, simulate=simulate, verbose=verbose)
    if not simulate:
        # A continuous-rotation servo keeps turning for as long as it gets a
        # "move" pulse, and the hardware PWM pins keep pulsing even after this
        # program ends. So stop every servo however the program exits.
        atexit.register(_emergency_stop, arm)
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
        signal.signal(signal.SIGHUP, lambda *_: sys.exit(1))
    executor = ChessMoveExecutor(arm, BoardGeometry(config["board"]),
                                 Graveyard(config["graveyard"]), config["heights"])
    return arm, executor


def _emergency_stop(arm):
    try:
        arm.stop_all()
        arm.driver.release()
    except Exception:
        pass


def save_setting(config_path: str, servo: str, values: dict):
    """Write new values for one servo into arm_config.json."""
    config = load_config(config_path)
    config["servos"][servo].update(values)
    text = json.dumps(config, indent=2, ensure_ascii=False)
    # Keep small objects and lists (each servo, [x, y] points) on one line.
    flat = re.compile(r"([\[{])\n\s*((?:[^\[\]{}]|\{\})*?)\n\s*([\]}])")
    text = flat.sub(lambda m: m.group(1) + re.sub(r",\n\s*", ", ", m.group(2)) + m.group(3), text)
    with open(config_path, "w") as f:
        f.write(text + "\n")


def _ask_yes(question: str) -> bool:
    return input(question + " [y/N] ").strip().lower().startswith("y")


def cmd_trim(arm: RobotArm, name: str, config_path: str):
    """Find the pulse at which a servo stands still."""
    cfg = load_config(config_path)["servos"][name]
    us = cfg.get("stop_us", 1500)
    print(f"Finding the {name} servo's stop point. It's still when it doesn't creep at all.")
    print("Type + or - to change the pulse by 2 µs, ++ or -- for 10 µs, Enter when it's still.")
    steps = {"+": 2, "-": -2, "++": 10, "--": -10}
    while True:
        arm._pulse(name, us)
        text = input(f"  {name}: {us} µs > ").strip()
        if not text:
            break
        if text not in steps:
            print("  Type +, -, ++ or --, or just Enter.")
            continue
        us += steps[text]
    arm.driver.release()
    print(f'{name}: "stop_us": {us}')
    if _ask_yes("Save it to arm_config.json?"):
        save_setting(config_path, name, {"stop_us": us})
        print("Saved.")


def cmd_servo(arm: RobotArm, name: str, angle: float, config_path: str):
    """Point a positional servo at raw servo angles to find its offset and direction."""
    j = arm.joints[name]
    angle = j.offset if angle is None else angle
    print(f"Pointing the {name} servo at servo angles (0-180). Find the angle at which")
    print("the arm points straight across the board toward White.")
    print("Type another angle (e.g. 95, or +2 / -2 to adjust), Enter when it's right.")
    while True:
        arm._pulse(name, servo_pulse(angle, j.min_pulse_us, j.max_pulse_us))
        text = input(f"  {name} at servo angle {angle:g}° > ").strip()
        if not text:
            break
        try:
            new = angle + float(text) if text[0] in "+-" else float(text)
        except ValueError:
            print("  Type an angle from 0 to 180, or +N / -N.")
            continue
        if not 0 <= new <= 180:
            print("  Stay between 0 and 180.")
            continue
        angle = new
    angle = int(angle) if angle == int(angle) else round(angle, 1)
    results = {"offset": angle}
    test = angle + 20 if angle <= 160 else angle - 20
    input(f"Now it will turn to servo angle {test:g}°. Press Enter...")
    arm._pulse(name, servo_pulse(test, j.min_pulse_us, j.max_pulse_us))
    turned_left = _ask_yes(f"Did it turn LEFT (seen from behind the arm)?")
    results["direction"] = 1 if turned_left == (test > angle) else -1
    arm._pulse(name, servo_pulse(angle, j.min_pulse_us, j.max_pulse_us))
    print(f"\n{name}: " + ", ".join(f'"{k}": {v:g}' for k, v in results.items()))
    if _ask_yes("Save these to arm_config.json?"):
        save_setting(config_path, name, results)
        print("Saved.")
    arm.driver.release()


SPEED_DIRECTIONS = {"base": "turn LEFT (seen from behind the arm)",
                    "shoulder": "lean BACK (upper arm tilting toward the arm's rear)",
                    "elbow": "tip UP (forearm's far end rising)"}


def cmd_speed(arm: RobotArm, name: str, seconds: float, config_path: str):
    """Check a joint's direction, then measure its speed both ways."""
    j = arm.joints[name]
    print(f"Measuring the {name}'s speed. Start with the arm in a pose where the {name}")
    print(f"can move about {seconds * 90:.0f}° both ways without hitting anything.")
    input(f"Press Enter to nudge it the + way for a moment...")
    arm.jog(name, +1, 0.3)
    if not _ask_yes(f"Did it {SPEED_DIRECTIONS[name]}?"):
        j.direction = -j.direction
        print(f"OK, reversing it (direction {j.direction}).")
    results = {}
    for sign, label in ((+1, "plus"), (-1, "minus")):
        way = SPEED_DIRECTIONS[name] if sign > 0 else "go the opposite way"
        print(f"\nMark where the {name} points now (a pencil mark or a printed protractor helps).")
        input(f"Press Enter to run it for {seconds} s (it should {way})...")
        arm.jog(name, sign, seconds)
        while True:
            try:
                deg = float(input("How many degrees did it move? ").strip())
                if deg > 0:
                    break
            except ValueError:
                pass
            print("Enter a number of degrees above 0.")
        results[f"deg_per_s_{label}"] = round(deg / seconds, 1)
    results["direction"] = j.direction
    arm.driver.release()
    print(f"\n{name}: " + ", ".join(f'"{k}": {v}' for k, v in results.items()))
    if _ask_yes("Save these to arm_config.json?"):
        save_setting(config_path, name, results)
        print("Saved.")


def main() -> int:
    commands = """commands:
  check                  check every square is reachable (add --sim: nothing moves)
  servo base [ANGLE]     point the (positional) base servo at servo angles to
                         find its offset (pointing at White) and direction
  trim NAME              find a continuous servo's stop pulse, so it doesn't creep
                         (NAME = shoulder, elbow or claw)
  speed NAME [SECONDS]   check a joint's direction and measure its speed both ways
                         (shoulder or elbow; runs 0.5 s each way by default)
  jog                    nudge the joints by hand (b+, s-, e+0.3, c- ...)
  pulse NAME MICROSECONDS  send one servo a raw pulse until Enter (1500 = about stop)
  home                   line the arm up if needed, then go to the home position
  hover SQUARE [PIECE]   hover over a square, e.g. hover e4
  touch SQUARE [PIECE]   lower to a piece's grab height, e.g. touch e8 king
  claw open|close [PIECE]  open, or close and squeeze, the claw
  move FROM TO           pick up a piece and put it down, e.g. move e7 e5

calibrate in this order: servo base, trim shoulder / elbow / claw, then
speed shoulder / elbow, then set the claw's open_s / close_s in arm_config.json.

examples:
  python3 robot_arm.py --sim check
  python3 robot_arm.py servo base
  python3 robot_arm.py trim elbow
  python3 robot_arm.py speed shoulder 1
  python3 robot_arm.py hover e4"""
    ap = argparse.ArgumentParser(description="Calibrate and test the chess robot arm.",
                                 epilog=commands,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=DEFAULT_CONFIG)
    ap.add_argument("--sim", action="store_true", help="No hardware; just print motions")
    ap.add_argument("command", nargs="?",
                    choices=["check", "servo", "trim", "speed", "jog", "pulse", "home",
                             "hover", "touch", "claw", "move"])
    ap.add_argument("args", nargs="*")
    a = ap.parse_args()
    if a.command is None:
        print("Tell robot_arm.py what to do.\n")
        ap.print_help()
        return 1

    arm, executor = build_arm(a.config, simulate=a.sim, verbose=True)
    servo_names = list(arm.joints) + ["claw"]

    continuous = [n for n, j in arm.joints.items() if j.kind == "continuous"]
    positional = [n for n, j in arm.joints.items() if j.kind == "positional"]

    def servo_arg(i=0, allowed=None):
        allowed = servo_names if allowed is None else allowed
        if len(a.args) > i and a.args[i] in servo_names and a.args[i] not in allowed:
            kind = "positional" if a.args[i] in positional else "continuous"
            hint = (f"use: servo {a.args[i]}" if kind == "positional"
                    else f"use trim / speed {a.args[i]}")
            raise ValueError(f"The {a.args[i]} is a {kind} servo, so {a.command} "
                             f"doesn't apply ({hint}).")
        if len(a.args) <= i or a.args[i] not in allowed:
            raise ValueError(f"Name a servo: {', '.join(allowed) or '(none of that kind)'}")
        return a.args[i]

    try:
        if a.command == "check":
            problems = executor.verify()
            for p in problems:
                print("UNREACHABLE:", p)
            print("All squares, graveyard slots and home are reachable."
                  if not problems else f"{len(problems)} problem(s) found.")
            return 1 if problems else 0

        if a.command == "servo":
            name = servo_arg(allowed=positional)
            cmd_servo(arm, name, float(a.args[1]) if len(a.args) > 1 else None, a.config)
            return 0
        if a.command == "trim":
            cmd_trim(arm, servo_arg(allowed=continuous + ["claw"]), a.config)
            return 0
        if a.command == "speed":
            name = servo_arg(allowed=continuous)
            cmd_speed(arm, name, float(a.args[1]) if len(a.args) > 1 else 0.5, a.config)
            return 0
        if a.command == "jog":
            arm.jog_loop()
            arm.stop_all()
            arm.driver.release()
            return 0
        if a.command == "pulse":
            name, us = servo_arg(), int(a.args[1]) if len(a.args) > 1 else None
            if us is None or not 500 <= us <= 2500:
                raise ValueError("Give a pulse from 500 to 2500 µs, e.g. pulse elbow 1500")
            arm._pulse(name, us)
            input(f"{name} getting {us} µs pulses. Press Enter to stop...")
            arm.stop_all()
            arm.driver.release()
            return 0

        if a.command == "home":
            arm.home()
        elif a.command in ("hover", "touch"):
            sq = chess.parse_square(a.args[0])
            piece = chess.PIECE_NAMES.index(a.args[1]) if len(a.args) > 1 else chess.PAWN
            x, y = executor.board.square_xy(sq)
            z = (executor.travel_height(piece) if a.command == "hover"
                 else executor.grip_height(piece))
            arm.home()
            arm.move_to(x, y, executor.travel_height(piece))
            if a.command == "touch":
                arm.move_to(x, y, z)
            input("Press Enter to return home...")
            if a.command == "touch":
                arm.move_to(x, y, executor.travel_height(piece))
        elif a.command == "claw":
            arm.ensure_known()
            if a.args and a.args[0] == "open":
                arm.claw_open = False  # open it even if it thinks it's open
                arm.open_claw()
            elif a.args and a.args[0] == "close":
                arm.close_claw(chess.PIECE_NAMES.index(a.args[1]) if len(a.args) > 1 else None)
            else:
                raise ValueError("Use: claw open, or claw close [PIECE]")
            input("Press Enter to finish...")
        elif a.command == "move":
            frm, to = chess.parse_square(a.args[0]), chess.parse_square(a.args[1])
            arm.home()
            executor.move_piece(frm, to, chess.PAWN)  # grips at pawn height
        arm.shutdown()
    except (ArmError, IndexError, ValueError, KeyboardInterrupt) as err:
        if isinstance(err, KeyboardInterrupt):
            print("\nStopped.")
        else:
            print("Error:", err, file=sys.stderr)
        arm.stop_all()
        try:
            arm.let_go_safely()
        finally:
            arm.stop_all()
            arm.driver.release()
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
