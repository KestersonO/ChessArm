#!/usr/bin/env python3
"""
Robot-arm control for the Stockfish chess player.

Drives hobby servos straight from the Raspberry Pi's GPIO pins, so that a
4-servo arm (base, shoulder, elbow, claw) can carry out a chess move: plain
moves, captures, en passant, castling and promotion. No daemon is needed.

Servo pulses (Pi 4):
  * GPIO 18 and 19 use the Pi's two hardware PWM channels: rock-steady pulses.
    Put the servos that hold still under load here (claw and shoulder).
    Enable them once by adding this line to /boot/firmware/config.txt
    (/boot/config.txt on older Raspberry Pi OS) and rebooting:
        dtoverlay=pwm-2chan
  * Any other pin uses lgpio's software-timed pulses (python3-lgpio, included
    with current Raspberry Pi OS). These can make a servo fidget slightly.

While the claw carries a piece it keeps squeezing: its servo is held at a
"closed" angle a few degrees past where the jaws touch the piece, and the
pulse keeps being sent until the claw is opened again.

All arm-specific numbers live in arm_config.json. Distances are millimetres in
the arm's frame: origin on the table directly under the base axis, +x straight
forward from the arm, +y to the arm's left, +z up.

Calibration / test commands (add --sim to try them with no hardware):
    python3 robot_arm.py check              # is every square reachable?
    python3 robot_arm.py servo base 90      # set one servo to a raw angle
    python3 robot_arm.py home               # go to the home position
    python3 robot_arm.py hover e4 [king]    # hover over a square (at the travel height for that piece)
    python3 robot_arm.py touch e4 [king]    # lower to that piece's grab height (default pawn)
    python3 robot_arm.py claw open|close
    python3 robot_arm.py move e2 e4         # pick a piece up and put it down

Each servo's config has offset and direction: the servo angle is
offset + direction * joint_angle, where joint angles are:
    base      0 = pointing along +x (straight at the board), + = turning left
    shoulder  0 = upper arm horizontal, + = raising
    elbow     elbow_mode "relative": 0 = forearm in line with upper arm,
                  - = bending down (elbow servo sits at the elbow joint)
              elbow_mode "absolute": forearm angle from horizontal, + = up
                  (elbow servo sits at the base and drives the forearm by a rod)
    wrist     optional; 0 = claw in line with forearm, - = tilting down

How the claw hangs off the forearm (geometry.claw_mount):
    "level"  the claw keeps the same angle to the table however the arm moves
             (parallel-linkage arms). tool_forward / tool_down are the claw
             tip's offset from the forearm's end joint, in mm.
    "rigid"  the claw is fixed to the forearm and tilts with it. Measure from
             the elbow pivot along the forearm's centre line: tool_length is how
             far past the forearm's length the claw tip reaches along that line,
             and tool_drop is how far the tip sits below that line (0 if the
             claw points straight out along the forearm).

Optional geometry.elbow_bend_limits = [min, max] limits the angle between the
upper arm and forearm (180 = straight), for arms whose rods or brackets
collide when folded too far or opened too wide.
    "wrist"  a wrist servo keeps the claw pointing straight down.
"""

import argparse
import json
import math
import os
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
    def set_angle(self, name: str, angle: float) -> None:
        """Set servo `name` to `angle` degrees (0-180)."""

    def release(self) -> None:
        """Stop sending pulses so the servos go limp and stop jittering."""


class SimulatedDriver(ServoDriver):
    """Stands in for real servos: remembers the angles and prints nothing."""

    def __init__(self, servos_cfg: dict):
        self.angles = {name: None for name in servos_cfg}

    def set_angle(self, name, angle):
        self.angles[name] = angle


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
        self._servos = {}       # name -> (pin, min_us, max_us)
        self._hw = {}           # name -> HardwarePwmChannel
        self._last_us = {}      # name -> last pulse width sent
        self._lgpio = self._chip = None
        chip_dir = self._find_pwm_chip()

        for name, cfg in servos_cfg.items():
            pin = cfg["pin"]
            self._servos[name] = (pin, cfg.get("min_pulse_us", 500),
                                  cfg.get("max_pulse_us", 2500))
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

    def set_angle(self, name, angle):
        pin, lo, hi = self._servos[name]
        us = int(round(lo + (hi - lo) * angle / 180))
        us = max(500, min(2500, us))
        if self._last_us.get(name) == us:
            return  # unchanged: the pulse is still being sent
        self._last_us[name] = us
        if name in self._hw:
            self._hw[name].set_pulse_us(us)
        else:
            self._lgpio.tx_servo(self._chip, pin, us)

    def release(self):
        for channel in self._hw.values():
            channel.stop()
        if self._lgpio is not None:
            for name, (pin, _, _) in self._servos.items():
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
    """Maps a joint angle (degrees) to the servo angle that produces it."""

    def __init__(self, name: str, cfg: dict):
        self.name = name
        self.offset = cfg.get("offset", 90)
        self.direction = cfg.get("direction", 1)
        self.min_angle = cfg.get("min_angle", 0)
        self.max_angle = cfg.get("max_angle", 180)

    def servo_angle(self, joint_deg: float) -> float:
        angle = self.offset + self.direction * joint_deg
        if not self.min_angle - 1e-6 <= angle <= self.max_angle + 1e-6:
            raise UnreachableError(
                f"{self.name} servo would need {angle:.1f}°, "
                f"allowed {self.min_angle}-{self.max_angle}°")
        return angle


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
class RobotArm:
    """Moves the claw tip in straight lines and opens/closes the claw."""

    def __init__(self, config: dict, driver: ServoDriver, simulate: bool = False,
                 verbose: bool = False, prompt=input):
        servos = config["servos"]
        self.driver = driver
        self.kinematics = ArmKinematics(config["geometry"])
        self.joints = {n: Joint(n, servos[n]) for n in JOINTS if n in servos}
        self.claw_cfg = servos["claw"]
        self.holding = False  # True while the claw is squeezing a piece
        self.prompt = prompt
        self.home_xyz = tuple(config["home"])
        motion = config.get("motion", {})
        self.step_mm = motion.get("step_mm", 5)
        tick = motion.get("step_delay", 0.02)
        self.step_delay = 0 if simulate else tick
        # Largest change any servo may make per step, from the speed limit.
        self.max_step_deg = motion.get("max_speed_deg_s", 30) * tick
        self.settle_delay = 0 if simulate else motion.get("settle_delay", 0.3)
        self.claw_delay = 0 if simulate else motion.get("claw_delay", 0.4)
        self.claw_steps = motion.get("claw_close_steps", 10)
        self.simulate = simulate
        self.verbose = verbose or simulate
        self.position = None
        self.last_angles = None  # servo angles last sent; None = unknown

    def _log(self, msg):
        if self.verbose:
            print(f"  [arm] {msg}")

    def servo_angles(self, x, y, z) -> dict:
        """Servo angles for a point; raises UnreachableError if impossible."""
        joint_deg = self.kinematics.solve(x, y, z)
        return {n: j.servo_angle(joint_deg[n]) for n, j in self.joints.items()}

    def move_to(self, x, y, z) -> None:
        """Move the claw tip in a straight line to (x, y, z)."""
        target = (x, y, z)
        if self.position is None:
            path = [target]
        else:
            dist = math.dist(self.position, target)
            steps = max(1, math.ceil(dist / self.step_mm))
            path = [tuple(p + (t - p) * i / steps for p, t in zip(self.position, target))
                    for i in range(1, steps + 1)]

        # Work out every step before moving, so an impossible move never starts.
        plan = [self.servo_angles(*p) for p in path]
        final = ", ".join(f"{n} {a:.1f}°" for n, a in plan[-1].items())
        self._log(f"move to ({x:.0f}, {y:.0f}, {z:.0f}) mm  -> servos: {final}")

        if self.last_angles is None:
            self._confirm_first_move(plan[-1])
        else:
            plan = self._limit_speed(self.last_angles, plan)

        for angles in plan:
            for name, angle in angles.items():
                self.driver.set_angle(name, angle)
            time.sleep(self.step_delay)
        time.sleep(self.settle_delay)
        self.position = target
        self.last_angles = plan[-1]

    def _limit_speed(self, start: dict, plan: list) -> list:
        """Split steps so no servo turns more than max_step_deg per step."""
        out, prev = [], start
        for angles in plan:
            biggest = max(abs(angles[n] - prev[n]) for n in angles)
            parts = max(1, math.ceil(biggest / self.max_step_deg))
            for i in range(1, parts + 1):
                out.append({n: prev[n] + (angles[n] - prev[n]) * i / parts for n in angles})
            prev = angles
        return out

    def _confirm_first_move(self, angles: dict):
        """The servos' current positions are unknown, so the first move is a
        jump at full servo speed. Say where they're going and wait for Enter."""
        if self.simulate:
            return
        print("The arm's position is unknown, so this first move goes straight to:")
        for name, angle in angles.items():
            print(f"    {name:9s} {angle:6.1f}°")
        self.prompt("Keep clear (and have the servo power switch in reach), "
                    "then press Enter to move...")

    def open_claw(self):
        self._log("open claw")
        self.driver.set_angle("claw", self.claw_cfg["open_angle"])
        self.holding = False
        time.sleep(self.claw_delay)

    def close_claw(self, piece_type: int = None):
        """Close gradually onto a piece, then keep squeezing until open_claw().

        The final angle (closed_angle, or the piece's entry in closed_angles)
        should be a few degrees past where the jaws touch the piece: the servo
        then keeps pushing against it, and the pulse keeps being sent for the
        whole carry, so the grip stays under constant pressure.
        """
        name = chess.piece_name(piece_type) if piece_type else None
        target = self.claw_cfg.get("closed_angles", {}).get(name, self.claw_cfg["closed_angle"])
        start = self.claw_cfg["open_angle"]
        self._log(f"close claw to {target}° and hold" + (f" ({name})" if name else ""))
        for i in range(1, self.claw_steps + 1):
            self.driver.set_angle("claw", start + (target - start) * i / self.claw_steps)
            time.sleep(self.claw_delay / self.claw_steps)
        self.holding = True
        time.sleep(self.claw_delay)

    def let_go_safely(self):
        """If holding a piece, have someone take it before the claw opens."""
        if self.holding:
            self.prompt("The claw is holding a piece. Hold it, then press Enter to open the claw...")
            self.open_claw()

    def home(self):
        self.move_to(*self.home_xyz)

    def set_servo(self, name: str, angle: float):
        """Raw servo control, for calibration."""
        self.driver.set_angle(name, angle)
        self.position = None  # position no longer known
        self.last_angles = None

    def shutdown(self):
        try:
            self.let_go_safely()
            self.home()
        finally:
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
                    self.arm.servo_angles(x, y, z)
                except UnreachableError as err:
                    problems.append(f"{label} at z={z}: {err}")
                    break
        try:
            self.arm.servo_angles(*self.arm.home_xyz)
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
    executor = ChessMoveExecutor(arm, BoardGeometry(config["board"]),
                                 Graveyard(config["graveyard"]), config["heights"])
    return arm, executor


# Angle every servo is set to by `center`, and how to attach each part there.
# arm_config.json's offsets match these poses: base 90, shoulder 0, elbow 90.
CENTER_ANGLE = 90
CENTER_POSE = {
    "base": "the arm points straight across the board toward White (between the d and e files)",
    "shoulder": "the upper arm (mid arm) points straight up",
    "elbow": "the forearm is level with the board",
    "wrist": "the claw points straight down",
    "claw": "the jaws are about half open",
}


def main() -> int:
    commands = """commands:
  check                  check every square is reachable (add --sim: nothing moves)
  center [NAME ...]      set servos to 90° and hold, for attaching the arm parts
                         (all four, or only the ones named, e.g. center shoulder)
  servo NAME ANGLE       set one servo (base, shoulder, elbow, claw) to an angle 0-180
  home                   move to the home position
  hover SQUARE [PIECE]   hover over a square, e.g. hover e4
  touch SQUARE [PIECE]   lower to a piece's grab height, e.g. touch e8 king
  claw open|close [PIECE]  open, or close and squeeze, the claw
  move FROM TO           pick up a piece and put it down, e.g. move e7 e5

examples:
  python3 robot_arm.py --sim check
  python3 robot_arm.py center
  python3 robot_arm.py servo claw 90
  python3 robot_arm.py hover e4"""
    ap = argparse.ArgumentParser(description="Calibrate and test the chess robot arm.",
                                 epilog=commands,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=DEFAULT_CONFIG)
    ap.add_argument("--sim", action="store_true", help="No hardware; just print motions")
    ap.add_argument("command", nargs="?", choices=["check", "center", "servo", "home",
                                                   "hover", "touch", "claw", "move"])
    ap.add_argument("args", nargs="*")
    a = ap.parse_args()
    if a.command is None:
        print("Tell robot_arm.py what to do.\n")
        ap.print_help()
        return 1

    arm, executor = build_arm(a.config, simulate=a.sim, verbose=True)
    try:
        if a.command == "check":
            problems = executor.verify()
            for p in problems:
                print("UNREACHABLE:", p)
            print("All squares, graveyard slots and home are reachable."
                  if not problems else f"{len(problems)} problem(s) found.")
            return 1 if problems else 0

        servo_names = list(arm.joints) + ["claw"]

        if a.command == "center":
            names = a.args or servo_names
            unknown = [n for n in names if n not in servo_names]
            if unknown:
                raise ValueError(f"Unknown servo {', '.join(unknown)}. "
                                 f"Use: {', '.join(servo_names)}")
            print(f"This sets {', '.join(names)} to {CENTER_ANGLE}° at full speed.")
            print("Take the arm parts off those servos first (or keep well clear).")
            input("Press Enter to centre them...")
            for name in names:
                arm.set_servo(name, CENTER_ANGLE)
                print(f"  {name} at {CENTER_ANGLE}°")
                time.sleep(0.3)  # one at a time, to avoid a big current spike
            print()
            for name in names:
                print(f"  {name:9s} attach so that {CENTER_POSE[name]}")
            input("\nThe servos are holding at 90°. Attach the parts without forcing the "
                  "shafts round,\nthen press Enter to release them...")
            arm.driver.release()
            return 0

        if a.command == "servo":
            name, angle = a.args[0], float(a.args[1])
            if name not in servo_names:
                raise ValueError(f"Unknown servo {name}. Use: {', '.join(servo_names)}")
            arm.set_servo(name, angle)
            input(f"{name} at {angle}°. Press Enter to release...")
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
            arm.move_to(x, y, z)
            input("Press Enter to return home...")
        elif a.command == "claw":
            if a.args[0] == "open":
                arm.open_claw()
            else:
                arm.close_claw(chess.PIECE_NAMES.index(a.args[1]) if len(a.args) > 1 else None)
            input("Press Enter to finish...")
        elif a.command == "move":
            frm, to = chess.parse_square(a.args[0]), chess.parse_square(a.args[1])
            arm.home()
            executor.move_piece(frm, to, chess.PAWN)  # grips at pawn height
        arm.shutdown()
    except (ArmError, IndexError, ValueError) as err:
        print("Error:", err, file=sys.stderr)
        arm.let_go_safely()
        arm.driver.release()
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
