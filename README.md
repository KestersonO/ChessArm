# Chess Robot Arm (Stockfish on a Raspberry Pi 4)

You play chess against Stockfish. You move your own pieces by hand and type
your move; Stockfish picks its reply and the robot arm plays it on the board.

---

## 1. Files

Keep the whole `chess-arm` folder together on the Pi, for example at
`/home/pi/chess-arm/`:

```
/home/pi/chess-arm/
├── stockfish_player.py   # the game: run this to play
├── robot_arm.py          # arm control + calibration/test commands
├── arm_config.json       # your arm's pins, measurements and board position
└── chess/                # python-chess 1.11.2 (bundled, GPL-3.0; no install needed)
```

Python finds `chess/` because it sits next to the scripts, so
**python-chess doesn't need installing**. Keep the folder together; it can
have any name and be anywhere.

### Copying the folder onto the Pi (no internet needed)

**USB stick:** copy `chess-arm.zip` onto the stick and plug it into the Pi.
On the Pi desktop it appears under `/media/<your user>/<stick name>/`. Then:

```bash
cp /media/$USER/*/chess-arm.zip ~/
```
```bash
cd ~ && unzip chess-arm.zip
```

(If more than one drive is plugged in, replace `*` with the stick's name;
`ls /media/$USER` shows it.)

**Network cable straight from a laptop:** plug an Ethernet cable between the
laptop and the Pi. No router or internet is needed. If SSH is enabled on the
Pi (`sudo raspi-config` → Interface Options → SSH), then from the laptop:

```bash
scp chess-arm.zip pi@raspberrypi.local:~/
```
```bash
ssh pi@raspberrypi.local
```

Use your Pi's username and hostname if they aren't `pi` / `raspberrypi`.

---

## 2. Software on the Pi

The servos are driven with no daemon: the claw and shoulder use the Pi's two
**hardware PWM** channels (steady pulses), and the base and forearm use
**lgpio** (software-timed pulses). pigpio / `pigpiod` is not used.

### 2a. Check what's installed

```bash
ls /usr/games/stockfish /usr/bin/stockfish 2>/dev/null; python3 -c "import lgpio; print('lgpio OK')"
```

Raspberry Pi OS Bookworm and newer include lgpio. If both show up, skip to **2c**.

### 2b. Install anything missing

**With internet for a few minutes** (e.g. your phone's hotspot):

```bash
sudo apt update
```
```bash
sudo apt install stockfish python3-lgpio
```

**Fully offline:** on the Pi, find its OS version and type:

```bash
grep VERSION_CODENAME /etc/os-release; dpkg --print-architecture
```

On a computer with internet, download the `.deb` files for that exact
version and type from `https://packages.debian.org/<version>/<type>/<package>/download`
(e.g. `https://packages.debian.org/bookworm/arm64/python3-lgpio/download`).
You need `python3-lgpio` and `liblgpio1` (and `stockfish` if it's missing).
Put them in a folder called `debs` on a USB stick, then on the Pi:

```bash
cp -r /media/$USER/*/debs ~/
```
```bash
sudo apt install ~/debs/*.deb
```

If it says a dependency is missing, it names the package. Download that one
the same way and run the install again.

### 2c. Turn on hardware PWM (once)

Open the boot config:

```bash
sudo nano /boot/firmware/config.txt
```

(On older Raspberry Pi OS, Bullseye and earlier, it's `/boot/config.txt`.)
Add this line at the very end, save (Ctrl+O, Enter) and exit (Ctrl+X):

```
dtoverlay=pwm-2chan
```

Reboot:

```bash
sudo reboot
```

Check it worked (should list `pwmchip0`):

```bash
ls /sys/class/pwm/
```

Notes:

- This uses the same hardware as the **3.5 mm headphone jack**, so analog
  audio stops working. HDMI and Bluetooth audio are unaffected.
- If the game says it can't set up hardware PWM, add your user to the `gpio`
  group, then log out and back in:
  ```bash
  sudo usermod -aG gpio $USER
  ```
- If hardware PWM isn't on, everything still works, but the claw and shoulder
  use software pulses too. The game prints a note when that happens.

### 2d. If you set up pigpiod before

It's no longer needed. Stop it so it can't interfere with the servo pins:

```bash
sudo systemctl disable --now pigpiod
```

If Stockfish is somewhere other than `/usr/games` or `/usr/bin`, tell the
program where it is with `--path`, e.g.
`python3 stockfish_player.py --arm --path /home/pi/stockfish`.

---

## 3. Wiring

| Servo              | GPIO (BCM) | Physical pin |
|--------------------|-----------:|-------------:|
| Base (rotation)    | 17         | 11           |
| Shoulder (mid arm) | 18         | 12           |
| Forearm (elbow)    | 27         | 13           |
| Claw               | 19         | 35           |

- Servo **signal** wires go to the GPIO pins above. GPIO 18 and 19 are the
  hardware PWM pins, giving the steadiest pulses, so they're used for the
  servos that hold still under load: the shoulder (holding the arm up) and
  the claw (squeezing a piece). Any other pin works for the base and forearm;
  change `"pin"` in `arm_config.json` if you use different ones.
- Servo **power** (red/black) goes to a **separate 5–6 V supply** that can give
  a few amps, **not** the Pi's 5 V pin. The servos will brown out or reset
  the Pi otherwise.
- **Connect the servo supply's ground to a Pi ground pin** (e.g. physical pin 6).
  Without a shared ground the servos won't respond properly.

---

## 4. Calibrate (`arm_config.json`)

All distances are millimetres. The arm's origin is the point on the **board's
playing surface** directly under the base's rotation axis: **+x** points
straight out from the arm across the board, **+y** to the arm's left, **+z** up.
All heights (`base_height`, grab heights, `tallest_piece`) are measured up from
the board's playing surface.

Run every command below from the folder with the files:

```bash
cd ~/chess-arm
```

Any command can be tried with `--sim` first (prints the motions, moves
nothing), e.g. `python3 robot_arm.py --sim hover e4`.

### 4a. Arm measurements (`"geometry"`)

| Setting             | What to measure |
|---------------------|-----------------|
| `base_height`       | Board's playing surface up to the centre of the shoulder (mid-arm) servo's shaft. |
| `upper_arm`         | Shoulder servo joint to elbow servo joint (100 mm on this arm). |
| `forearm`           | Elbow servo joint to the end of the forearm, along its centre line (107.6 mm on this arm). |
| `tool_length`       | How much farther the claw tip reaches past `forearm` along that same line (27 mm on this arm). |
| `tool_drop`         | How far the claw tip sits below that line (0 on this arm: the claw points straight out). |
| `elbow_bend_limits` | Smallest and largest angle between upper arm and forearm before something hits (180 = straight). Delete the line if there are no limits. |

Leave `"elbow_mode": "absolute"` and `"claw_mount": "rigid"` as they are; they
match this arm (forearm servo at the base, claw tilts with the forearm).

### 4b. Servo offsets (`"servos"`)

**Easiest way: centre the servos, then attach the parts.** Take the arm parts
(horns/linkages) off the base, shoulder and forearm servos, then run:

```bash
python3 robot_arm.py center
```

After you press Enter, it sets every servo to 90° and holds them there. While
they hold, attach each part in this position, without forcing the shaft round:

| Servo    | Attach so that…                                                     | Offset |
|----------|---------------------------------------------------------------------|--------|
| base     | the arm points straight across the board toward White (between the d and e files) | 90 |
| shoulder | the upper arm (mid arm) points **straight up**                      | 0      |
| elbow    | the forearm is **level** with the board                             | 90     |
| claw     | the jaws are about half open                                        | –      |

`arm_config.json` already has these offsets. Press Enter again to release
the servos when you're done. To redo only some, name them:
`python3 robot_arm.py center shoulder elbow`.

The gear teeth on a servo shaft (often 25, about 14° apart) mean a part may
sit a few degrees off. Pick the closest tooth, then fine-tune: nudge the
servo with e.g. `python3 robot_arm.py servo shoulder 93` until the part is
exactly in position. The offset is then that angle for the base and elbow,
or that angle minus 90 for the shoulder (e.g. 93 → offset 3).

Then check each servo's `direction` (table below): try an angle a little
above 90 and see which way the part moves.

The shoulder is mounted pointing straight up, not level, because reaching
the whole board needs the upper arm to swing from about 29° to 149° above
level. That only fits a servo's 0–180° range if straight up is at 90°.

**Or find the offsets with the parts already attached:**

Set a servo to a raw angle with:

```bash
python3 robot_arm.py servo shoulder 90
```

It holds that angle until you press Enter. Use this to find:

| Servo      | `offset` = the servo angle where…                         | `direction` |
|------------|-----------------------------------------------------------|-------------|
| `base`     | the arm points straight at the board (along +x)            | `1` if bigger angles turn it left, else `-1` |
| `shoulder` | the upper arm is horizontal                                | `1` if bigger angles raise it, else `-1` |
| `elbow`    | the forearm is horizontal                                  | `1` if bigger angles raise it, else `-1` |

`min_angle` / `max_angle` stop a servo from being driven into the arm's own
frame. Narrow them if a joint hits something.

If a servo doesn't reach a full 0–180°, or buzzes at the ends, adjust its
`min_pulse_us` / `max_pulse_us` (typical 500–2500).

### 4c. Claw (constant grip)

```bash
python3 robot_arm.py claw open
```

Adjust `open_angle` until the claw opens wide enough to go round any piece.

Then, for each piece type, put the piece in the jaws and raise the angle
until the jaws just touch it:

```bash
python3 robot_arm.py servo claw 105
```

Set that piece's entry in `closed_angles` **3–5° past** the touching angle.
The servo then keeps pressing on the piece for the whole carry. Too far and
the servo runs hot; too little and the piece can slip. (If closing means a
*smaller* angle on your claw, go 3–5° below instead.)

Test a grip (the claw closes and keeps squeezing until you press Enter):

```bash
python3 robot_arm.py claw close king
```

### 4d. Board position (`"board"` and `"heights"`)

The simple way (the default) only needs a few numbers:

| Setting              | Meaning |
|----------------------|---------|
| `square_size`        | Width of one square: **20.9** mm. |
| `arm_side`           | Which side of the board the arm sits on: `"black"` here (behind rank 8; the arm plays Black). Also `"white"`, `"a-file"` or `"h-file"`. |
| `near_edge_distance` | From the base's rotation axis to the nearest edge of the 8×8 squares (not the board's outer frame), in mm. With the round base touching the squares, this is the base's radius (half its diameter). |
| `side_offset`        | How far the centre of the board is to the arm's left (+) or right (−) of straight ahead. 0 if the arm is centred on the board. |

If the board ends up slightly rotated or the arm lands a little off, you can
instead replace those four settings with the measured centres of **a1**, **h1**
and **a8** as `[x, y]`, e.g. `"a1": [35.5, 73.1], "h1": [35.5, -73.1], "a8": [181.8, 73.1]`.
The other squares are worked out from those three.

`heights` (mm above the table, claw tip):

- `grip`: height above the board where the claw tip grabs each piece type.
- `tallest_piece`: full height of the tallest piece (the king).
- `clearance`: extra safety gap, default 10.
- `release_extra`: how far above `grip` it lets go when putting a piece down.

The claw tip travels across the board at `tallest_piece + clearance + grab
height of the piece it carries`. A carried piece hangs below the tip by its
grab height, so this keeps its base `clearance` mm above the top of the
tallest standing piece. (You can instead set a fixed `"travel"` height.)

### 4e. Captured pieces (`"graveyard"`) and `"home"`

- `graveyard.first`: `[x, y]` of the first spot beside the board for captured
  pieces. Further spots go `col_step` apart, `columns` per row, rows
  `row_step` apart, up to `slots` spots in total.
- `home`: `[x, y, z]` where the arm rests between moves, out of your way.

### 4f. Check and test

**Calibrate the servo offsets and directions (4b) before running any
command that moves the whole arm** (`home`, `hover`, `touch`, `move`, or a
game). With the placeholder numbers the arm can drive itself into the board.

Before each first real test, preview the exact servo angles with `--sim`:

```bash
python3 robot_arm.py --sim hover e4
```

Each line shows where every servo will go, e.g.
`move to (131, 10, 86) mm -> servos: base 94.6°, shoulder 95.4°, elbow 111.8°`.
Check them against what you saw while calibrating: e.g. a shoulder angle that
you know points the upper arm down at the board means a wrong offset or
direction.

Servos can't report where they are, so the **first move after starting
jumps at full speed**. The program shows those angles and waits for Enter.
Position the arm roughly at home by hand first if you can. After that, every
servo is limited to `motion.max_speed_deg_s` (30° per second by default).

Check that everything is reachable with these settings (no movement):

```bash
python3 robot_arm.py --sim check
```

Then on the real arm, one step at a time:

```bash
python3 robot_arm.py home
```
```bash
python3 robot_arm.py hover e4
```
```bash
python3 robot_arm.py touch e4
```
```bash
python3 robot_arm.py move e2 e4
```

`hover` should sit right above the centre of e4; `touch` should put the claw
at pawn-gripping height there. Add a piece name to check its grab height,
e.g. `python3 robot_arm.py touch e8 king`. If it's off, re-check the board positions and
servo offsets.

---

## 5. Play

```bash
python3 stockfish_player.py --arm
```

Common options:

| Option            | Meaning |
|-------------------|---------|
| `--arm`           | The arm plays Stockfish's moves. Without it, moves are only printed. |
| `--sim`           | With `--arm`: print the arm's motions instead of moving it. |
| `--color white`   | Your colour. Default White, which is what you want: the arm sits behind Black and plays Black. |
| `--skill 0-20`    | Stockfish strength as a skill level, 20 = strongest. |
| `--elo 1500`      | Stockfish strength as a rating (1320–3190 on Stockfish 16). |
| `--time 1.0`      | Seconds Stockfish thinks per move. |
| `--threads 4`     | CPU cores for Stockfish (a Pi 4 has 4). |
| `--arm-config F`  | Use a different config file. |

Example, an easier game:

```bash
python3 stockfish_player.py --arm --skill 8 --time 0.5
```

### Difficulty

If you don't give `--skill` or `--elo`, the game asks at startup:

```
Choose difficulty: a skill level 0-20, or an Elo rating 1320-3190 [Enter = 20]:
```

Type one number:

- **0–20** is a skill level: 0 is the weakest, 20 full strength.
- **Anything higher** is an Elo rating: Stockfish aims to play at about
  that rating, e.g. `1500`.
- **Just Enter** gives full strength (skill 20).

You can also type `skill 5` or `elo 1500`. The rating range comes from your
Stockfish version and is shown in the prompt. For play weaker than the lowest
rating, use a low skill level instead.

Rough guide:

| Player        | Enter |
|---------------|-------|
| Beginner      | `0`–`3` |
| Casual        | `5`, or a rating around `1400` |
| Club player   | `10`–`15`, or `1600`–`2000` |
| Full strength | `20` (or just Enter) |

`--time` also changes the strength a little: less thinking time means
slightly weaker, faster replies.

### During the game

1. Make your move on the board by hand.
2. Type it and press Enter: `e4`, `Nf3`, `O-O`, `exd5`, `e8=Q`
   (or `e2e4` style).
3. The arm plays Stockfish's reply and goes back home.

Commands you can type instead of a move:

| Command | Does |
|---------|------|
| `board` | Show the position as text. |
| `fen`   | Show the position as a FEN string. |
| `undo`  | Take back the last turn (put the pieces back by hand). |
| `new`   | New game (set the pieces up by hand, then press Enter). |
| `help`  | List commands. |
| `quit`  | Exit; the arm goes home and the servos are released. |

What the arm does for special moves:

- **Capture:** moves the captured piece to the graveyard first.
- **En passant:** removes the right pawn.
- **Castling:** moves the king, then the rook.
- **Promotion:** removes the pawn and asks you to put the new piece on the square.

If the arm hits a problem mid-move while holding a piece, it asks you to hold
the piece before it opens the claw, then tells you which move to finish by hand.

---

## 6. Troubleshooting

| Problem | Fix |
|---------|-----|
| `lgpio not installed` | `sudo apt install python3-lgpio` (see section 2b). |
| `Cannot set up hardware PWM` | Add your user to the `gpio` group (section 2c), or run with `sudo`. |
| Note about software pulses on GPIO 18/19 | Hardware PWM isn't on: see section 2c. |
| Base or forearm servo twitches slightly | Normal for software pulses. If it's bad, check the servo supply can give enough current. |
| `Stockfish not found` | `sudo apt install stockfish` |
| `No module named 'chess'` | Run the scripts from inside the `chess-arm` folder with its `chess/` folder next to them. |
| Servos twitch or the Pi resets | Use a separate servo supply and share its ground with the Pi. |
| `check` reports a square unreachable | The arm can reach every square, so a number is off. **"out of reach":** an arm length or a board position. **"servo would need X°":** that servo's `offset`/`direction`/`min_angle`/`max_angle`. **"elbow would bend to X°":** widen or delete `elbow_bend_limits`. |
| Arm lands beside the square | Re-check `near_edge_distance` / `side_offset` (or switch to measured a1/h1/a8 centres) and the base/shoulder offsets. |
| Piece slips while carried | Raise that piece's `closed_angles` a couple of degrees. |
| Claw servo gets hot | Lower that piece's `closed_angles` a degree or two. |
| Arm moves too fast | Lower `motion.max_speed_deg_s` (default 30 degrees per second per servo). |
| Arm drives itself into the board or its frame | Unplug servo power. The offsets/directions aren't calibrated yet (section 4b). Compare `--sim` angles with what you measured before moving again. |
