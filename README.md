# Chess Robot Arm (Stockfish on a Raspberry Pi 4)

You play chess against Stockfish. You move your own pieces by hand and type
your move; Stockfish picks its reply and the robot arm plays it on the board.

The arm has four servos of two kinds:

- **Base: a 9 g positional micro servo.** It turns to the angle it's told, so
  the program simply points it, and always knows where it is.
- **Shoulder, forearm and claw: FS90R continuous-rotation servos.** These turn
  at a speed rather than to an angle, and nothing reports where they are, so
  the program **positions them by timing**: it knows how fast each joint
  turns (you measure that once) and runs each servo for just long enough.
  That makes them approximate: expect them to be off by a few degrees now and
  then, and to drift over a game. You line the arm up in a known pose when
  you start, and can line it up again mid-game with `sync`.

Each servo's kind is set by `"type"` in `arm_config.json`: `"positional"` or
`"continuous"`.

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

The servos are driven with no daemon: the base and shoulder use the Pi's two
**hardware PWM** channels (steady pulses), and the forearm and claw use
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
- If hardware PWM isn't on, everything still works, but the base and shoulder
  use software pulses too, and the base will jitter. The game prints a note
  when that happens.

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
| Base (rotation)    | 19         | 35           |
| Shoulder (mid arm) | 18         | 12           |
| Forearm (elbow)    | 27         | 13           |
| Claw               | 17         | 11           |

- Servo **signal** wires go to the GPIO pins above. GPIO 18 and 19 are the
  hardware PWM pins, giving the steadiest pulses. The base gets one because
  it's a positional servo: it follows the pulse width exactly, so the small
  timing wobble of software pulses makes it jitter back and forth. The
  shoulder gets the other because it holds the arm up. The FS90Rs on the
  forearm and claw don't mind software pulses. Any other free pin works for
  the forearm and claw; change `"pin"` in `arm_config.json` if you use
  different ones.
- Both kinds of servo have three wires: signal (yellow/orange), power (red),
  ground (brown/black).
- Servo **power** (red/black) goes to a **separate 5–6 V supply** that can give
  a few amps, **not** the Pi's 5 V pin. The servos will brown out or reset
  the Pi otherwise.
- **Connect the servo supply's ground to a Pi ground pin** (e.g. physical pin 6).
  Without a shared ground the servos won't respond properly.
- Keep the supply voltage the same every time you play: the servos' speed
  changes with voltage, and the arm's positioning depends on that speed.
- Have the servo power switch (or plug) within reach while testing.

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

### 4b. How the arm knows where it is

The base is positional, so its angle is always known: the program turns it
to the reference pose by itself. The other joints' angles are estimates. They
start from the **reference pose**, which you line the arm up in by eye:

| Joint    | Reference pose                                              |
|----------|-------------------------------------------------------------|
| base     | pointing straight across the board toward White (between the d and e files); turns there by itself |
| shoulder | upper arm (mid arm) **straight up**                         |
| forearm  | **level** with the board                                    |
| claw     | open                                                        |

The first time the arm needs to move after starting, the program asks you to
line up the shoulder, forearm and claw. You do that by **jogging**: typing
short nudges.

| Type      | Does |
|-----------|------|
| `b+` `b-` | Base: + turns left (seen from behind the arm), − right. Not needed when lining up: if the base doesn't point at White, fix its offset (4c step 1) |
| `s+` `s-` | Shoulder: + leans the upper arm back, − forward |
| `e+` `e-` | Forearm: + tips it up, − down |
| `c+` `c-` | Claw: + closes, − opens |
| `s+0.5`   | Add a number for a longer nudge, in seconds (default 0.1; the base turns 6° per 0.1 s) |
| Enter     | Done: the arm is in the reference pose |

To practise jogging without starting anything else:

```bash
python3 robot_arm.py jog
```

Don't turn the joints by hand: the gears can be damaged. (A positional
servo also fights back while it's powered.)

### 4c. Calibrate the servos (`"servos"`)

Do these in order. Each one asks before saving its result to
`arm_config.json`.

**1. Base: point it at White.** A positional servo's angle range is 0–180°.
Mount the base servo's horn so the arm points straight across the board
toward White with the servo near the middle of its range (90°). Then find the
exact angle:

```bash
python3 robot_arm.py servo base
```

It starts at the saved `offset` (90). Type another angle (e.g. `95`), or `+2`
/ `-2` to adjust, until the arm points straight across the board toward
White (between the d and e files), then press Enter. It then turns the base
20° and asks whether it went left (seen from behind the arm), which sets the
`direction`. Both are saved as `offset` and `direction`.

- `max_speed_deg_s` (default 60) sets how fast the base turns. The program
  moves it in small steps so it doesn't snap from square to square.
- If it can't reach its full range or buzzes at the ends, narrow
  `min_pulse_us` / `max_pulse_us` (servo angles 0° and 180°; 500 / 2500 by
  default, many 9 g servos want about 500 / 2400).

**2. Stop points: stop each continuous servo creeping.** An FS90R stands
still at a pulse of about 1500 µs, but every servo's exact point is slightly
different. If it's off, the joint slowly creeps. For each one:

```bash
python3 robot_arm.py trim shoulder
```

Type `+` or `-` (2 µs steps, or `++` / `--` for 10 µs) until the servo stops
completely, then press Enter. Repeat with `elbow` and `claw`.
This fixes a servo that "keeps spinning forever" when it should be still.

**3. Directions and speeds.** For the shoulder and the forearm (`elbow`):

```bash
python3 robot_arm.py speed shoulder
```

It first nudges the joint and asks whether it went the + way (see the table
in 4b); if not, it reverses that servo's `direction`. Then it runs the joint
for 0.5 s each way, and after each run you enter how many degrees it moved.
A printed protractor, or pencil marks on the arm and frame, help. Repeat for
`elbow`.

- Start each with the arm somewhere the joint can move freely both ways.
- For a more accurate result, run it for longer, e.g. `speed shoulder 1.5`,
  as long as the joint has room.
- The shoulder and forearm are slower lifting than lowering (the arm's
  weight), which is why each way is measured separately.
- `drive_us` sets how fast the joints move (how far from the stop pulse it
  drives them; default 80). Smaller is slower and usually more consistent. If
  you change it, run `speed` again.

**4. Limits.** `min_angle` / `max_angle` are the joint angles (as in the
`--sim` output) the program will never drive a joint past. Narrow them if a
joint can hit something within its range.

### 4d. Claw (constant grip)

The claw closes by running for a set time, then keeps a gentle squeeze for as
long as it holds the piece.

| Setting            | Meaning |
|--------------------|---------|
| `open_s`           | Seconds to run the claw open, from closed on a piece. |
| `close_s`          | Seconds to run it closed, from open, so the jaws reach the piece and press on it. |
| `close_s_by_piece` | Optional different `close_s` per piece, e.g. `{"pawn": 0.55, "king": 0.4}`. |
| `squeeze_us`       | How hard it keeps squeezing while holding (pulse past `stop_us`). Default 25. |

To test, put a piece between the jaws and run:

```bash
python3 robot_arm.py claw close king
```

It closes and keeps squeezing until you press Enter (it then asks you to hold
the piece before it opens). If the jaws don't reach the piece, raise `close_s`
(or that piece's entry); if the servo strains for a long time first, lower it.
If the piece slips while carried, raise `squeeze_us` a little; if the claw
servo gets warm, lower it.

### 4e. Board position (`"board"` and `"heights"`)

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

### 4f. Captured pieces (`"graveyard"`) and `"home"`

- `graveyard.first`: `[x, y]` of the first spot beside the board for captured
  pieces. Further spots go `col_step` apart, `columns` per row, rows
  `row_step` apart, up to `slots` spots in total.
- `home`: `[x, y, z]` where the arm rests between moves, out of your way.

### 4g. Check and test

**Run `servo base`, `trim` and `speed` (4c) before moving the whole arm.** With the
placeholder speeds, the arm will go to the wrong places.

Check that everything is reachable (nothing moves):

```bash
python3 robot_arm.py --sim check
```

Preview a move: each line shows the joint angles it will go to:

```bash
python3 robot_arm.py --sim hover e4
```

Then on the real arm, one step at a time. Each asks you to line the arm up
in the reference pose first:

```bash
python3 robot_arm.py home
```
```bash
python3 robot_arm.py hover e4
```
```bash
python3 robot_arm.py touch e8 king
```
```bash
python3 robot_arm.py move e7 e5
```

`hover` should sit right above the centre of e4; `touch` should put the claw
at the king's grab height on e8. If it lands off:

- **Always too far left or right**: the base's `offset` is off. Run
  `servo base` again.
- **Always too far or too near, too high or too low**: the shoulder's or
  forearm's speed is off. Run `speed` again for it, over a longer time.
- **Different each time**: check the servo power supply is steady, and try a
  smaller `drive_us` (then redo `speed`).
- **Off by the same distance everywhere**: re-check the board position
  (`near_edge_distance`, `side_offset`).

If anything goes wrong, press **Ctrl+C**: every servo stops, and the program
asks you to line the arm up again next time.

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
| `sync`  | Line the arm up again if it has drifted: it goes to where it thinks the reference pose is, you correct it by jogging, and press Enter. |
| `help`  | List commands. |
| `quit`  | Exit; the arm goes home and the servos are released. |

What the arm does for special moves:

- **Capture:** moves the captured piece to the graveyard first.
- **En passant:** removes the right pawn.
- **Castling:** moves the king, then the rook.
- **Promotion:** removes the pawn and asks you to put the new piece on the square.

If the arm hits a problem mid-move while holding a piece, it asks you to hold
the piece before it opens the claw, then tells you which move to finish by hand.

The arm's positioning drifts a little with every move. If it starts landing
off-centre, type `sync`. Doing it every few moves keeps it accurate.

---

## 6. Troubleshooting

| Problem | Fix |
|---------|-----|
| `lgpio not installed` | `sudo apt install python3-lgpio` (see section 2b). |
| `Cannot set up hardware PWM` | Add your user to the `gpio` group (section 2c), or run with `sudo`. |
| Note about software pulses on GPIO 18/19 | Hardware PWM isn't on: see section 2c. |
| Base jitters back and forth | Its signal wire must be on GPIO 19 (physical pin 35) with hardware PWM on (section 2c). If it still jitters, check the servo supply can give enough current and its ground is joined to the Pi's. |
| Forearm or claw servo twitches slightly | Normal for software pulses. If it's bad, check the servo supply can give enough current. |
| Base points beside the board's centre line | Run `python3 robot_arm.py servo base` to set its `offset`. |
| `servo angle ... outside 0-180` from `check` | The base's `offset` leaves too little room one way: re-mount the servo horn nearer the middle, then run `servo base` again. |
| `trim` / `speed` says the base is positional | That's right: the base doesn't need them. Use `servo base`. |
| `Stockfish not found` | `sudo apt install stockfish` |
| `No module named 'chess'` | Run the scripts from inside the `chess-arm` folder with its `chess/` folder next to them. |
| Servos twitch or the Pi resets | Use a separate servo supply and share its ground with the Pi. |
| `check` reports a square unreachable | The arm can reach every square, so a number is off. **"out of reach":** an arm length or a board position. **"X would need Y°":** that joint's `min_angle`/`max_angle`. **"elbow would bend to X°":** widen or delete `elbow_bend_limits`. |
| A servo keeps turning when it should be still | Its `stop_us` is off: run `trim` for it (4c). |
| A joint moves the wrong way | Base: run `servo base`. Shoulder or forearm: run `speed` for it. Both check and fix the direction. |
| Arm lands beside the square | See the list at the end of 4g. Type `sync` during a game to line it up again. |
| Piece slips while carried | Raise `squeeze_us`, or that piece's `close_s_by_piece`. |
| Claw servo gets hot | Lower `squeeze_us`. |
| Arm moves too fast | Base: lower `max_speed_deg_s`. Others: lower `drive_us` for that servo, then run `speed` again. |
| Arm drives itself into the board or its frame | Press Ctrl+C or switch the servo power off. Run `servo base`, then `trim` and `speed` for the other joints, before moving it again. |
