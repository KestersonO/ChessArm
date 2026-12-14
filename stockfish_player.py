#!/usr/bin/env python3
"""
Play chess against Stockfish from the command line (Raspberry Pi friendly).

You type a move in standard algebraic notation (e.g. e4, Nf3, O-O, exd5, e8=Q)
or UCI notation (e.g. e2e4, g1f3, e7e8q). The move is sent to Stockfish and
Stockfish's reply is printed in both notations.

Setup on Raspberry Pi OS:
    sudo apt update
    sudo apt install stockfish
    (python-chess is bundled in the chess/ folder next to this file)

Run:
    python3 stockfish_player.py
    python3 stockfish_player.py --time 0.5 --skill 10 --color black
    python3 stockfish_player.py --elo 1500     # play at about 1500 rating
    (with neither --skill nor --elo, you're asked for the difficulty at startup)
    python3 stockfish_player.py --arm          # robot arm makes Stockfish's moves
    python3 stockfish_player.py --arm --sim    # same, but only prints the arm motions

With --arm, you move your own pieces by hand and type the move; the arm then
plays Stockfish's reply on the board. Arm settings are in arm_config.json
(see robot_arm.py for calibration commands).
"""

import argparse
import shutil
import sys

import chess
import chess.engine


class MoveParser:
    """Turns user text into a legal chess.Move for a given board."""

    @staticmethod
    def parse(board: chess.Board, text: str) -> chess.Move:
        text = text.strip()
        # Accept 0-0 / 0-0-0 as castling as well as O-O.
        text = text.replace("0-0-0", "O-O-O").replace("0-0", "O-O")

        try:
            return board.parse_san(text)
        except ValueError:
            pass

        try:
            move = chess.Move.from_uci(text.lower())
        except ValueError:
            raise ValueError(f"'{text}' is not valid chess notation.")

        if move not in board.legal_moves:
            raise ValueError(f"'{text}' is not a legal move in this position.")
        return move


class Difficulty:
    """How strong Stockfish plays: a skill level (0-20) or a target Elo rating.

    Typed as one number: 0-20 is a skill level, anything higher an Elo rating
    (e.g. 1500). "skill 5" or "elo 1500" also work.
    """

    MAX_SKILL = 20

    def __init__(self, skill: int = None, elo: int = None):
        if (skill is None) == (elo is None):
            raise ValueError("Give either a skill level or an Elo rating.")
        self.skill = skill
        self.elo = elo

    @classmethod
    def parse(cls, text: str) -> "Difficulty":
        words = text.strip().lower().split()
        kind = words[0] if words and words[0] in ("skill", "elo") else None
        number = words[-1] if words else ""
        if not number.isdigit() or len(words) > (2 if kind else 1):
            raise ValueError("Enter a whole number: a skill level 0-20, "
                             "or an Elo rating such as 1500.")
        n = int(number)
        if kind == "elo" or (kind is None and n > cls.MAX_SKILL):
            return cls(elo=n)
        return cls(skill=n)

    def __str__(self):
        if self.skill is not None:
            return f"skill level {self.skill} of {self.MAX_SKILL}"
        return f"about {self.elo} Elo"


class StockfishEngine:
    """Wrapper around a Stockfish process using the UCI protocol."""

    def __init__(self, path: str = None, think_time: float = 1.0,
                 difficulty: Difficulty = None, threads: int = 1, hash_mb: int = 64):
        self.path = path or shutil.which("stockfish") or "/usr/games/stockfish"
        self.limit = chess.engine.Limit(time=think_time)
        self.difficulty = difficulty or Difficulty(skill=Difficulty.MAX_SKILL)
        self._options = {"Threads": threads, "Hash": hash_mb}
        self._engine = None

    def start(self) -> None:
        try:
            self._engine = chess.engine.SimpleEngine.popen_uci(self.path)
        except FileNotFoundError:
            raise RuntimeError(
                f"Stockfish not found at '{self.path}'. "
                "Install it with: sudo apt install stockfish"
            )
        try:
            self._configure(self._options)
            self.set_difficulty(self.difficulty)
        except Exception:
            self.stop()  # don't leave Stockfish running if setup fails
            raise

    def _configure(self, options: dict) -> None:
        # Only set options this Stockfish build supports.
        self._engine.configure({k: v for k, v in options.items()
                                if k in self._engine.options})

    def elo_range(self):
        """(lowest, highest) Elo this Stockfish can aim for, or None."""
        opt = self._engine.options.get("UCI_Elo")
        return (opt.min, opt.max) if opt else None

    def set_difficulty(self, difficulty: Difficulty) -> None:
        """Apply a Difficulty. Raises ValueError if it's out of range."""
        if difficulty.skill is not None:
            if not 0 <= difficulty.skill <= Difficulty.MAX_SKILL:
                raise ValueError(f"Skill level must be 0-{Difficulty.MAX_SKILL}.")
            self._configure({"UCI_LimitStrength": False,
                             "Skill Level": difficulty.skill})
        else:
            rng = self.elo_range()
            if rng is None:
                raise ValueError("This Stockfish can't aim for an Elo rating; "
                                 f"use a skill level 0-{Difficulty.MAX_SKILL}.")
            lo, hi = rng
            if not lo <= difficulty.elo <= hi:
                raise ValueError(f"Elo must be {lo}-{hi} for this Stockfish. "
                                 f"For weaker play, use a skill level 0-{Difficulty.MAX_SKILL}.")
            self._configure({"Skill Level": Difficulty.MAX_SKILL,
                             "UCI_LimitStrength": True, "UCI_Elo": difficulty.elo})
        self.difficulty = difficulty

    def best_move(self, board: chess.Board) -> chess.Move:
        if self._engine is None:
            raise RuntimeError("Engine not started.")
        result = self._engine.play(board, self.limit)
        return result.move

    def stop(self) -> None:
        if self._engine is not None:
            self._engine.quit()
            self._engine = None

    # Allow use as a context manager: `with StockfishEngine() as sf:`
    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *exc):
        self.stop()


class ChessGame:
    """Holds the game state and coordinates player moves with engine replies."""

    def __init__(self, engine: StockfishEngine, player_color: chess.Color = chess.WHITE):
        self.engine = engine
        self.player_color = player_color
        self.board = chess.Board()

    def player_move(self, text: str) -> str:
        """Apply the user's move. Returns it in SAN."""
        move = MoveParser.parse(self.board, text)
        san = self.board.san(move)
        self.board.push(move)
        return san

    def engine_move(self) -> tuple:
        """Ask Stockfish for a move. Returns (move, san, board_before_move)."""
        move = self.engine.best_move(self.board)
        san = self.board.san(move)
        before = self.board.copy()
        self.board.push(move)
        return move, san, before

    def undo(self) -> bool:
        """Take back the last full turn (engine move + your move)."""
        if len(self.board.move_stack) < 2:
            return False
        self.board.pop()
        self.board.pop()
        return True

    def reset(self) -> None:
        self.board.reset()

    def is_over(self) -> bool:
        return self.board.is_game_over()

    def result_text(self) -> str:
        outcome = self.board.outcome()
        if outcome is None:
            return ""
        if outcome.winner is None:
            return f"Draw ({outcome.termination.name.replace('_', ' ').lower()})."
        winner = "White" if outcome.winner == chess.WHITE else "Black"
        return f"{winner} wins by {outcome.termination.name.lower()}."


class ConsoleInterface:
    """Text interface for playing a ChessGame."""

    HELP = (
        "Enter a move like e4, Nf3, O-O, exd5, e8=Q (or UCI: e2e4, e7e8q).\n"
        "Commands: board, fen, undo, new, help, quit (and sync, with the arm)"
    )

    def __init__(self, game: ChessGame, executor=None, ask_difficulty: bool = True):
        self.game = game
        self.executor = executor  # robot_arm.ChessMoveExecutor, or None
        self.ask_difficulty = ask_difficulty

    def run(self) -> None:
        print("Stockfish ready.")
        if self.ask_difficulty:
            self._choose_difficulty()
        print(f"Difficulty: {self.game.engine.difficulty}")
        print(self.HELP)
        if self.executor is not None:
            print("Arm: type 'sync' any time the arm has drifted, to line it up again.")
        self._engine_turn_if_needed()

        while True:
            if self.game.is_over():
                print(self.game.board)
                print("Game over:", self.game.result_text())
                if not self._ask_yes_no("Play again? (y/n): "):
                    break
                self._new_game()
                continue

            try:
                text = input("\nYour move: ").strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break

            if not text:
                continue
            if self._handle_command(text.lower()):
                if text.lower() in ("quit", "exit", "q"):
                    break
                continue

            try:
                san = self.game.player_move(text)
            except ValueError as err:
                print(err)
                continue

            print(f"You played: {san}")
            if not self.game.is_over():
                self._engine_turn()

        print("Goodbye.")

    def _choose_difficulty(self) -> None:
        engine = self.game.engine
        rng = engine.elo_range()
        options = f"a skill level 0-{Difficulty.MAX_SKILL}"
        if rng:
            options += f", or an Elo rating {rng[0]}-{rng[1]}"
        while True:
            try:
                text = input(f"Choose difficulty: {options} "
                             f"[Enter = {Difficulty.MAX_SKILL}]: ").strip()
            except (EOFError, KeyboardInterrupt):
                print()
                text = ""
            try:
                engine.set_difficulty(Difficulty.parse(text) if text
                                      else Difficulty(skill=Difficulty.MAX_SKILL))
                return
            except ValueError as err:
                print(err)

    def _engine_turn(self) -> None:
        move, san, before = self.game.engine_move()
        print(f"Stockfish plays: {san}  ({move.uci()})")
        if self.executor is None:
            return
        try:
            self.executor.execute(before, move)
        except Exception as err:
            print(f"Arm error: {err}")
            self.executor.arm.let_go_safely()
            print(f"Please finish Stockfish's move {san} by hand.")

    def _new_game(self) -> None:
        self.game.reset()
        if self.executor is not None:
            self.executor.graveyard.reset()
            input("Set up the pieces for a new game, then press Enter...")
        print("New game.")
        self._engine_turn_if_needed()

    def _engine_turn_if_needed(self) -> None:
        if self.game.board.turn != self.game.player_color and not self.game.is_over():
            self._engine_turn()

    def _handle_command(self, cmd: str) -> bool:
        if cmd in ("quit", "exit", "q"):
            return True
        if cmd == "help":
            print(self.HELP)
        elif cmd == "board":
            print(self.game.board)
        elif cmd == "fen":
            print(self.game.board.fen())
        elif cmd == "undo":
            if self.game.undo():
                print("Took back last turn.")
                if self.executor is not None:
                    print("Put the pieces back by hand to match:")
                    print(self.game.board)
            else:
                print("Nothing to undo.")
        elif cmd == "new":
            self._new_game()
        elif cmd == "sync" and self.executor is not None:
            arm = self.executor.arm
            arm.sync()  # back to the reference pose, then the player corrects it
            arm.home()
            print("Arm lined up again.")
        else:
            return False
        return True

    @staticmethod
    def _ask_yes_no(prompt: str) -> bool:
        try:
            return input(prompt).strip().lower().startswith("y")
        except (EOFError, KeyboardInterrupt):
            return False


def main() -> int:
    ap = argparse.ArgumentParser(description="Play chess against Stockfish.")
    ap.add_argument("--path", help="Path to the stockfish binary")
    ap.add_argument("--time", type=float, default=1.0,
                    help="Seconds Stockfish thinks per move (default 1.0)")
    level = ap.add_mutually_exclusive_group()
    level.add_argument("--skill", type=int, choices=range(0, 21), metavar="0-20",
                       help="Stockfish skill level, 20 = strongest. If neither "
                            "--skill nor --elo is given, you're asked at startup.")
    level.add_argument("--elo", type=int,
                       help="Make Stockfish play at about this rating "
                            "(Stockfish 16 allows 1320-3190)")
    ap.add_argument("--threads", type=int, default=1,
                    help="CPU threads for Stockfish (Pi 4/5 can use up to 4)")
    ap.add_argument("--color", choices=["white", "black"], default="white",
                    help="Your color (default white)")
    ap.add_argument("--arm", action="store_true",
                    help="Have the robot arm play Stockfish's moves")
    ap.add_argument("--sim", action="store_true",
                    help="With --arm: simulate the arm (print motions, no servos)")
    ap.add_argument("--arm-config", help="Path to arm_config.json")
    args = ap.parse_args()

    arm = executor = None
    if args.arm:
        import robot_arm  # only needed with --arm
        try:
            arm, executor = robot_arm.build_arm(
                args.arm_config or robot_arm.DEFAULT_CONFIG, simulate=args.sim)
        except (robot_arm.ArmError, OSError) as err:
            print(f"Could not set up the arm: {err}", file=sys.stderr)
            return 1
        problems = executor.verify()
        if problems:
            print("The arm cannot reach every square:", file=sys.stderr)
            for p in problems[:10]:
                print("  ", p, file=sys.stderr)
            print("Fix arm_config.json (try: python3 robot_arm.py --sim check).",
                  file=sys.stderr)
            arm.driver.release()
            return 1
        arm.home()

    if args.skill is not None:
        difficulty = Difficulty(skill=args.skill)
    elif args.elo is not None:
        difficulty = Difficulty(elo=args.elo)
    else:
        difficulty = None  # ask at startup
    engine = StockfishEngine(args.path, args.time, difficulty, args.threads)
    color = chess.WHITE if args.color == "white" else chess.BLACK

    try:
        with engine:
            ConsoleInterface(ChessGame(engine, color), executor,
                             ask_difficulty=difficulty is None).run()
    except (RuntimeError, ValueError) as err:
        print(err, file=sys.stderr)
        return 1
    finally:
        if arm is not None:
            arm.shutdown()  # return home and release the servos
    return 0


if __name__ == "__main__":
    sys.exit(main())
