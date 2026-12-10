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


class StockfishEngine:
    """Wrapper around a Stockfish process using the UCI protocol."""

    def __init__(self, path: str = None, think_time: float = 1.0,
                 skill_level: int = 20, threads: int = 1, hash_mb: int = 64):
        self.path = path or shutil.which("stockfish") or "/usr/games/stockfish"
        self.limit = chess.engine.Limit(time=think_time)
        self._options = {
            "Skill Level": skill_level,
            "Threads": threads,
            "Hash": hash_mb,
        }
        self._engine = None

    def start(self) -> None:
        try:
            self._engine = chess.engine.SimpleEngine.popen_uci(self.path)
        except FileNotFoundError:
            raise RuntimeError(
                f"Stockfish not found at '{self.path}'. "
                "Install it with: sudo apt install stockfish"
            )
        # Only set options this Stockfish build supports.
        supported = {k: v for k, v in self._options.items()
                     if k in self._engine.options}
        self._engine.configure(supported)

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
        "Commands: board, fen, undo, new, help, quit"
    )

    def __init__(self, game: ChessGame, executor=None):
        self.game = game
        self.executor = executor  # robot_arm.ChessMoveExecutor, or None

    def run(self) -> None:
        print("Stockfish ready.")
        print(self.HELP)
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
    ap.add_argument("--skill", type=int, default=20, choices=range(0, 21),
                    metavar="0-20", help="Stockfish skill level (default 20)")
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

    engine = StockfishEngine(args.path, args.time, args.skill, args.threads)
    color = chess.WHITE if args.color == "white" else chess.BLACK

    try:
        with engine:
            ConsoleInterface(ChessGame(engine, color), executor).run()
    except RuntimeError as err:
        print(err, file=sys.stderr)
        return 1
    finally:
        if arm is not None:
            arm.shutdown()  # return home and release the servos
    return 0


if __name__ == "__main__":
    sys.exit(main())
