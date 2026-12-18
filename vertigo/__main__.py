"""Command line entry points for local simulation, dashboard, replay and dry run."""
import argparse
import json
from pathlib import Path
from .analysis import summarize
from .config import Config
from .hardware import HardwareCalibration, validate_trajectory
from .plots import save_performance_plots
from .simulator import simulate
from .storage import load_trajectory, save_trajectory


def main():
    parser = argparse.ArgumentParser(description="VertiGo local simulation and servo-only playback")
    sub = parser.add_subparsers(dest="command", required=True)
    sim = sub.add_parser("simulate", help="Precompute a trajectory without hardware")
    sim.add_argument("--start", type=float, default=40)
    sim.add_argument("--target", type=float, default=45)
    sim.add_argument("--settling", type=float, default=1.0)
    sim.add_argument("--duration", type=float, default=5)
    sim.add_argument("--servo-speed", type=float, default=240)
    sim.add_argument("--mode", choices=("ideal", "realistic"), default="realistic")
    sub.add_parser("dashboard", help="Launch the small IMU wall-tracking and manual thrust dashboard")
    sub.add_parser("full-dashboard", help="Launch the simulation and servo playback dashboard")
    sub.add_parser("front-pivot", help="Launch the small front motor, front servo and IMU test panel")
    sub.add_parser("front-esc", help="Launch the front ESC pin 11 only test panel")
    sub.add_parser("esc-test", help="Launch the two-ESC manual pulse test panel")
    sub.add_parser("drive", help="Launch the floor drive test panel (saved drive poses, typed thrusts)")
    sub.add_parser("advanced-dashboard", help="Launch the detailed configuration and plot dashboard")
    replay = sub.add_parser("replay", help="Replay saved trajectory in the dashboard, no hardware needed")
    replay.add_argument("folder")
    dry = sub.add_parser("dry-run", help="Validate a saved trajectory and servo mapping; send no commands")
    dry.add_argument("folder")
    dry.add_argument("--calibration", required=True)
    args = parser.parse_args()
    if args.command == "dashboard":
        from .wall_panel import main as dashboard
        dashboard()
    elif args.command == "full-dashboard":
        from .simple_dashboard import main as dashboard
        dashboard()
    elif args.command == "front-pivot":
        from .front_pivot_panel import main as panel
        panel()
    elif args.command == "front-esc":
        from .front_esc_panel import main as panel
        panel()
    elif args.command == "esc-test":
        from .dual_esc_panel import main as panel
        panel()
    elif args.command == "drive":
        from .drive_panel import main as panel
        panel()
    elif args.command in ("advanced-dashboard", "replay"):
        from .dashboard import main as dashboard
        dashboard(args.folder if args.command == "replay" else None)
    elif args.command == "simulate":
        c = Config(start_angle_deg=args.start, end_angle_deg=args.target,
                   settling_time=args.settling, duration=args.duration,
                   servo_speed_deg_s=args.servo_speed, mode=args.mode).validate()
        trajectory = simulate(c)
        folder = save_trajectory(trajectory)
        save_performance_plots(trajectory, folder)
        print(folder)
        print(json.dumps(summarize(trajectory), indent=2))
    else:
        trajectory = load_trajectory(args.folder)
        cal = HardwareCalibration.load(args.calibration)
        commands = validate_trajectory(trajectory, cal)
        print(f"Valid servo-only dry run: {len(commands)} commands; 0 ESC commands; no hardware contacted")


if __name__ == "__main__":
    main()
