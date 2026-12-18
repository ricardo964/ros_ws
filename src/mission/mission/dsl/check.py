"""aru_check: validate .aru files from the command line (exit status 1 on errors).

    ros2 run mission aru_check missions/example.aru [--offset 0.03] [--release 0.20]
"""

import argparse
import sys

from mission.dsl.compiler import CompileConfig, compile_source
from mission.dsl.parser import MissionError


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("files", nargs="+")
    parser.add_argument("--release", type=float, default=0.20,
                        help="obstacle_release_distance_m")
    parser.add_argument("--offset", type=float, default=0.0,
                        help="camera_to_ultrasonic_offset_m")
    parser.add_argument("--marker-size", type=float, default=0.193, help="marker_size_m")
    args = parser.parse_args(argv)
    config = CompileConfig(obstacle_release_distance_m=args.release,
                           camera_to_ultrasonic_offset_m=args.offset,
                           marker_size_m=args.marker_size)
    status = 0
    for path in args.files:
        try:
            with open(path, encoding="utf-8") as handle:
                program = compile_source(handle.read(), config)
        except OSError as error:
            print(f"{path}: {error}", file=sys.stderr)
            status = 1
            continue
        except MissionError as error:
            for diagnostic in error.diagnostics:
                print(f"{path}:{diagnostic}", file=sys.stderr)
            status = 1
            continue
        print(f"{path}: OK, {len(program)} instructions")
        for index, instr in enumerate(program):
            print(f"  {index:3d}  line {instr.line:3d}  {instr.text}")
    return status


if __name__ == "__main__":
    sys.exit(main())
