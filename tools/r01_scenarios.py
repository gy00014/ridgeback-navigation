"""Write repeatability and prescribed-path trial inputs for the garage center aisle."""

import argparse
import json
import math
from pathlib import Path


def curve(f):
    return [list(f(i/40)) for i in range(41)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--suite", choices=("repeat", "curves", "obstacle"), default="repeat")
    args = parser.parse_args()
    cases = {}
    if args.suite == "repeat":
        starts = [
            [0., -4., 0.], [0., -4., 0.], [0., -4., 0.], [0., -4., 0.], [0., -4., 0.],
            [0., -4.3, .20], [.15, -3.7, -.20], [.05, -4.3, -.20],
            [.20, -3.7, .20], [0., -4., .30],
        ]
        for index, start in enumerate(starts, 1):
            cases[f"start_{index:02d}"] = ["goal", start, []]
            cases[f"repeat_{index:02d}"] = ["goal", [.65, -4., 0.], []]
    elif args.suite == "curves":
        paths = {
            "straight": curve(lambda t: (.8*t, -4., 0.)),
            "arc90": curve(lambda t: (math.sin(t*math.pi/2), -4.+1-math.cos(t*math.pi/2),
                                      t*math.pi/2)),
            "s_curve": curve(lambda t: (1.8*t, -4.+.22*math.sin(math.tau*t)**3,
                                       math.atan2(.22*3*math.tau*math.sin(math.tau*t)**2 *
                                                  math.cos(math.tau*t), 1.8))),
            "diagonal": curve(lambda t: (.7*t, -4.+.7*t, 0.)),
            "left": curve(lambda t: (0., -4.+.6*t, 0.)),
            "right": curve(lambda t: (0., -4.-.6*t, 0.)),
        }
        paths["curve_then_line"] = paths["arc90"] + [[1., -3.+i*.025, math.pi/2]
                                                             for i in range(1, 21)]
        for name, points in paths.items():
            cases["start_"+name] = ["goal", [0., -4., 0.], []]
            cases[name] = ["path", points[-1], points]
        cases["spin"] = ["goal", [1., -2.5, 0.], []]
    else:
        cases["occupied_goal"] = ["goal", [2.1, -4., 0.], []]
        cases["detour"] = ["goal", [3.4, -4., 0.], []]
    args.output.write_text(json.dumps(cases, indent=2) + "\n")


if __name__ == "__main__":
    main()
