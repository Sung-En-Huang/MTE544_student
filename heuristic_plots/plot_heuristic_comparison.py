"""Export recorded Lab 4 gazebo simulation paths and plot the planned path of the two heuristics on the saved map."""

import argparse
import csv
import math
import sqlite3
import struct
from pathlib import Path


class CdrReader:
    """Read the little-endian CDR layout used by the recorded ROS 2 Path messages."""

    def __init__(self, data):
        if data[:2] != b"\x00\x01":
            raise ValueError("Expected a little-endian CDR message")
        self.data = memoryview(data)[4:]
        self.offset = 0

    def read(self, fmt, alignment):
        self.offset += (-self.offset) % alignment
        fmt = "<" + fmt
        values = struct.unpack_from(fmt, self.data, self.offset)
        self.offset += struct.calcsize(fmt)
        return values

    def header(self):
        self.read("iI", 4)  # Ignore the message stamp; the path is geometric.
        (length,) = self.read("I", 4)
        start = self.offset
        self.offset += length
        return bytes(self.data[start:self.offset - 1]).decode("utf-8")


def decode_path(data):
    reader = CdrReader(data)
    frame = reader.header()
    (count,) = reader.read("I", 4)
    points = []
    for _ in range(count):
        waypoint_frame = reader.header()
        if waypoint_frame and waypoint_frame != frame:
            raise ValueError("The path contains waypoints in different frames")
        x, y, *_ = reader.read("7d", 8)  # XYZ position and orientation quaternion.
        points.append((x, y))
    return frame, tuple(points)


def read_recorded_path(bag):
    databases = sorted(bag.glob("*.db3"))
    if not databases:
        raise ValueError(f"No SQLite .db3 file found in {bag}")

    route = None
    for database in databases:
        uri = database.resolve().as_uri() + "?mode=ro"
        with sqlite3.connect(uri, uri=True) as connection:
            messages = connection.execute(
                "SELECT messages.data FROM messages JOIN topics "
                "ON messages.topic_id = topics.id "
                "WHERE topics.name = '/designedPath' AND topics.type = 'nav_msgs/msg/Path'"
            )
            for (data,) in messages:
                frame, points = decode_path(data)
                if frame != "map":
                    raise ValueError(f"{bag.name} uses frame {frame!r}, but the image is in 'map'")
                if not points:
                    continue
                if route is not None and points != route:
                    raise ValueError(f"{bag.name} contains more than one distinct path. Use a bag with one run.")
                route = points

    if route is None:
        raise ValueError(f"No /designedPath waypoints found in {bag}")
    return route


def save_waypoints(filename, route):
    with filename.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["waypoint_index", "x_m", "y_m"])
        writer.writerows((index, x, y) for index, (x, y) in enumerate(route))


def load_map(map_yaml):
    import yaml
    from PIL import Image

    with map_yaml.open(encoding="utf-8") as file:
        metadata = yaml.safe_load(file)
    origin_x, origin_y, yaw = metadata["origin"]
    if not math.isclose(yaw, 0.0, abs_tol=1e-9):
        raise ValueError("This lab plot expects zero rotation in the map YAML origin")
    resolution = metadata["resolution"]
    with Image.open(map_yaml.parent / metadata["image"]) as source:
        image = source.convert("L")
    extent = (origin_x, origin_x + image.width * resolution,
              origin_y, origin_y + image.height * resolution)
    cmap = "gray_r" if metadata.get("negate", 0) else "gray"
    return image, extent, cmap


def plot_comparison(filename, goal, map_image, manhattan, euclidean):
    import matplotlib.pyplot as plt

    image, extent, cmap = map_image
    fig, ax = plt.subplots(figsize=(7, 5), constrained_layout=True)
    ax.imshow(image, cmap=cmap, vmin=0, vmax=255, origin="upper", extent=extent,
              interpolation="nearest")
    ax.plot(*zip(*manhattan), color="#1557a5", linewidth=3.0, label="Manhattan")
    ax.plot(*zip(*euclidean), color="#e77617", linewidth=1.6, linestyle="--",
            label="Euclidean")
    ax.scatter(*manhattan[0], color="#168454", edgecolor="white", s=60, zorder=4, label="Start")
    ax.scatter(*manhattan[-1], color="#f2c443", edgecolor="black", s=120,
               marker="*", zorder=4, label="Goal cell")
    ax.set(title=f"Goal {goal}: Manhattan and Euclidean planned paths",
           xlabel="Map x (m)", ylabel="Map y (m)", aspect="equal")
    ax.grid(alpha=0.25)
    ax.legend(loc="best")
    fig.savefig(filename, dpi=300)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map-yaml", required=True, type=Path)
    parser.add_argument("--bags", required=True, type=Path)
    parser.add_argument("--goal1-manhattan", default="goal1_manhattan")
    parser.add_argument("--output", type=Path, default=Path("heuristic_plots"))
    args = parser.parse_args()

    goal_bags = [(args.goal1_manhattan, "goal1_euclidean"),
                 ("goal2_manhattan", "goal2_euclidean")]
    comparisons = []
    for manhattan_name, euclidean_name in goal_bags:
        manhattan = read_recorded_path(args.bags / manhattan_name)
        euclidean = read_recorded_path(args.bags / euclidean_name)
        if any(math.dist(manhattan[index], euclidean[index]) > 1e-6 for index in (0, -1)):
            raise ValueError(f"Start or goal cells differ in {manhattan_name} and {euclidean_name}")
        comparisons.append((manhattan, euclidean))

    map_image = load_map(args.map_yaml)
    args.output.mkdir(parents=True, exist_ok=True)
    for goal, (manhattan, euclidean) in enumerate(comparisons, start=1):
        for method, route in (("manhattan", manhattan), ("euclidean", euclidean)):
            save_waypoints(args.output / f"goal{goal}_{method}.csv", route)
            length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
            print(f"Goal {goal} {method}: {len(route)} waypoints, {length:.3f} m")
        plot_comparison(args.output / f"goal{goal}_overlay.png", goal, map_image, manhattan, euclidean)
        print(f"Goal {goal}: {'identical' if manhattan == euclidean else 'different'} waypoint sequences")
    print(f"Saved CSVs and figures in {args.output.resolve()}")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, struct.error, sqlite3.Error, ImportError) as error:
        raise SystemExit(f"Could not export paths: {error}") from error
