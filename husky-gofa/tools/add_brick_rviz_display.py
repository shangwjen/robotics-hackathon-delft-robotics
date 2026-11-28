"""Add the brick view to the RViz config used by Clearpath's MoveIt launcher."""

from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
import yaml


def main():
    config = Path(get_package_share_directory("clearpath_viz")) / "rviz" / "moveit.rviz"
    namespace = sys.argv[1]
    if not config.is_file():
        print(f"Add a MarkerArray display on /{namespace}/brick_view_markers in RViz.")
        return
    content = yaml.safe_load(config.read_text(encoding="utf-8"))
    displays = content["Visualization Manager"]["Displays"]
    if any(display.get("Name") == "Brick layout" for display in displays):
        return
    displays.append({
        "Class": "rviz_default_plugins/MarkerArray",
        "Enabled": True,
        "Name": "Brick layout",
        "Topic": {
            "Value": f"/{namespace}/brick_view_markers",
            "Depth": 5,
            "Durability Policy": "Volatile",
            "History Policy": "Keep Last",
            "Reliability Policy": "Reliable",
        },
        "Namespaces": {},
        "Value": True,
    })
    config.write_text(yaml.safe_dump(content, sort_keys=False), encoding="utf-8")


if __name__ == "__main__":
    main()
