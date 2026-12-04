"""Saving a waypoint from Foxglove: parsing the request (pure, tested). The node around it is waypoint_saver.py.

The panel's "SAVE WAYPOINT HERE" button publishes a std_msgs/String on /ob15/waypoint/save:
    "kitchen_spot"            save the robot's current map pose under that name (refused if the name exists)
    "overwrite:kitchen_spot"  replace an existing waypoint of that name
"""

from __future__ import annotations

import re

NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,39}$")
OVERWRITE = "overwrite:"


def parse_request(text: str, existing: set[str]) -> tuple[str, bool, str]:
    """(name, overwrite, error). error == "" means go ahead."""
    s = str(text or "").strip()
    overwrite = s.lower().startswith(OVERWRITE)
    if overwrite:
        s = s[len(OVERWRITE):].strip()
    if not NAME_RE.match(s):
        return s, overwrite, "waypoint name must be 1-40 characters: letters, digits, _ or - (starting with a letter or digit)"
    if s in existing and not overwrite:
        return s, overwrite, f"a waypoint called {s} already exists: send overwrite:{s} to replace it"
    if overwrite and s not in existing:
        return s, overwrite, f"no waypoint called {s} to overwrite: send {s} to create it"
    return s, overwrite, ""
