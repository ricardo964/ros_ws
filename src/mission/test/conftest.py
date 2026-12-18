"""Let the tests run from the source tree (python3 -m pytest) as well as under colcon test."""

import importlib.util
import os
import sys

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
for package in ("mission", "navigation", "sensores"):
    if importlib.util.find_spec(package) is None:
        sys.path.insert(0, os.path.join(SRC, package))
