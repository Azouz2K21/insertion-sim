"""Runs pytest on the test files Bazel passes as arguments."""

import os
import sys

import pytest

# Subprocesses started by the tests see the same packages.
os.environ["PYTHONPATH"] = os.pathsep.join(sys.path)
sys.exit(pytest.main(["-q", "-p", "no:cacheprovider", *sys.argv[1:]]))
