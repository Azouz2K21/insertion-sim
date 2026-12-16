"""Runs pytest on the test files Bazel passes as arguments."""

import os
import sys

import pytest

# Subprocesses started by the tests see the same packages.
os.environ["PYTHONPATH"] = os.pathsep.join(sys.path)
code = pytest.main(["-q", "-p", "no:cacheprovider", *sys.argv[1:]])
# Exit 5 means nothing ran: a file skipped whole because the optional 3D packages are not installed.
sys.exit(0 if code == pytest.ExitCode.NO_TESTS_COLLECTED else code)
