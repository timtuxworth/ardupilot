"""
Keep the Python dialect modules of the in-tree pymavlink up to date.

 AP_FLAKE8_CLEAN
"""
import contextlib
import fcntl
import glob
import importlib.util
import io
import os
import tempfile

from pymavlink.generator import mavparse
from pymavlink.generator.mavgen import Opts
from pymavlink.generator.mavgen import mavgen

GENERATOR_SOURCES = ("mavgen.py", "mavgen_python.py", "mavparse.py", "mavtemplate.py")


def generate(pymavlink_dir, subdir, name, wire_protocol):
    """generate the dialect in a temporary directory from the message definitions, then rename it
    into place so an interrupted run cannot leave a truncated module.  The file keeps the dialect's
    own name so the module's DIALECT matches pymavlink's output."""
    definitions = os.path.join(pymavlink_dir, "message_definitions", "v1.0", name + ".xml")
    dialects = os.path.join(pymavlink_dir, "pymavlink", "dialects")
    dialect = os.path.join(dialects, subdir, name + ".py")
    with tempfile.TemporaryDirectory(dir=dialects) as tmpdir:
        partial = os.path.join(tmpdir, name + ".py")
        with contextlib.redirect_stdout(io.StringIO()):
            ok = mavgen(Opts(partial, wire_protocol, language="Python3"), [definitions])
        if not ok:
            raise RuntimeError("could not generate %s" % dialect)
        os.replace(partial, dialect)
    # a regeneration in the same second as the previous module, with the same size, would
    # otherwise still match the cached bytecode
    pycs = glob.glob(os.path.join(glob.escape(dialects), subdir, "__pycache__", name + ".*.pyc"))
    # PYTHONPYCACHEPREFIX keeps the bytecode away from the adjacent __pycache__
    pycs.append(importlib.util.cache_from_source(dialect))
    for pyc in pycs:
        if os.path.exists(pyc):
            os.unlink(pyc)


def refresh(pymavlink_dir):
    """pymavlink generates its git-ignored Python dialect modules the first time they are
    imported and never again, so one generated before a submodule update has the old
    messages.  Generate the "all" dialect, and the one named by MAVLINK_DIALECT, if it is
    missing or older than the message definitions or the generator.
    The lock on the dialects directory stops two autotest processes starting together
    from importing a half written file."""
    definitions = os.path.join(pymavlink_dir, "message_definitions", "v1.0")
    sources = glob.glob(os.path.join(glob.escape(definitions), "*.xml"))
    sources += [os.path.join(pymavlink_dir, "pymavlink", "generator", name) for name in GENERATOR_SOURCES]
    newest = max(os.path.getmtime(source) for source in sources)
    names = {"all", os.environ.get("MAVLINK_DIALECT", "all")}
    dialects = os.path.join(pymavlink_dir, "pymavlink", "dialects")
    fd = os.open(dialects, os.O_RDONLY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        for name in sorted(names):
            if not os.path.exists(os.path.join(definitions, name + ".xml")):
                continue
            for subdir, wire_protocol in (("v10", mavparse.PROTOCOL_1_0), ("v20", mavparse.PROTOCOL_2_0)):
                dialect = os.path.join(dialects, subdir, name + ".py")
                if not os.path.exists(dialect) or os.path.getmtime(dialect) < newest:
                    generate(pymavlink_dir, subdir, name, wire_protocol)
    finally:
        os.close(fd)
