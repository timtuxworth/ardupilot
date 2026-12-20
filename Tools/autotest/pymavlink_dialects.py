"""
Keep the Python dialect modules of the in-tree pymavlink up to date.

 AP_FLAKE8_CLEAN
"""
import contextlib
import fcntl
import glob
import io
import os

from pymavlink.generator import mavparse
from pymavlink.generator.mavgen import Opts
from pymavlink.generator.mavgen import mavgen


def generate(pymavlink_dir, subdir, wire_protocol):
    """generate the dialect to a temporary file from the message definitions, then rename it into place
    so an interrupted run cannot leave a truncated module"""
    definitions = os.path.join(pymavlink_dir, "message_definitions", "v1.0", "all.xml")
    dialect = os.path.join(pymavlink_dir, "pymavlink", "dialects", subdir, "all.py")
    partial = dialect + ".tmp.py"
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            ok = mavgen(Opts(partial, wire_protocol, language="Python3"), [definitions])
        if not ok:
            raise RuntimeError("could not generate %s" % dialect)
        os.replace(partial, dialect)
    finally:
        if os.path.exists(partial):
            os.unlink(partial)


def refresh(pymavlink_dir):
    """pymavlink generates its git-ignored Python dialect modules the first time they are
    imported and never again, so one generated before a submodule update has the old
    messages.  Generate them if they are missing or older than the message definitions.
    The lock on the dialects directory stops two autotest processes starting together
    from importing a half written file."""
    xmls = glob.glob(os.path.join(glob.escape(pymavlink_dir), "message_definitions", "v1.0", "*.xml"))
    newest_xml = max(os.path.getmtime(xml) for xml in xmls)
    dialects = os.path.join(pymavlink_dir, "pymavlink", "dialects")
    fd = os.open(dialects, os.O_RDONLY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        for subdir, wire_protocol in (("v10", mavparse.PROTOCOL_1_0), ("v20", mavparse.PROTOCOL_2_0)):
            dialect = os.path.join(dialects, subdir, "all.py")
            if not os.path.exists(dialect) or os.path.getmtime(dialect) < newest_xml:
                generate(pymavlink_dir, subdir, wire_protocol)
    finally:
        os.close(fd)
