"""Start and reap only ROS processes owned by this run. Do not reuse a live master."""
import contextlib
import os
from pathlib import Path
import secrets
import signal
import socket
import subprocess
import time
import xmlrpc.client

ROOT = Path(__file__).resolve().parents[1]
WS = Path(os.environ.get("UGP_WS", Path.home()/"ego_ws")).resolve()
BIN = WS/"devel/lib/ego_planner"


@contextlib.contextmanager
def process(args, log, env=None):
    with Path(log).open("w") as f:
        p = subprocess.Popen([str(x) for x in args], stdout=f, stderr=subprocess.STDOUT,
                             start_new_session=True, env=env)
        try:
            yield p
        finally:
            if p.poll() is None:
                for sig, delay in [(signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)]:
                    try:
                        os.killpg(p.pid, sig)
                        p.wait(timeout=delay)
                    except ProcessLookupError:
                        break
                    except subprocess.TimeoutExpired:
                        continue
                    break


@contextlib.contextmanager
def master(logdir):
    logdir = Path(logdir)
    logdir.mkdir(parents=True, exist_ok=True)
    # roslaunch allocates an ephemeral XML-RPC port before starting rosmaster.
    # Do not let it reclaim the port selected here for the master.
    first_ephemeral = int(Path("/proc/sys/net/ipv4/ip_local_port_range").read_text().split()[0])
    candidates = range(10240, first_ephemeral)
    if len(candidates) < 100:
        candidates = range(2048, 32768)
    with socket.socket() as s:
        for port in secrets.SystemRandom().sample(candidates, 100):
            try:
                s.bind(("127.0.0.1", port))
                break
            except OSError:
                continue
        else:
            raise RuntimeError("No free ROS master port found")
    uri = f"http://127.0.0.1:{port}"
    old = dict(os.environ)
    try:
        os.environ.update(ROS_MASTER_URI=uri, ROS_IP="127.0.0.1",
                          ROS_HOME=str(logdir/"ros-home"), ROS_LOG_DIR=str(logdir/"roslog"),
                          ROSCONSOLE_FORMAT="[${severity}] ${message}")
        (logdir/"ros-home").mkdir(exist_ok=True)
        os.environ.pop("ROS_HOSTNAME", None)
        with process(["roscore", "-p", port], logdir/"roscore.log") as p:
            until = time.monotonic()+25
            while time.monotonic() < until and p.poll() is None:
                try:
                    ready = xmlrpc.client.ServerProxy(uri).getPid("/ugp")[0] == 1
                except (OSError, xmlrpc.client.Error):
                    ready = False
                if ready:
                    yield uri
                    return
                time.sleep(0.1)
            raise RuntimeError(f"ROS master failed to start. Inspect {logdir}/roscore.log")
    finally:
        os.environ.clear()
        os.environ.update(old)
