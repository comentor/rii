"""gzlib.py - the few gz-transport calls the live scripts need (run with the box's APT python3: gz.transport13 + gz.msgs10).

Everything talks to OUR Gazebo only: GZ_PARTITION=sim, GZ_IP=127.0.0.1 are set here, as scripts/simenv.sh of the simulation does
(the machine may run other Gazebos). Nothing here calls `gz model -p` (it stalls the server); creating, removing and
moving are services handled in the server's normal update, the poses are read from a topic.
"""
import os
import sys

os.environ["GZ_PARTITION"] = os.environ.get("SIM_PARTITION", "sim")
os.environ["GZ_IP"] = "127.0.0.1"
# the pixi env of ~/robolab-detector has no gz bindings: the apt ones are appended AFTER its own site-packages
for p in ("/usr/lib/python3/dist-packages",):
    if p not in sys.path:
        sys.path.append(p)

from gz.msgs10.boolean_pb2 import Boolean  # noqa: E402
from gz.msgs10.entity_factory_pb2 import EntityFactory  # noqa: E402
from gz.msgs10.entity_pb2 import Entity  # noqa: E402
from gz.msgs10.light_pb2 import Light  # noqa: E402
from gz.msgs10.pose_pb2 import Pose  # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport13 import Node  # noqa: E402

WORLD = os.environ.get("ROBOLAB_WORLD", "bc")
HOME = os.path.join(os.path.expanduser("~"), os.environ.get("ROBOLAB_DETECTOR_DIR", "robolab-detector"))   # a name under $HOME, or a path
LIVE = os.path.join(HOME, "live")
LAYOUT = os.path.join(LIVE, "boats_layout.json")
PREFIX = "live_"                 # every model we add is named live_*; remove only ever touches these


def request(node, service, req, req_type, timeout_ms=5000):
    ok, rep = node.request("/world/%s/%s" % (WORLD, service), req, req_type, Boolean, timeout_ms)
    return bool(ok and rep.data)


def create(node, sdf, name=None, timeout_ms=15000):
    r = EntityFactory()
    r.sdf = sdf
    if name:
        r.name = name
    r.allow_renaming = False
    return request(node, "create", r, EntityFactory, timeout_ms)


def remove(node, name, timeout_ms=15000):
    r = Entity()
    r.name = name
    r.type = Entity.MODEL
    return request(node, "remove", r, Entity, timeout_ms)


def sun_config(node, direction=None, diffuse=None, specular=None, intensity=None, name="sun", timeout_ms=5000):
    l = Light()
    l.name = name
    if direction is not None:
        l.direction.x, l.direction.y, l.direction.z = direction
    if diffuse is not None:
        l.diffuse.r, l.diffuse.g, l.diffuse.b, l.diffuse.a = diffuse[0], diffuse[1], diffuse[2], 1.0
    if specular is not None:
        l.specular.r, l.specular.g, l.specular.b, l.specular.a = specular[0], specular[1], specular[2], 1.0
    if intensity is not None:
        l.intensity = intensity
    return request(node, "light_config", l, Light, timeout_ms)


def pose_msg(name, x, y, z, yaw):
    import math
    p = Pose()
    p.name = name
    p.position.x, p.position.y, p.position.z = x, y, z
    p.orientation.w, p.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
    return p


def set_poses(node, poses, timeout_ms=2000):
    v = Pose_V()
    for p in poses:
        v.pose.add().CopyFrom(p)
    return request(node, "set_pose_vector", v, Pose_V, timeout_ms)
