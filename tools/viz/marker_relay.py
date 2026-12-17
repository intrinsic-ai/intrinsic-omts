# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Makes the workcell markers loadable by RViz on ROS 2 Jazzy.

The Flowstate ROS bridge publishes markers whose meshes use the
`service://` resource scheme (ROS 2 Lyrical). This node fetches each mesh once
through the GetResource service, stores it as a .glb file, and republishes the
markers on /workcell_markers_local with file:// mesh resources.
"""
import os, re, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from visualization_msgs.msg import MarkerArray
from resource_retriever_interfaces.srv import GetResource

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from glb_fixups import fix_glb  # noqa: E402

MESH_DIR = os.environ.get("OMTS_VIZ_MESH_DIR", "/tmp/omts_viz/meshes")
URI = re.compile(r"^service://(/[^:]+):(.*)$")


class Relay(Node):
  def __init__(self):
    super().__init__("workcell_marker_relay")
    os.makedirs(MESH_DIR, exist_ok=True)
    qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
    self.pub = self.create_publisher(MarkerArray, "/workcell_markers_local", qos)
    self.sub = self.create_subscription(MarkerArray, "/workcell_markers", self.on_markers, qos)
    self.clients_by_service = {}
    self.pending = {}  # uri -> future
    self.pending_since = {}
    self.files = {}    # uri -> file:// uri
    self.markers = {}
    self.dirty = False
    self.resolved_at_publish = -1
    self.last_logged = None
    self.create_timer(0.5, self.flush)

  def fetch(self, uri):
    m = URI.match(uri)
    if not m:
      return
    service, path = m.group(1), m.group(2)
    name = re.sub(r"[^A-Za-z0-9_.-]", "_", path.strip("/"))[-80:]
    if not name.endswith(".glb"):
      name += ".glb"
    target = os.path.join(MESH_DIR, name)
    if os.path.exists(target) and os.path.getsize(target) > 0:
      self.files[uri] = "file://" + target
      return
    # A request sent while the bridge restarts is never answered; retry.
    if uri in self.pending and time.monotonic() - self.pending_since.get(uri, 0.0) < 15.0:
      return
    client = self.clients_by_service.get(service)
    if client is None:
      client = self.clients_by_service[service] = self.create_client(GetResource, service)
    if not client.service_is_ready():
      return
    future = client.call_async(GetResource.Request(path=path))
    self.pending[uri] = future
    self.pending_since[uri] = time.monotonic()

    def done(fut, uri=uri, target=target):
      self.pending.pop(uri, None)
      res = fut.result()
      if res is None or res.status_code != GetResource.Response.OK or not len(res.body):
        self.get_logger().warning(f"fetch failed for {uri}: {getattr(res, 'status_code', None)} {getattr(res, 'error_reason', '')}")
        return
      with open(target, "wb") as f:
        f.write(fix_glb(bytes(res.body)))
      self.files[uri] = "file://" + target
      self.get_logger().info(f"mesh {os.path.basename(target)} {len(res.body)} bytes")

    future.add_done_callback(done)

  def on_markers(self, msg):
    # Updates may carry only some markers; keep the full set by (ns, id).
    for marker in msg.markers:
      key = (marker.ns, marker.id)
      if marker.action == 3:      # DELETEALL
        self.markers.clear()
      elif marker.action == 2:    # DELETE
        self.markers.pop(key, None)
      else:
        # Follow TF continuously: the links move between marker updates.
        marker.frame_locked = True
        if marker.type == 10 and os.environ.get("GLTF_Y_UP_FIX", "1") == "1":
          # The bridge pre-compensates for RViz versions that turn glTF's
          # Y-up meshes to Z-up on load. Jazzy's RViz does not, so apply that
          # rotation (+90 deg about X, in the mesh frame) here.
          o = marker.pose.orientation
          h = 0.7071067811865476
          x, y, z, w = o.x, o.y, o.z, o.w
          o.x, o.y, o.z, o.w = (w * h + x * h, y * h + z * h, z * h - y * h, w * h - x * h)
        marker.header.stamp.sec = 0
        marker.header.stamp.nanosec = 0
        self.markers[key] = marker
    self.dirty = True
    self.flush()

  def flush(self):
    resolved = len(self.files)
    if not self.dirty and resolved == self.resolved_at_publish:
      return
    out = MarkerArray()
    for marker in self.markers.values():
      uri = marker.mesh_resource
      if uri.startswith("service://"):
        if uri not in self.files:
          self.fetch(uri)
        if uri not in self.files:
          continue
        marker.mesh_resource = self.files[uri]
      out.markers.append(marker)
    self.pub.publish(out)
    # Stay dirty while meshes are missing so the timer keeps retrying.
    self.dirty = len(out.markers) < len(self.markers)
    self.resolved_at_publish = len(self.files)
    if (len(out.markers), len(self.markers)) != self.last_logged:
      self.last_logged = (len(out.markers), len(self.markers))
      self.get_logger().info(f"published {len(out.markers)} of {len(self.markers)} markers")


def main():
  rclpy.init()
  node = Relay()
  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass


if __name__ == "__main__":
  main()
