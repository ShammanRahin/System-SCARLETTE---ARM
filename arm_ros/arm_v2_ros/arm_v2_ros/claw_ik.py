"""Drag the claw in RViz -> inverse kinematics -> simulated arm moves -> (live follow) real arm moves.

Right-click the marker for: Follow real arm (on/off), Freeze, Gripper open/half/close, Home pose, Marker to arm.
Commands are rate-limited to max_speed from arm_limits.yaml, and joints are clamped to min/max.
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import json, threading, re, os
from urllib.parse import urlparse, parse_qs
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped, Point
from std_msgs.msg import ColorRGBA
from std_msgs.msg import Float32MultiArray
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker
from interactive_markers import InteractiveMarkerServer, MenuHandler
from .kin import Arm, rx, ry, rz


def quat_to_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mat_to_quat(m):
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > 0:
        s = math.sqrt(t + 1) * 2
        return (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s
    i = int(np.argmax([m[0, 0], m[1, 1], m[2, 2]]))
    if i == 0:
        s = math.sqrt(1 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        return 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s
    if i == 1:
        s = math.sqrt(1 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        return (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s
    s = math.sqrt(1 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
    return (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s, (m[1, 0] - m[0, 1]) / s


CAL_HTML = '<!doctype html><html><head><meta name=viewport content=\'width=device-width,initial-scale=1\'><title>Arm calibration</title>\n<style>body{font-family:sans-serif;background:#111;color:#eee;margin:0;padding:14px}\ntable{border-collapse:collapse;width:100%}td,th{border-bottom:1px solid #333;padding:6px 4px;text-align:center}\nbutton{font-size:18px;margin:2px;padding:10px 12px;border:0;border-radius:8px;background:#37c;color:#fff}\nbutton.m{background:#555}label{margin:0 6px;font-size:18px}\n#res{font-size:22px;margin:14px 0;padding:10px;background:#222;border-radius:8px}a{color:#8cf}</style></head><body>\n<h2>Arm calibration <a href=\'/\' style=\'font-size:16px\'>(buttons page)</a></h2>\n<p>For each joint press <b>+</b> or <b>-</b> and watch the <b>blue sim arm in RViz</b> and the <b>real arm</b>.\nSame motion = tick <b>same</b>. Opposite = tick <b>opposite</b>. Wait until the motion stops before judging (the shoulder is slow).\nUse min / max to check the ends are safe. Nothing here goes to the home pose; set that by hand first.</p>\n<table id=t><tr><th>joint</th><th>jog (deg)</th><th>go to</th><th>real vs sim</th><th>cmd / real</th></tr></table>\n<div id=res>Tick a result for each joint, then press the button.</div>\n<button onclick="show()">Which are opposite?</button>\n<script>\nvar names=[\'J1 base\',\'J2 shoulder\',\'J3 elbow\',\'J4 forearm roll\',\'J5 wrist pitch\',\'J6 wrist roll\'];\nvar ans={};\nfunction go(u){fetch(u).catch(function(){});}\nvar tb=document.getElementById(\'t\');\nnames.forEach(function(nm,i){\n  var j=i+1;var tr=document.createElement(\'tr\');\n  function cell(){var td=document.createElement(\'td\');tr.appendChild(td);return td;}\n  function btn(td,label,cls,fn){var b=document.createElement(\'button\');b.textContent=label;if(cls){b.className=cls;}b.onclick=fn;td.appendChild(b);}\n  var c0=cell();c0.innerHTML=\'<b>\'+nm+\'</b>\';\n  var c1=cell();\n  [-15,-5,5,15].forEach(function(d){btn(c1,(d>0?\'+\':\'\')+d,\'\',function(){go(\'/jog?j=\'+j+\'&d=\'+d);});});\n  var c2=cell();\n  btn(c2,\'min\',\'m\',function(){go(\'/goto?j=\'+j+\'&p=min\');});\n  btn(c2,\'max\',\'m\',function(){go(\'/goto?j=\'+j+\'&p=max\');});\n  var c3=cell();\n  [\'same\',\'opposite\'].forEach(function(v){\n    var l=document.createElement(\'label\');var r=document.createElement(\'input\');\n    r.type=\'radio\';r.name=\'r\'+j;r.onclick=function(){ans[j]=v;};\n    l.appendChild(r);l.appendChild(document.createTextNode(\' \'+v));c3.appendChild(l);});\n  var c4=cell();c4.id=\'v\'+j;c4.textContent=\'--\';\n  tb.appendChild(tr);\n});\nfunction show(){\n  var o=[],s=[],u=[];\n  for(var j=1;j<=6;j++){if(ans[j]==\'opposite\'){o.push(\'J\'+j);}else if(ans[j]==\'same\'){s.push(\'J\'+j);}else{u.push(\'J\'+j);}}\n  document.getElementById(\'res\').textContent=\'Opposite: \'+(o.join(\', \')||\'none\')+\'   Same: \'+(s.join(\', \')||\'none\')+(u.length?\'   Not tested: \'+u.join(\', \'):\'\');\n}\nfunction upd(){\n  fetch(\'/state\').then(function(r){return r.json();}).then(function(d){\n    for(var j=1;j<=6;j++){document.getElementById(\'v\'+j).textContent=d.cmd[j-1].toFixed(1)+\' / \'+(d.real?d.real[j-1].toFixed(1):\'--\');}\n  }).catch(function(){});\n}\nsetInterval(upd,500);upd();\n</script></body></html>'

def yaml_set(path, joint, key, val):
    """Change one 'min:' / 'max:' number of one joint in arm_limits.yaml without touching comments."""
    lines = open(path).read().split("\n")
    inj = False
    for i, ln in enumerate(lines):
        m = re.match(r"^  (\w+):\s*$", ln)
        if m:
            inj = (m.group(1) == joint)
        elif inj and re.match(r"^    " + key + r":", ln):
            lines[i] = "    %s: %.1f" % (key, val)
            open(path, "w").write("\n".join(lines))
            return True
    return False


SETUP_HTML = r'''<!doctype html><html><head><meta name=viewport content="width=device-width,initial-scale=1"><title>Arm setup</title>
<style>body{font-family:sans-serif;background:#111;color:#eee;margin:0;padding:14px}
table{border-collapse:collapse;width:100%}td,th{border-bottom:1px solid #333;padding:6px 4px;text-align:center}
button{font-size:17px;margin:2px;padding:10px 12px;border:0;border-radius:8px;background:#37c;color:#fff}
button.s{background:#2a7}button.h{background:#c53}a{color:#8cf}#msg{font-size:20px;margin:10px 0;padding:10px;background:#222;border-radius:8px}</style></head><body>
<h2>Arm setup <a href="/cal" style="font-size:15px">(direction test)</a> <a href="/" style="font-size:15px">(buttons)</a></h2>
<p>Jog a joint to where you want its end, then press <b>Set MIN here</b> or <b>Set MAX here</b>. Jog J3-J6 to the pose you want and press <b>SET HOME HERE</b>: that pose becomes the sim HOME and the pose the servos take at power-on. Jogs and Go ignore the saved limits (only the hardware range applies), so you can widen them: move to the angle you want and press Set MIN/MAX.</p>
<div><button class=s id=sh>SET HOME HERE (J3-J6)</button><button class=h id=gh>GO HOME (J1 0, J2 vertical, J3-J6 saved)</button></div>
<div id=msg>Ready.</div>
<table id=t><tr><th>joint</th><th>jog (deg)</th><th>set limit</th><th>min / max</th><th>cmd / real</th></tr></table>
<script>
var names=['J1 base','J2 shoulder','J3 elbow','J4 forearm roll','J5 wrist pitch','J6 wrist roll'];
function go(u,t){fetch(u).then(function(){if(t){document.getElementById('msg').textContent=t;}}).catch(function(){});}
var tb=document.getElementById('t');
names.forEach(function(nm,i){
  var j=i+1;var tr=document.createElement('tr');
  function cell(){var td=document.createElement('td');tr.appendChild(td);return td;}
  function btn(td,label,cls,fn){var b=document.createElement('button');b.textContent=label;if(cls){b.className=cls;}b.onclick=fn;td.appendChild(b);}
  var c0=cell();c0.innerHTML='<b>'+nm+'</b>';
  var c1=cell();
  [-15,-5,-1,1,5,15].forEach(function(d){btn(c1,(d>0?'+':'')+d,'',function(){go('/fjog?j='+j+'&d='+d);});});
  var inp=document.createElement('input');inp.type='number';inp.step='1';inp.placeholder='deg';inp.style.cssText='width:70px;font-size:17px;margin-left:8px';c1.appendChild(inp);
  btn(c1,'Go','s',function(){if(inp.value!==''){go('/fgoto?j='+j+'&a='+inp.value);}});
  var c2=cell();
  btn(c2,'Set MIN here','s',function(){go('/setmin?j='+j,nm+': MIN saved');});
  btn(c2,'Set MAX here','s',function(){go('/setmax?j='+j,nm+': MAX saved');});
  var c3=cell();c3.id='l'+j;c3.textContent='--';
  var c4=cell();c4.id='v'+j;c4.textContent='--';
  tb.appendChild(tr);
});
document.getElementById('sh').onclick=function(){go('/sethome','HOME saved (J3-J6 + gripper) - sim and ESP32');};
document.getElementById('gh').onclick=function(){go('/home','Going home');};
function upd(){
  fetch('/state').then(function(r){return r.json();}).then(function(d){
    for(var j=1;j<=6;j++){
      document.getElementById('v'+j).textContent=d.cmd[j-1].toFixed(1)+' / '+(d.real?d.real[j-1].toFixed(1):'--');
      document.getElementById('l'+j).textContent=d.lim[j-1][0].toFixed(1)+' / '+d.lim[j-1][1].toFixed(1);
    }
  }).catch(function(){});
}
setInterval(upd,500);upd();
</script></body></html>'''

PAGE_HTML = '<!doctype html><html><head><meta name=viewport content=\'width=device-width,initial-scale=1\'><title>Arm buttons</title></head>\n<body style=\'font-family:sans-serif;text-align:center;background:#111;color:#eee;margin:0;padding:20px\'>\n<h2>Arm buttons</h2>\n<style>button{font-size:26px;margin:8px;padding:18px 28px;border:0;border-radius:10px;background:#2a7;color:#fff;min-width:240px}\nbutton.b{background:#37c}button.r{background:#c53}</style>\n<div><button onclick="go(\'home\')">HOME (vertical)</button></div>\n<div><button class=b onclick="go(\'open\')">OPEN GRIP</button><button class=b onclick="go(\'half\')">HALF</button><button class=r onclick="go(\'close\')">CLOSE GRIP</button></div>\n<pre id=s style=\'font-size:18px;margin-top:20px\'>...</pre>\n<script>\nfunction go(a){fetch(\'/\'+a).catch(function(){});}\nfunction upd(){fetch(\'/state\').then(function(r){return r.json()}).then(function(d){\n var n=[\'J1\',\'J2\',\'J3\',\'J4\',\'J5\',\'J6\',\'GRIP\'];\n var t=\'joint   command    real\\n\';\n for(var i=0;i<7;i++){t+=n[i]+\'      \'+(d.cmd[i]).toFixed(1).padStart(7)+\'  \'+(d.real?d.real[i].toFixed(1).padStart(7):\'   --\')+\'\\n\';}\n document.getElementById(\'s\').textContent=t;}).catch(function(){document.getElementById(\'s\').textContent=\'no link\';});}\nsetInterval(upd,500);upd();\n</script></body></html>'


class ClawIK(Node):
    def __init__(self):
        super().__init__("claw_ik")
        self.declare_parameter("limits_file", "/root/arm_ros/arm_limits.yaml")
        self.arm = Arm(self.get_parameter("limits_file").value)
        self.limits_path = self.get_parameter("limits_file").value
        self.home_path = os.path.join(os.path.dirname(self.limits_path), "arm_home.json")
        self.home_q = [0.0, 0.0, 0.0, 0.0]      # J3..J6 deg
        self.home_grip = 50.0
        try:
            hd = json.load(open(self.home_path))
            self.home_q = [float(v) for v in hd["q"]]
            self.home_grip = float(hd["grip"])
        except Exception:
            pass
        self.q_sim = np.zeros(6)            # what the simulated arm shows
        self.cmd = np.zeros(7)              # what we send to the real arm (deg, gripper %)
        self.cmd[6] = 50.0
        self.real = None
        self.real_stamp = 0.0
        self.follow = True
        self.freeze = False
        self.reachable = True

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub_cmd = self.create_publisher(Float32MultiArray, "/arm/joint_cmd", QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))  # ESP32 subscribes RELIABLE
        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        self.create_subscription(Float32MultiArray, "/arm/joint_state", self.on_real, qos)
        self.pub_cloud = self.create_publisher(Marker, "/reach_cloud", QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cloud_p = np.zeros((0, 3)); self.cloud_q = np.zeros((0, 6))
        self.create_subscription(PointStamped, "/clicked_point", self.on_point, 10)   # RViz "Publish Point" tool

        self.server = InteractiveMarkerServer(self, "claw")
        self.menu = MenuHandler()
        self.h_follow = self.menu.insert("Follow real arm", callback=self.m_follow)
        self.menu.setCheckState(self.h_follow, MenuHandler.CHECKED)
        self.h_freeze = self.menu.insert("Freeze (hold still)", callback=self.m_freeze)
        self.menu.setCheckState(self.h_freeze, MenuHandler.UNCHECKED)
        g = self.menu.insert("Gripper")
        self.menu.insert("Open", parent=g, callback=lambda f: self.set_grip(self.arm.gr_max))
        self.menu.insert("Half", parent=g, callback=lambda f: self.set_grip((self.arm.gr_min + self.arm.gr_max) / 2))
        self.menu.insert("Close", parent=g, callback=lambda f: self.set_grip(self.arm.gr_min))
        self.menu.insert("HOME (vertical)", callback=self.m_home)
        self.menu.insert("Marker to arm", callback=self.m_to_arm)

        p, r = self.arm.fk(self.q_sim)
        self.make_marker(p, r)
        self.create_timer(0.05, self.tick)
        self.actions = []
        self.start_web()
        self.start_cloud()
        self.get_logger().info("Claw marker ready. Drag it in RViz. Right-click for the menu.")

    # ---- button page: http://localhost:8080 ----
    def start_web(self):
        node = self
        page = PAGE_HTML

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                path = self.path.split("?")[0]
                qs = parse_qs(urlparse(self.path).query)
                if path == "/jog":
                    node.actions.append(("jog", int(qs["j"][0]) - 1, float(qs["d"][0])))
                    body, ctype = b"ok", "text/plain"
                elif path == "/goto":
                    node.actions.append(("goto", int(qs["j"][0]) - 1, qs["p"][0]))
                    body, ctype = b"ok", "text/plain"
                elif path in ("/fjog", "/fgoto"):
                    node.actions.append((path[1:], int(qs["j"][0]) - 1, float(qs["d" if path == "/fjog" else "a"][0])))
                    body, ctype = b"ok", "text/plain"
                elif path == "/setup":
                    body, ctype = SETUP_HTML.encode(), "text/html"
                elif path in ("/setmin", "/setmax"):
                    node.actions.append((path[1:], int(qs["j"][0]) - 1, None))
                    body, ctype = b"ok", "text/plain"
                elif path == "/sethome":
                    node.actions.append(("sethome", 0, None))
                    body, ctype = b"ok", "text/plain"
                elif path == "/cal":
                    body, ctype = CAL_HTML.encode(), "text/html"
                elif path in ("/home", "/open", "/half", "/close"):
                    node.actions.append(path[1:])
                    body, ctype = b"ok", "text/plain"
                elif path == "/state":
                    d = {"cmd": [float(v) for v in node.cmd], "real": None if node.real is None else [float(v) for v in node.real],
                         "lim": [[math.degrees(float(node.arm.qmin[i])), math.degrees(float(node.arm.qmax[i]))] for i in range(6)]}
                    body, ctype = json.dumps(d).encode(), "application/json"
                else:
                    body, ctype = page.encode(), "text/html"
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        try:
            srv = ThreadingHTTPServer(("127.0.0.1", 8080), H)
        except OSError as e:
            self.get_logger().warn(f"button page not started: {e}")
            return
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.get_logger().info("Buttons: open http://localhost:8080 in a browser")

    def cal_action(self, a):
        kind, j, v = a
        if not 0 <= j < 6:
            return
        q = np.array(self.q_sim, dtype=float)
        if kind == "jog":
            q[j] += math.radians(v)
        elif v == "min":
            q[j] = self.arm.qmin[j]
        elif v == "max":
            q[j] = self.arm.qmax[j]
        elif v == "home":
            q[j] = math.radians(90.0) if j == 1 else 0.0
        self.q_sim = np.minimum(np.maximum(q, self.arm.qmin), self.arm.qmax)
        p, r = self.arm.fk(self.q_sim)
        self.set_marker_pose(p, r)

    def hard_bounds(self):
        """Widest range the hardware can physically take: servos 0..180 deg, J1 +-180, J2 -90..180."""
        import yaml
        J = yaml.safe_load(open(self.limits_path))["joints"]
        out = []
        for n in ["J1", "J2", "J3", "J4", "J5", "J6"]:
            if n == "J1":
                out.append((-180.0, 180.0))
            elif n == "J2":
                out.append((-90.0, 180.0))
            else:
                d = float(J[n]["dir"]); zo = float(J[n].get("zero_offset", 0.0))
                a0, a1 = d * (0 - 90 - zo), d * (180 - 90 - zo)
                out.append((min(a0, a1), max(a0, a1)))
        return out

    def send_limits(self):
        m = Float32MultiArray()
        lo = [math.degrees(float(v)) for v in self.arm.qmin] + [float(self.arm.gr_min)]
        hi = [math.degrees(float(v)) for v in self.arm.qmax] + [float(self.arm.gr_max)]
        m.data = [float(v) for v in self.cmd] + lo + hi + [2.0]
        self.pub_cmd.publish(m)

    def free_action(self, a):
        """Move a joint to any angle the hardware allows, ignoring the saved limits (setup page)."""
        kind, j, v = a
        if not 0 <= j < 6:
            return
        lo, hi = self.hard_bounds()[j]
        q = np.array(self.q_sim, dtype=float)
        deg = math.degrees(q[j])
        deg = deg + v if kind == "fjog" else v
        q[j] = math.radians(min(max(deg, lo), hi))
        self.q_sim = q
        p, r = self.arm.fk(self.q_sim)
        self.set_marker_pose(p, r)

    def setup_action(self, a):
        kind, j, _ = a
        names = ["J1", "J2", "J3", "J4", "J5", "J6"]
        if kind in ("setmin", "setmax"):
            if not 0 <= j < 6:
                return
            v = math.degrees(float(self.q_sim[j]))
            lo, hi = math.degrees(float(self.arm.qmin[j])), math.degrees(float(self.arm.qmax[j]))
            if kind == "setmin":
                lo = v
            else:
                hi = v
            if lo >= hi - 1.0:
                self.get_logger().warn("%s: min %.1f must be below max %.1f - not saved" % (names[j], lo, hi))
                return
            ok = yaml_set(self.limits_path, names[j], "min", lo) and yaml_set(self.limits_path, names[j], "max", hi)
            self.arm.qmin[j] = math.radians(lo)
            self.arm.qmax[j] = math.radians(hi)
            self.send_limits()
            self.start_cloud()
            self.get_logger().info("%s limits now %.1f .. %.1f (%s)" % (names[j], lo, hi, "saved to yaml" if ok else "YAML NOT WRITTEN"))
        elif kind == "sethome":
            self.home_q = [math.degrees(float(self.q_sim[k])) for k in range(2, 6)]
            self.home_grip = float(self.cmd[6])
            try:
                json.dump({"q": self.home_q, "grip": self.home_grip}, open(self.home_path, "w"))
            except Exception as e:
                self.get_logger().warn("home file not written: %s" % e)
            m = Float32MultiArray()
            home7 = [0.0, 0.0] + self.home_q + [self.home_grip]
            m.data = [float(v) for v in self.cmd] + [float(v) for v in home7] + [1.0]
            self.pub_cmd.publish(m)
            self.get_logger().info("HOME saved: J3..J6 %s grip %.1f (also sent to the ESP32)" % ([round(v, 1) for v in self.home_q], self.home_grip))

    def do_action(self, a):
        if isinstance(a, tuple):
            if a[0] in ("fjog", "fgoto"):
                self.free_action(a)
            elif a[0] in ("setmin", "setmax", "sethome"):
                self.setup_action(a)
            else:
                self.cal_action(a)
            return
        if a == "home":
            self.m_home(None)
        elif a == "open":
            self.set_grip(self.arm.gr_max)
        elif a == "close":
            self.set_grip(self.arm.gr_min)
        elif a == "half":
            self.set_grip((self.arm.gr_min + self.arm.gr_max) / 2)

    # ---- marker ----
    def make_marker(self, p, r):
        im = InteractiveMarker()
        im.header.frame_id = "base_link"
        im.name = "claw"
        im.scale = 0.15
        im.description = "claw (drag me)"
        x, y, z, w = mat_to_quat(r)
        im.pose.position.x, im.pose.position.y, im.pose.position.z = map(float, p)
        im.pose.orientation.x, im.pose.orientation.y, im.pose.orientation.z, im.pose.orientation.w = x, y, z, w
        box = Marker()
        box.type = Marker.ARROW
        box.scale.x, box.scale.y, box.scale.z = 0.08, 0.015, 0.015
        box.color.r, box.color.g, box.color.b, box.color.a = 0.2, 0.9, 0.3, 0.9
        vis = InteractiveMarkerControl()
        vis.interaction_mode = InteractiveMarkerControl.MENU
        vis.always_visible = True
        vis.markers.append(box)
        im.controls.append(vis)
        for name, (qx, qy, qz, qw) in {"x": (1, 0, 0, 1), "y": (0, 1, 0, 1), "z": (0, 0, 1, 1)}.items():
            n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
            for mode, label in ((InteractiveMarkerControl.MOVE_AXIS, "move_"), (InteractiveMarkerControl.ROTATE_AXIS, "rotate_")):
                c = InteractiveMarkerControl()
                c.name = label + name
                c.interaction_mode = mode
                c.orientation.x, c.orientation.y, c.orientation.z, c.orientation.w = qx / n, qy / n, qz / n, qw / n
                im.controls.append(c)
        self.server.insert(im, feedback_callback=self.on_marker)
        self.menu.apply(self.server, "claw")
        self.server.applyChanges()

    def set_marker_pose(self, p, r):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = map(float, p)
        x, y, z, w = mat_to_quat(r)
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = x, y, z, w
        self.server.setPose("claw", pose)
        self.server.applyChanges()

    def start_cloud(self):
        threading.Thread(target=self.build_cloud, daemon=True).start()

    def build_cloud(self):
        """Cloud of tip positions the arm can reach inside the saved limits (one pose kept per 3 cm voxel, so a click can snap to a pose that is known to work)."""
        rng = np.random.default_rng(7)
        lo, hi = np.array(self.arm.qmin, dtype=float), np.array(self.arm.qmax, dtype=float)
        vox = {}
        for _ in range(150000):
            q = lo + rng.random(6) * (hi - lo)
            p, _r = self.arm.fk(q)
            if p[2] < -0.05:
                continue
            k = (int(round(p[0] / 0.03)), int(round(p[1] / 0.03)), int(round(p[2] / 0.03)))
            if k not in vox:
                vox[k] = (np.array(p, dtype=float), q)
        pts = np.array([v[0] for v in vox.values()]); qs = np.array([v[1] for v in vox.values()])
        self.cloud_p, self.cloud_q = pts, qs
        m = Marker()
        m.header.frame_id = "base_link"
        m.ns = "reach"; m.id = 0
        m.type = Marker.POINTS; m.action = Marker.ADD
        m.scale.x = m.scale.y = 0.012
        zmin, zmax = float(pts[:, 2].min()), float(pts[:, 2].max())
        for p in pts:
            m.points.append(Point(x=float(p[0]), y=float(p[1]), z=float(p[2])))
            t = (float(p[2]) - zmin) / max(zmax - zmin, 1e-6)
            m.colors.append(ColorRGBA(r=t, g=0.4, b=1.0 - t, a=0.7))
        self.pub_cloud.publish(m)
        self.get_logger().info("reach cloud: %d points (blue = low, red = high)" % len(pts))

    def on_point(self, msg):
        """Click a point in RViz (Publish Point tool): the claw tip goes there.
        Tries claw pointing straight down, then 45 deg down, then level, then the current orientation."""
        if self.freeze:
            return
        p = np.array([msg.point.x, msg.point.y, msg.point.z])
        th = math.atan2(p[1], p[0])
        u = np.array([math.cos(th), math.sin(th), 0.0])
        y = np.array([-math.sin(th), math.cos(th), 0.0])
        def frame(tilt):                       # tilt 90 = pointing straight down, 0 = level outward
            x = math.cos(math.radians(tilt)) * u + np.array([0.0, 0.0, -math.sin(math.radians(tilt))])
            return np.column_stack([x, y, np.cross(x, y)])
        _, r_now = self.arm.fk(self.q_sim)
        for name, r in (("pointing down", frame(90)), ("45 deg down", frame(45)), ("level", frame(0)), ("current angle", r_now)):
            q, ok = self.arm.ik(p, r, self.q_sim)
            if ok:
                self.q_sim = q
                self.reachable = True
                self.get_logger().info("going to clicked point %.3f %.3f %.3f, claw %s" % (p[0], p[1], p[2], name))
                pp, rr = self.arm.fk(self.q_sim)
                self.set_marker_pose(pp, rr)
                return
        if len(self.cloud_p):
            d = np.linalg.norm(self.cloud_p - p, axis=1)
            k = int(np.argmin(d))
            if d[k] < 0.05:
                self.q_sim = np.array(self.cloud_q[k], dtype=float)
                self.reachable = True
                self.get_logger().info("clicked point %.3f %.3f %.3f: going to the nearest reachable point (%.1f cm away)" % (p[0], p[1], p[2], d[k] * 100))
                pp, rr = self.arm.fk(self.q_sim)
                self.set_marker_pose(pp, rr)
                return
        self.reachable = False
        self.get_logger().warn("clicked point %.3f %.3f %.3f is outside reach/limits for every claw angle - not moving" % tuple(p))

    def on_marker(self, fb):
        if fb.event_type != fb.POSE_UPDATE or self.freeze:
            return
        pa = fb.pose.position
        p = np.array([pa.x, pa.y, pa.z])
        r = quat_to_mat(fb.pose.orientation)
        q, ok = self.arm.ik(p, r, self.q_sim)
        self.reachable = ok
        if ok:
            self.q_sim = q
        else:
            self.get_logger().info("outside reach/limits - arm stays at the closest pose", throttle_duration_sec=2.0)
            self.q_sim = q            # closest clamped pose, so you see how far it gets

    # ---- menu ----
    def m_follow(self, fb):
        self.follow = not self.follow
        self.menu.setCheckState(self.h_follow, MenuHandler.CHECKED if self.follow else MenuHandler.UNCHECKED)
        self.menu.reApply(self.server)
        self.server.applyChanges()
        self.get_logger().info(f"follow real arm: {self.follow}")

    def m_freeze(self, fb):
        self.freeze = not self.freeze
        self.menu.setCheckState(self.h_freeze, MenuHandler.CHECKED if self.freeze else MenuHandler.UNCHECKED)
        if self.freeze:
            self.cmd[:6] = np.degrees(self.q_sim) if self.real is None else self.cmd[:6]
        self.menu.reApply(self.server)
        self.server.applyChanges()

    def set_grip(self, v):
        self.cmd[6] = v

    def m_home(self, fb):
        # home = arm standing vertical: J2 at +90 deg, every other joint at 0 (calibration pose)
        # J1 and J2 keep their pose elsewhere; J2 vertical = 90, J3..J6 + gripper from the saved HOME
        self.q_sim = np.zeros(6)
        self.q_sim[1] = math.radians(90.0)
        self.q_sim[2:6] = np.radians(self.home_q)
        self.cmd[6] = self.home_grip
        self.q_sim = np.minimum(np.maximum(self.q_sim, self.arm.qmin), self.arm.qmax)
        p, r = self.arm.fk(self.q_sim)
        self.set_marker_pose(p, r)

    def m_to_arm(self, fb):
        q = self.q_sim if self.real is None else np.radians(self.real[:6])
        self.q_sim = np.array(q, dtype=float)
        p, r = self.arm.fk(self.q_sim)
        self.set_marker_pose(p, r)

    # ---- real arm feedback ----
    def on_real(self, msg):
        if len(msg.data) >= 7:
            first = self.real is None
            new = np.array(msg.data[:7], dtype=float)
            if not first and np.max(np.abs(new[:2] - self.real[:2])) > 15.0:
                first = True      # J1/J2 reading jumped (z1/z2 re-zero or ESP32 reset): re-sync instead of driving back to the old target
            self.real = new
            self.real_stamp = self.get_clock().now().nanoseconds / 1e9
            if first:
                self.cmd[:] = self.real[:7]
                self.q_sim = np.radians(self.real[:6])
                p, r = self.arm.fk(self.q_sim)
                self.set_marker_pose(p, r)
                self.get_logger().info("real arm found - simulation and marker snapped to its current pose")
                self.send_limits()      # keep the ESP32 limits identical to arm_limits.yaml

    # ---- loop ----
    def tick(self):
        dt = 0.05
        while self.actions:
            self.do_action(self.actions.pop(0))
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ["J1", "J2", "J3", "J4", "J5", "J6"]
        js.position = [float(v) for v in self.q_sim]
        self.pub_js.publish(js)
        if self.real is None:
            return                     # never command the arm before we know where it is
        if self.freeze or not self.follow:
            return
        tgt = np.degrees(self.q_sim)
        for i in range(6):
            step = self.arm.vmax[i] * dt
            self.cmd[i] += max(-step, min(step, tgt[i] - self.cmd[i]))
        out = Float32MultiArray()
        out.data = [float(v) for v in self.cmd]
        self.pub_cmd.publish(out)


def main():
    rclpy.init()
    node = ClawIK()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
