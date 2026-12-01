#!/usr/bin/env python3
"""UDP relay for micro-ROS: Windows LAN port 8888 -> micro-ROS agent inside WSL2 (NAT mode).

Run on WINDOWS (not in WSL):   python scripts\\udp_relay.py [wsl-ip]
The ESP32 keeps talking to the PC's LAN IP (agent ip in arm_limits.yaml); this forwards
every packet to the agent in WSL and sends the agent's replies back to the ESP32.
"""
import socket, subprocess, sys, threading, time

PORT = 8888
IDLE_S = 300


def quiet(s):
    # Windows raises ConnectionResetError on UDP sockets after an ICMP port-unreachable; turn that off.
    try:
        s.ioctl(socket.SIO_UDP_CONNRESET, False)
    except Exception:
        pass


def wsl_ip():
    if len(sys.argv) > 1:
        return sys.argv[1]
    out = subprocess.run(["wsl.exe", "-d", "LFR-Ubuntu", "-u", "root", "--", "hostname", "-I"],
                         capture_output=True, text=True).stdout.replace("\x00", "")
    ips = [t for t in out.split() if t.startswith("172.") or t.startswith("10.")]
    if not ips:
        sys.exit("could not find the WSL IP; is the distro running? pass it: udp_relay.py <ip>")
    return ips[0]


def main():
    target = (wsl_ip(), PORT)
    front = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    quiet(front)
    front.bind(("0.0.0.0", PORT))
    front.settimeout(1)
    print(f"relay 0.0.0.0:{PORT} -> {target[0]}:{target[1]}  (Ctrl+C to stop)", flush=True)
    sessions = {}  # client addr -> [upstream socket, last seen]

    def back(client, up):
        while sessions.get(client, [None])[0] is up:
            try:
                data, _ = up.recvfrom(4096)
            except socket.timeout:
                continue
            except Exception:
                continue
            try:
                front.sendto(data, client)
            except Exception as e:
                print("reply to ESP32 failed:", e, flush=True)

    last_stat = time.time()
    count = 0
    while True:
        now = time.time()
        for c in [c for c, (_, t) in list(sessions.items()) if now - t > IDLE_S]:
            sessions.pop(c)[0].close()
        if now - last_stat > 60:
            print(f"{count} packets from ESP32 in the last minute", flush=True)
            last_stat, count = now, 0
        try:
            data, client = front.recvfrom(4096)
        except socket.timeout:
            continue
        except Exception:
            continue
        count += 1
        if client not in sessions:
            up = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            quiet(up)
            up.settimeout(1)
            sessions[client] = [up, now]
            print("ESP32 session from", client[0], flush=True)
            threading.Thread(target=back, args=(client, up), daemon=True).start()
        sessions[client][1] = now
        try:
            sessions[client][0].sendto(data, target)
        except Exception as e:
            print("forward to agent failed:", e, flush=True)


if __name__ == "__main__":
    main()
