#!/usr/bin/env python3
"""
翔大 SDMODEL H7V1 跨平台串口與地面站雙向透傳橋接器 (h7v1_com_udp_bridge.py)

支援兩種運作模式：
1. Windows 主機模式 (預設)：
   開啟實體 `COM3` (或自動偵測 VID_1209&PID_5741)，同時將 MAVLink 雙向轉發至：
   - TCP Server (`0.0.0.0:5760`)：供 WSL2 `/dev/ttyACM0` 虛擬串口或 `fcu_url:=tcp:<host_ip>:5760` 連線
   - UDP (`127.0.0.1:14550`)：供 Windows 桌面 Mission Planner 同時連線監控
2. WSL2 虛擬串口守護模式 (`--wsl-pty`)：
   在尚未安裝 `usbipd-win` 的環境下，於 WSL2 建立真實 PTY 裝置並軟連結至 `/dev/ttyACM0`，
   自動對接 Windows 主機 `5760` 埠，讓 `ros2 launch drone_description hardware_h7v1.launch.py` 原生無縫運作。
"""
import argparse
import os
import select
import socket
import subprocess
import sys
import threading
import time


def detect_windows_com_port(preferred: str = "COM3") -> str:
    try:
        from serial.tools import list_ports
        ports = list(list_ports.comports())
        for p in ports:
            if (p.vid == 0x1209 and p.pid == 0x5741) or "ArduPilot" in (p.description or ""):
                return p.device
        for p in ports:
            if p.device.upper() == preferred.upper():
                return p.device
        if ports:
            return ports[0].device
    except Exception:
        pass
    return preferred


def run_windows_hub(com_port: str, baud: int, tcp_port: int, gcs_udp_port: int, enable_gcs_udp: bool = True):
    import serial

    port_name = detect_windows_com_port(com_port)
    print(f"🔌 [Windows Hub] 正在開啟翔大 H7V1 實體串口 {port_name} @ {baud} bps...")
    ser = serial.Serial(port_name, baudrate=baud, timeout=0.005)
    ser.dtr = True
    ser.rts = True

    tcp_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    tcp_srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    tcp_srv.bind(("0.0.0.0", tcp_port))
    tcp_srv.listen(5)
    tcp_srv.setblocking(False)

    udp_sock = None
    gcs_target = ("127.0.0.1", gcs_udp_port)
    if enable_gcs_udp:
        udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        udp_sock.bind(("0.0.0.0", 0))
        udp_sock.setblocking(False)

    clients = []
    wsl_client = None
    last_wsl_connect_attempt = 0.0
    wsl_pty_port = tcp_port + 1
    print(
        f"✅ [Windows Hub] 已啟動！{port_name} <-> TCP 0.0.0.0:{tcp_port} (WSL2 PTY 埠: {wsl_pty_port})"
        + (f" + UDP 127.0.0.1:{gcs_udp_port} (Mission Planner)" if enable_gcs_udp else "")
    )

    try:
        while True:
            # 1a. 接受新的 TCP 連線
            try:
                client_sock, addr = tcp_srv.accept()
                client_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                client_sock.setblocking(False)
                clients.append(client_sock)
                print(f"🔗 [Windows Hub] TCP 客戶端已連線: {addr}")
            except BlockingIOError:
                pass
            except Exception:
                pass

            # 1b. 主動連線至 WSL2 PTY 伺服器 (127.0.0.1:5761)，完全穿透 Windows 防火牆限制
            now_t = time.monotonic()
            if wsl_client is None and (now_t - last_wsl_connect_attempt) > 1.0:
                last_wsl_connect_attempt = now_t
                try:
                    ws = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    ws.settimeout(0.15)
                    ws.connect(("127.0.0.1", wsl_pty_port))
                    ws.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    ws.setblocking(False)
                    wsl_client = ws
                    clients.append(ws)
                    print(f"🔗 [Windows Hub] 已主動橋接至 WSL2 /dev/ttyACM0 虛擬串口 (127.0.0.1:{wsl_pty_port})")
                except Exception:
                    try:
                        ws.close()
                    except Exception:
                        pass

            # 2. 讀取 H7V1 實體串口資料並廣播至 TCP 與 Mission Planner UDP
            try:
                n_wait = ser.in_waiting
                data = ser.read(max(1, min(4096, n_wait))) if n_wait > 0 else b""
            except Exception as e:
                print(f"⚠️ [Windows Hub] 串口讀取異常 ({e})，嘗試重連...")
                time.sleep(1.0)
                try:
                    ser.close()
                except Exception:
                    pass
                try:
                    port_name = detect_windows_com_port(com_port)
                    ser = serial.Serial(port_name, baudrate=baud, timeout=0.005)
                except Exception:
                    pass
                continue

            if data:
                dead = []
                for c in clients:
                    try:
                        c.sendall(data)
                    except BlockingIOError:
                        pass
                    except Exception:
                        dead.append(c)
                for d in dead:
                    if d is wsl_client:
                        wsl_client = None
                    try:
                        d.close()
                    except Exception:
                        pass
                    if d in clients:
                        clients.remove(d)

                if udp_sock is not None:
                    try:
                        udp_sock.sendto(data, gcs_target)
                    except Exception:
                        pass

            # 3. 讀取來自 WSL2 TCP 客戶端的下行指令寫入 H7V1
            dead = []
            for c in clients:
                try:
                    rx = c.recv(4096)
                    if rx == b"":
                        dead.append(c)
                    elif rx:
                        ser.write(rx)
                except BlockingIOError:
                    pass
                except Exception:
                    dead.append(c)
            for d in dead:
                try:
                    d.close()
                except Exception:
                    pass
                clients.remove(d)

            # 4. 讀取來自 Mission Planner (UDP) 的下行指令寫入 H7V1
            if udp_sock is not None:
                for _ in range(10):
                    try:
                        u_rx, u_addr = udp_sock.recvfrom(4096)
                        if u_rx:
                            gcs_target = u_addr
                            ser.write(u_rx)
                    except BlockingIOError:
                        break
                    except Exception:
                        break

            if not data:
                time.sleep(0.002)
    except KeyboardInterrupt:
        pass
    finally:
        for c in clients:
            try:
                c.close()
            except Exception:
                pass
        tcp_srv.close()
        if udp_sock:
            udp_sock.close()
        ser.close()


def get_wsl_windows_host_ips():
    ips = []
    # 1. default route gateway in WSL2 NAT mode
    try:
        out = subprocess.check_output(["ip", "route", "show", "default"], text=True)
        for line in out.splitlines():
            parts = line.split()
            if "via" in parts:
                gw = parts[parts.index("via") + 1]
                if gw not in ips:
                    ips.append(gw)
    except Exception:
        pass
    # 2. /etc/resolv.conf nameserver
    if os.path.exists("/etc/resolv.conf"):
        try:
            with open("/etc/resolv.conf", "r") as f:
                for line in f:
                    if line.strip().startswith("nameserver"):
                        ns = line.strip().split()[1]
                        if ns not in ips:
                            ips.append(ns)
        except Exception:
            pass
    ips.append("127.0.0.1")
    return ips


def run_wsl_pty_bridge(dev_path: str, tcp_port: int, host_ip: str = ""):
    import pty
    import tty

    master_fd, slave_fd = pty.openpty()
    tty.setraw(master_fd)
    tty.setraw(slave_fd)
    slave_name = os.ttyname(slave_fd)
    os.chmod(slave_name, 0o666)

    if os.path.islink(dev_path) or os.path.exists(dev_path):
        try:
            os.unlink(dev_path)
        except Exception:
            pass
    os.symlink(slave_name, dev_path)
    os.chmod(dev_path, 0o666)

    listen_port = tcp_port + 1
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", listen_port))
    srv.listen(2)
    srv.setblocking(False)
    print(f"✅ [WSL2 PTY] 已建立虛擬串口 {dev_path} -> {slave_name} (監聽 0.0.0.0:{listen_port})")

    candidate_ips = [host_ip] if host_ip else get_wsl_windows_host_ips()

    while True:
        sock = None
        # 1. 優先接受來自 Windows Hub 的主動連線 (127.0.0.1:5761)
        try:
            r, _, _ = select.select([srv, master_fd], [], [], 0.5)
            if master_fd in r:
                # 若尚未連線時有讀取，先清空避免阻塞
                try:
                    os.read(master_fd, 4096)
                except OSError:
                    pass
            if srv in r:
                s, addr = srv.accept()
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                s.setblocking(False)
                sock = s
                print(f"🔗 [WSL2 PTY] Windows 主機 H7V1 Hub 已連入: {addr}")
        except Exception:
            pass

        # 2. 備援：嘗試連向 Windows 主機 5760
        if sock is None:
            for ip in candidate_ips:
                try:
                    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    s.settimeout(0.3)
                    s.connect((ip, tcp_port))
                    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    s.setblocking(False)
                    sock = s
                    print(f"🔗 [WSL2 PTY] 已成功橋接至 Windows 主機 H7V1 Hub ({ip}:{tcp_port})")
                    break
                except Exception:
                    try:
                        s.close()
                    except Exception:
                        pass

        if sock is None:
            continue

        try:
            while True:
                rlist, _, _ = select.select([master_fd, sock], [], [], 0.5)
                if master_fd in rlist:
                    try:
                        data = os.read(master_fd, 4096)
                        if data:
                            sock.sendall(data)
                    except OSError:
                        pass
                if sock in rlist:
                    data = sock.recv(4096)
                    if not data:
                        break
                    os.write(master_fd, data)
        except Exception as e:
            print(f"⚠️ [WSL2 PTY] 連線中斷 ({e})，等待重連...")
        finally:
            try:
                sock.close()
            except Exception:
                pass
            time.sleep(0.5)


def main():
    parser = argparse.ArgumentParser(description="SDMODEL H7V1 Windows/WSL2 Serial & UDP/TCP Bridge")
    parser.add_argument("--port", default="COM3", help="Windows COM port (default: COM3)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default: 115200)")
    parser.add_argument("--tcp-port", type=int, default=5760, help="TCP bridge port (default: 5760)")
    parser.add_argument("--gcs-udp-port", type=int, default=14550, help="Mission Planner UDP port (default: 14550)")
    parser.add_argument("--no-gcs-udp", action="store_true", help="Disable Windows UDP forwarding to Mission Planner")
    parser.add_argument("--wsl-pty", action="store_true", help="Run inside WSL2 to create /dev/ttyACM0 PTY linked to Windows TCP hub")
    parser.add_argument("--dev-path", default="/dev/ttyACM0", help="WSL2 device symlink path (default: /dev/ttyACM0)")
    parser.add_argument("--host-ip", default="", help="Explicit Windows host IP for WSL2 PTY")
    args = parser.parse_args()

    if args.wsl_pty:
        run_wsl_pty_bridge(args.dev_path, args.tcp_port, args.host_ip)
    else:
        run_windows_hub(args.port, args.baud, args.tcp_port, args.gcs_udp_port, not args.no_gcs_udp)


if __name__ == "__main__":
    main()
