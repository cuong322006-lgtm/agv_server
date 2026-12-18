import os
import subprocess
import re
import ssl
import socket
import urllib.request

NTFY_URL = "https://ntfy.sh/cuong_agv_tunnel_2026_secret"
CURRENT_TUNNEL_URL = ""


def get_project_root():
    d = os.path.dirname(os.path.abspath(__file__))
    return os.path.dirname(d) if os.path.basename(d).lower() == "src" else d


def get_all_local_ipv4s() -> list[str]:
    ips = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.3)
        s.connect(("8.8.8.8", 80))
        primary = s.getsockname()[0]
        s.close()
        if primary and not primary.startswith("127."):
            ips.append(primary)
    except Exception:
        pass
    try:
        for ip in socket.gethostbyname_ex(socket.gethostname())[2]:
            if ip and not ip.startswith("127.") and not ip.startswith("169.254.") and ip not in ips:
                ips.append(ip)
    except Exception:
        pass
    return ips


def publish_lan_and_tunnel(domain: str = ""):
    """
    Đồng bộ đồng thời danh sách IP LAN của Laptop (dòng đầu: LAN:ip1,ip2:8000:8889)
    và tên miền Cloudflare Tunnel (dòng cuối) lên ntfy.sh.
    Nhờ đó kể cả Router/Hotspot chặn gói Broadcast, 2 ESP32 vẫn biết chính xác IP LAN của Laptop để bắn thẳng UDP/WS < 2ms!
    """
    global CURRENT_TUNNEL_URL
    if domain:
        CURRENT_TUNNEL_URL = f"https://{domain}"
        try:
            base_dir = get_project_root()
            tools_dir = os.path.join(base_dir, "tools")
            os.makedirs(tools_dir, exist_ok=True)
            with open(os.path.join(tools_dir, "current_tunnel_url.txt"), "w", encoding="utf-8") as f:
                f.write(CURRENT_TUNNEL_URL)
        except Exception:
            pass

    ips = get_all_local_ipv4s()
    lan_line = f"LAN:{','.join(ips)}" if ips else ""
    if lan_line and domain:
        payload = f"{lan_line}\n{domain}"
    elif domain:
        payload = domain
    elif lan_line:
        payload = lan_line
    else:
        return

    try:
        ctx = ssl._create_unverified_context()
        req = urllib.request.Request(NTFY_URL, data=payload.encode('utf-8'), method='PUT')
        urllib.request.urlopen(req, timeout=5, context=ctx)
        print(f"\n[AUTO-SYNC] ===> DA DONG BO IP LAN ({','.join(ips)}) + TUNNEL ({domain or 'LAN-ONLY'}) CHO 2 ESP32 ===\n")
    except Exception as e:
        print(f"[!] Khong the dong bo len ntfy: {e}")


def publish_tunnel_domain(domain: str):
    publish_lan_and_tunnel(domain)


def main():
    base_dir = get_project_root()
    cloudflared_path = os.path.join(base_dir, "tools", "cloudflared.exe")
    if not os.path.exists(cloudflared_path):
        cloudflared_path = os.path.join(base_dir, "cloudflared.exe")
    if not os.path.exists(cloudflared_path):
        cloudflared_path = "cloudflared.exe"

    # Đẩy ngay IP LAN của Laptop lên trước khi đợi cloudflared tạo Tunnel để 2 ESP vào thẳng LAN lập tức
    publish_lan_and_tunnel("")

    cmd = [cloudflared_path, "tunnel", "--protocol", "http2", "--url", "http://127.0.0.1:8000"]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    pattern = re.compile(r"https://([a-zA-Z0-9\-]+\.trycloudflare\.com)")
    synced = False

    for line in proc.stdout:
        print(line, end="")
        if not synced:
            m = pattern.search(line)
            if m:
                domain = m.group(1)
                publish_tunnel_domain(domain)
                synced = True


if __name__ == "__main__":
    main()
