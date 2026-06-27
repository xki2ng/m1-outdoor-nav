#!/usr/bin/env python3
"""M1 WebUI Auth Proxy — Basic Auth + 静态文件 + API反向代理

用法:
  python3 auth_server.py [--port 8080] [--api-target http://localhost:8001]

认证: admin / 修改下方 AUTH_PASS 设置你的密码
"""

import http.server
import urllib.request
import urllib.error
import os
import sys
import ssl
import base64
import json
import argparse
import socketserver
from functools import partial

class ThreadingHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True

# ── 认证配置 ──────────────────────────────────────────────
AUTH_USER = "admin"
AUTH_PASS = "YOUR_PASSWORD_HERE"  # 部署前请修改
AUTH_REALM = "M1 Control Center"

# ── 配置 ──────────────────────────────────────────────────
WEBUI_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "webui")

# API路径前缀(会代理到后端)
API_PREFIX = "/api/"

# API路由映射: 不带/api前缀的路径会被代理到后端
API_ROUTES = ["/status", "/start", "/stop", "/restart", "/path", "/trajectories", "/trajectory/", "/service/"]

MIME_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".css": "text/css",
    ".js": "application/javascript",
    ".json": "application/json",
    ".png": "image/png",
    ".svg": "image/svg+xml",
    ".ico": "image/x-icon",
    ".woff2": "font/woff2",
    ".woff": "font/woff",
    ".ttf": "font/ttf",
    ".map": "application/json",
}


def check_auth(handler):
    """验证 Basic Auth。返回 True 表示通过。"""
    auth_header = handler.headers.get("Authorization", "")
    if not auth_header.startswith("Basic "):
        return False
    try:
        encoded = auth_header[6:]
        decoded = base64.b64decode(encoded).decode("utf-8")
        user, pwd = decoded.split(":", 1)
        return user == AUTH_USER and pwd == AUTH_PASS
    except Exception:
        return False


def send_auth_required(handler):
    """发送 401 要求认证"""
    handler.send_response(401)
    handler.send_header("WWW-Authenticate", f'Basic realm="{AUTH_REALM}"')
    handler.send_header("Content-Type", "text/html; charset=utf-8")
    handler.end_headers()
    msg = "<h2>M1 Control Center</h2><p>请输入用户名和密码</p>"
    handler.wfile.write(msg.encode())


def proxy_to_backend(handler, api_target):
    """将请求代理到后端 control_server"""
    backend_url = api_target.rstrip("/") + handler.path
    method = handler.command

    # 读取请求体
    content_length = int(handler.headers.get("Content-Length", 0))
    body = handler.rfile.read(content_length) if content_length > 0 else None

    try:
        req = urllib.request.Request(backend_url, data=body, method=method)
        # 转发相关头部
        for key in ["Content-Type", "Accept"]:
            val = handler.headers.get(key)
            if val:
                req.add_header(key, val)

        with urllib.request.urlopen(req, timeout=30) as resp:
            handler.send_response(resp.status)
            handler.send_header("Access-Control-Allow-Origin", "*")
            for key, val in resp.getheaders():
                if key.lower() not in ("transfer-encoding", "connection", "access-control-allow-origin"):
                    handler.send_header(key, val)
            handler.end_headers()
            handler.wfile.write(resp.read())

    except urllib.error.HTTPError as e:
        handler.send_response(e.code)
        handler.send_header("Access-Control-Allow-Origin", "*")
        handler.end_headers()
        handler.wfile.write(e.read() if e.fp else b"")
    except Exception as e:
        handler.send_response(502)
        handler.send_header("Content-Type", "application/json")
        handler.send_header("Access-Control-Allow-Origin", "*")
        handler.end_headers()
        handler.wfile.write(json.dumps({"error": f"Backend unreachable: {e}"}).encode())


def serve_static(handler, filepath):
    """服务静态文件"""
    if not os.path.isfile(filepath):
        handler.send_response(404)
        handler.end_headers()
        handler.wfile.write(b"Not Found")
        return

    ext = os.path.splitext(filepath)[1].lower()
    mime = MIME_TYPES.get(ext, "application/octet-stream")

    with open(filepath, "rb") as f:
        content = f.read()

    # index.html: 注入路径数据+轨迹列表，避免浏览器端 fetch 失败
    if os.path.basename(filepath) == "index.html":
        api = getattr(handler, 'api_target', 'http://localhost:8001')
        content = _inject_path_data(content, api)
        content = _inject_trajectories(content, api)

    handler.send_response(200)
    handler.send_header("Content-Type", mime)
    handler.send_header("Content-Length", str(len(content)))
    # vendor 文件缓存24h，html不缓存
    cache = "public, max-age=86400" if "/vendor/" in filepath else "no-cache"
    handler.send_header("Cache-Control", cache)
    handler.end_headers()
    handler.wfile.write(content)


def _inject_path_data(html_bytes, api_target="http://localhost:8001"):
    """在 index.html 中注入 window.__PATH_DATA__ 脚本
    
    通过 API 代理从后端获取路径数据（而非读取本地文件，
    因为 gps_path.json 在隧道另一端的机器人本机上）。"""
    import json as _json
    points = []
    try:
        req = urllib.request.Request(f"{api_target}/path")
        with urllib.request.urlopen(req, timeout=3) as resp:
            points = _json.loads(resp.read().decode())
    except Exception:
        points = []
    script = f'\n<script>window.__PATH_DATA__={_json.dumps(points, ensure_ascii=False)};</script>\n'
    # 在 </body> 之前注入
    html_str = html_bytes.decode("utf-8")
    body_close = html_str.rfind("</body>")
    if body_close > 0:
        html_str = html_str[:body_close] + script + html_str[body_close:]
    else:
        html_str += script
    return html_str.encode("utf-8")


def _inject_trajectories(html_bytes, api_target="http://localhost:8001"):
    """在 index.html 中注入 window.__TRAJECTORIES__ 脚本"""
    import json as _json
    trajs = []
    try:
        req = urllib.request.Request(f"{api_target}/trajectories")
        with urllib.request.urlopen(req, timeout=3) as resp:
            trajs = _json.loads(resp.read().decode())
    except Exception:
        trajs = []
    script = '\n<script>window.__TRAJECTORIES__=' + _json.dumps(trajs, ensure_ascii=False) + ';</script>\n'
    html_str = html_bytes.decode("utf-8")
    body_close = html_str.rfind("</body>")
    if body_close > 0:
        html_str = html_str[:body_close] + script + html_str[body_close:]
    else:
        html_str += script
    return html_str.encode("utf-8")


class AuthProxyHandler(http.server.BaseHTTPRequestHandler):
    """带认证的代理处理器 — api_target 通过闭包注入"""

    def __init__(self, api_target, *args, **kwargs):
        self.api_target = api_target
        super().__init__(*args, **kwargs)

    def do_GET(self):
        self._handle()

    def do_POST(self):
        self._handle()

    def do_OPTIONS(self):
        self.send_response(200)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Authorization, Content-Type")
        self.end_headers()

    def _is_api_path(self):
        """判断是否为API请求"""
        for route in API_ROUTES:
            if self.path == route or self.path.startswith(route):
                return True
        return False

    def _handle(self):
        # API请求跳过认证(页面本身已有认证保护)
        if not self._is_api_path():
            if not check_auth(self):
                send_auth_required(self)
                return

        # API 代理
        if self._is_api_path():
            proxy_to_backend(self, self.api_target)
            return

        # 静态文件
        if self.path == "/" or self.path == "":
            path = "/index.html"
        else:
            path = self.path

        # 安全: 防止目录遍历
        safe_path = os.path.normpath(path).lstrip("/")
        filepath = os.path.join(WEBUI_DIR, safe_path)

        # 确保在 WEBUI_DIR 内
        if not os.path.realpath(filepath).startswith(os.path.realpath(WEBUI_DIR)):
            self.send_response(403)
            self.end_headers()
            self.wfile.write(b"Forbidden")
            return

        serve_static(self, filepath)

    def log_message(self, fmt, *args):
        # 简洁日志
        client = self.client_address[0]
        user = "auth" if check_auth(self) else "anon"
        print(f"[{user}] {client} {self.command} {self.path}")


def main():
    parser = argparse.ArgumentParser(description="M1 WebUI Auth Proxy")
    parser.add_argument("--port", type=int, default=8080, help="监听端口 (默认: 8080)")
    parser.add_argument("--api-target", default="http://localhost:8001",
                        help="后端 control_server 地址 (默认: http://localhost:8001)")
    parser.add_argument("--host", default="0.0.0.0", help="监听地址 (默认: 0.0.0.0)")
    parser.add_argument("--ssl-cert", help="SSL 证书 (.crt)")
    parser.add_argument("--ssl-key", help="SSL 私钥 (.key)")
    args = parser.parse_args()

    if not os.path.isdir(WEBUI_DIR):
        print(f"错误: webui 目录不存在: {WEBUI_DIR}")
        sys.exit(1)

    # 将 api_target 注入 handler
    handler = partial(AuthProxyHandler, args.api_target)

    server = ThreadingHTTPServer((args.host, args.port), handler)

    # SSL wrapping
    use_ssl = args.ssl_cert and args.ssl_key
    if use_ssl:
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.load_cert_chain(args.ssl_cert, args.ssl_key)
        server.socket = ctx.wrap_socket(server.socket, server_side=True)

    proto = "https" if use_ssl else "http"
    print(f" M1 WebUI Auth Proxy")
    print(f"   监听: {proto}://{args.host}:{args.port}")
    print(f"   后端: {args.api_target}")
    print(f"   认证: {AUTH_USER} / ********")
    print(f"   静态: {WEBUI_DIR}")

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n已停止")
        server.server_close()


if __name__ == "__main__":
    main()
