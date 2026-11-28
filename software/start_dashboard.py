import http.server
import socketserver
import webbrowser
import threading
import os
import sys

PORT = 8000
DIRECTORY = os.path.dirname(os.path.abspath(__file__))

class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=DIRECTORY, **kwargs)

def open_browser():
    url = f"http://localhost:{PORT}/dashboard.html"
    print(f"\n[DASHBOARD] Opening in browser: {url}")
    webbrowser.open(url)

if __name__ == "__main__":
    os.chdir(DIRECTORY)
    # Allow port reuse so restarting doesn't fail
    socketserver.TCPServer.allow_reuse_address = True
    with socketserver.TCPServer(("", PORT), Handler) as httpd:
        print("=" * 60)
        print("  IEEE ROVER TELEMETRY DASHBOARD SERVER (SECURE LOCALHOST)")
        print("=" * 60)
        print(f"  Local URL : http://localhost:{PORT}/dashboard.html")
        print("  Web Serial API : ENABLED (Chrome/Edge USB Direct Connection)")
        print("  Press Ctrl+C to stop the server.")
        print("=" * 60)
        threading.Timer(0.8, open_browser).start()
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print("\n[DASHBOARD] Server stopped.")
            sys.exit(0)
