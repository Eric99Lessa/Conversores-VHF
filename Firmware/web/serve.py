"""
Serves the bench console (bench.html) on http://127.0.0.1:8000 and gives it Firmware/bench_data: the page lists and reads
the profiles and writes every run into results/bench|emulator/ there, with no folder to pick (a page opened from the
disk can only write to a folder the user picks).

    python3 Firmware/web/serve.py [--port 8000] [--data DIR] [--no-browser]

Only this machine can reach it (127.0.0.1). File API under /api/fs/<path in bench_data>:
    GET  ?list=1            entries of a folder: [{"name", "kind": "file" | "directory"}]
    GET  ?stat=1            {"size"} of a file
    GET  [?start=&end=]     a file's bytes (a range: start..end-1)
    PUT  ?mkdir=1           create a folder (results/ only)
    POST ?offset=N          write the body at byte N, creating the file (results/ only)
Reads: profiles/ and results/; writes: results/ only. Standard library only.
"""
import argparse
import json
import mimetypes
import os
import sys
import threading
import webbrowser
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlsplit

WEB = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.normpath(os.path.join(WEB, '..', 'bench_data'))
READ_ROOTS = ('profiles', 'results')
WRITE_ROOTS = ('results',)


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *a, **k):
        super().__init__(*a, directory=WEB, **k)

    def log_message(self, fmt, *args):  # quiet: refusals and server errors only (404: a new file's stat)
        if args and (str(args[1]) == '403' or str(args[1])[:1] == '5'):
            super().log_message(fmt, *args)

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')  # the page's files change while developing
        super().end_headers()

    # ── helpers ──────────────────────────────────────────────────────────────────────────────────────────────────────

    def _api(self):
        """(absolute path in DATA, top folder, query) of an /api/fs/ request, or None (answered)."""
        u = urlsplit(self.path)
        rel = unquote(u.path[len('/api/fs/'):]).strip('/')
        full = os.path.normpath(os.path.join(DATA, rel))
        if full != DATA and not full.startswith(DATA + os.sep):
            self._send(403, 'outside bench_data')
            return None
        top = rel.split('/')[0] if rel else ''
        return full, top, {k: v[0] for k, v in parse_qs(u.query).items()}

    def _send(self, code, body=b'', ctype='text/plain; charset=utf-8'):
        if isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    # ── requests ─────────────────────────────────────────────────────────────────────────────────────────────────────

    def do_GET(self):
        if self.path == '/':
            self.send_response(302)
            self.send_header('Location', '/bench.html')
            self.end_headers()
            return
        if self.path == '/api/ping':  # also asked by the page opened from the disk (origin null), to move here
            body = json.dumps({'data': DATA}).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            self.wfile.write(body)
            return
        if not self.path.startswith('/api/fs/'):
            return super().do_GET()
        r = self._api()
        if r is None:
            return
        full, top, q = r
        if top and top not in READ_ROOTS:
            return self._send(403, f'{top}/ is not readable')
        if 'list' in q:
            if not os.path.isdir(full):
                return self._send(404, 'no such folder')
            out = [{'name': n, 'kind': 'directory' if os.path.isdir(os.path.join(full, n)) else 'file'}
                   for n in sorted(os.listdir(full)) if not n.startswith('.') and (top or n in READ_ROOTS)]
            return self._send(200, json.dumps(out), 'application/json')
        if not os.path.isfile(full):
            return self._send(404, 'no such file')
        if 'stat' in q:
            return self._send(200, json.dumps({'size': os.path.getsize(full)}), 'application/json')
        with open(full, 'rb') as f:
            start = int(q.get('start', 0))
            f.seek(start)
            data = f.read(int(q['end']) - start if 'end' in q else -1)
        self._send(200, data, mimetypes.guess_type(full)[0] or 'application/octet-stream')

    def do_PUT(self):
        r = self._api() if self.path.startswith('/api/fs/') else None
        if r is None:
            return self._send(404) if not self.path.startswith('/api/fs/') else None
        full, top, q = r
        if top not in WRITE_ROOTS or 'mkdir' not in q:
            return self._send(403, 'folders are created under results/ only')
        os.makedirs(full, exist_ok=True)
        self._send(200, 'ok')

    def do_POST(self):
        r = self._api() if self.path.startswith('/api/fs/') else None
        if r is None:
            return self._send(404) if not self.path.startswith('/api/fs/') else None
        full, top, q = r
        if top not in WRITE_ROOTS or os.path.isdir(full):
            return self._send(403, 'files are written under results/ only')
        body = self.rfile.read(int(self.headers.get('Content-Length', 0)))
        os.makedirs(os.path.dirname(full), exist_ok=True)
        with open(full, 'r+b' if os.path.exists(full) else 'wb') as f:
            f.seek(int(q.get('offset', 0)))
            f.write(body)
        self._send(200, 'ok')


def main():
    global DATA
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--port', type=int, default=8000)
    ap.add_argument('--data', default=DATA, help='the bench data folder (default Firmware/bench_data)')
    ap.add_argument('--no-browser', action='store_true')
    a = ap.parse_args()
    DATA = os.path.normpath(os.path.abspath(a.data))
    for d in ('profiles', 'results/bench', 'results/emulator'):
        os.makedirs(os.path.join(DATA, d), exist_ok=True)
    srv = ThreadingHTTPServer(('127.0.0.1', a.port), Handler)
    url = f'http://127.0.0.1:{a.port}/bench.html'
    print(f'Bench console: {url}  (runs and profiles in {DATA}; Ctrl+C stops)')
    if not a.no_browser:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    srv.server_close()
    sys.exit(0)


if __name__ == '__main__':
    main()
