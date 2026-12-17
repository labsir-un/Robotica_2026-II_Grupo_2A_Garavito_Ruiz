"""Visor de la detección por HTTP (MJPEG): se abre en cualquier navegador, sin DDS ni Qt.

    http://localhost:8090/        página con la imagen
    http://localhost:8090/video   flujo MJPEG
"""
import http.server
import threading

PAGINA = (b"<!doctype html><meta charset=utf-8><title>Gestos</title>"
          b"<body style='margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center'>"
          b"<img src='/video' style='max-width:100%;max-height:96vh'><p>pincher_gestos</p></body>")


class VisorWeb:
    def __init__(self, puerto=8090, direccion="0.0.0.0"):
        self._cv = threading.Condition()
        self._jpg, self._n = None, 0
        visor = self

        class H(http.server.BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path.startswith("/video"):
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-cache")
                    self.end_headers()
                    visto = -1
                    try:
                        while not visor._cerrado:
                            with visor._cv:
                                if not visor._cv.wait_for(lambda: visor._n != visto, 2.0):
                                    continue
                                visto, jpg = visor._n, visor._jpg
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg)
                                             + jpg + b"\r\n")
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                else:
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.end_headers()
                    self.wfile.write(PAGINA)

        self._cerrado = False
        self.servidor = http.server.ThreadingHTTPServer((direccion, puerto), H)
        self.servidor.daemon_threads = True
        self.puerto = self.servidor.server_address[1]
        threading.Thread(target=self.servidor.serve_forever, daemon=True).start()

    def publicar(self, jpg: bytes):
        with self._cv:
            self._jpg, self._n = jpg, self._n + 1
            self._cv.notify_all()

    def cerrar(self):
        self._cerrado = True
        self.servidor.shutdown()
        self.servidor.server_close()
