import pytest

from pincher_gestos.fuentes import Fuente, tipo_de_fuente

cv2 = pytest.importorskip("cv2")


def test_tipo_de_fuente():
    assert tipo_de_fuente("0") == "camara"
    assert tipo_de_fuente("http://192.168.0.5:8080/video") == "url"
    assert tipo_de_fuente("rtsp://x/y") == "url"
    assert tipo_de_fuente("mano.JPG") == "imagen"
    assert tipo_de_fuente("prueba.mp4") == "video"


def test_imagen_fija(tmp_path):
    import numpy as np
    ruta = tmp_path / "a.png"
    cv2.imwrite(str(ruta), np.zeros((48, 64, 3), np.uint8))
    f = Fuente(str(ruta))
    assert f.leer().shape == (48, 64, 3) and f.leer() is not None


def test_video_con_bucle(tmp_path):
    import numpy as np
    ruta = tmp_path / "v.avi"
    w = cv2.VideoWriter(str(ruta), cv2.VideoWriter_fourcc(*"MJPG"), 10, (64, 48))
    for _ in range(3):
        w.write(np.zeros((48, 64, 3), np.uint8))
    w.release()
    f = Fuente(str(ruta))
    assert all(f.leer() is not None for _ in range(8))     # da la vuelta
    f.cerrar()


def test_errores_claros(tmp_path):
    with pytest.raises(RuntimeError, match="no existe el video"):
        Fuente(str(tmp_path / "nada.mp4"))
    with pytest.raises(RuntimeError, match="no se pudo leer la imagen"):
        Fuente(str(tmp_path / "nada.png"))


def _servidor_mjpeg(fps=30):
    """Servidor MJPEG local (lo que hace una app de cámara IP): devuelve (servidor, url)."""
    import http.server
    import threading
    import time

    import numpy as np

    class H(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            n = 0
            try:
                while True:
                    img = np.full((48, 64, 3), n % 250, np.uint8)
                    jpg = cv2.imencode(".jpg", img)[1].tobytes()
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg) + jpg + b"\r\n")
                    n += 1
                    time.sleep(1.0 / fps)
            except (BrokenPipeError, ConnectionResetError):
                pass

    srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, f"http://127.0.0.1:{srv.server_address[1]}/video"


def test_url_mjpeg_entrega_siempre_el_ultimo_fotograma():
    import time
    srv, url = _servidor_mjpeg()
    try:
        try:
            f = Fuente(url)
        except RuntimeError:
            pytest.skip("este OpenCV no abre flujos MJPEG por HTTP")
        time.sleep(1.0)
        a = f.leer()
        assert a is not None and a.shape == (48, 64, 3)
        time.sleep(0.6)                      # el detector "tarda": no se acumulan fotogramas viejos
        b = f.leer()
        assert b is not None and int(b[0, 0, 0]) != int(a[0, 0, 0])
        f.cerrar()
    finally:
        srv.shutdown()


def test_un_fotograma_viejo_se_descarta():
    import time
    srv, url = _servidor_mjpeg()
    try:
        try:
            f = Fuente(url, caduca_s=0.5)
        except RuntimeError:
            pytest.skip("este OpenCV no abre flujos MJPEG por HTTP")
        time.sleep(0.8)
        assert f.leer() is not None
        f._activo = False                      # se "corta" el flujo: el hilo deja de renovar el fotograma
        time.sleep(0.8)
        assert f.leer() is None
        f.cerrar()
    finally:
        srv.shutdown()


def test_esperar_nuevo_entrega_cada_fotograma_una_sola_vez():
    import time
    srv, url = _servidor_mjpeg(fps=20)
    try:
        try:
            f = Fuente(url)
        except RuntimeError:
            pytest.skip("este OpenCV no abre flujos MJPEG por HTTP")
        time.sleep(0.5)
        t0, n = time.monotonic(), 0
        while time.monotonic() - t0 < 1.0:
            if f.esperar_nuevo(0.5) is not None:
                n += 1
        assert 8 <= n <= 25                    # sigue el ritmo de la fuente (~20 fps), sin repetir fotogramas
        assert f.fps > 5
        f.cerrar()
    finally:
        srv.shutdown()


def test_esperar_nuevo_con_video_o_imagen_devuelve_de_inmediato(tmp_path):
    import numpy as np
    ruta = tmp_path / "a.png"
    cv2.imwrite(str(ruta), np.zeros((48, 64, 3), np.uint8))
    assert Fuente(str(ruta)).esperar_nuevo(0.1).shape == (48, 64, 3)
