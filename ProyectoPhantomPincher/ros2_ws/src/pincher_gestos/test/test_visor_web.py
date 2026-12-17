import urllib.request

from pincher_gestos.visor_web import VisorWeb


def test_pagina_y_flujo_mjpeg():
    v = VisorWeb(0, "127.0.0.1")
    try:
        base = f"http://127.0.0.1:{v.puerto}"
        assert b"/video" in urllib.request.urlopen(base + "/", timeout=3).read()
        v.publicar(b"\xff\xd8falso-jpeg" + b"x" * 400 + b"\xff\xd9")
        r = urllib.request.urlopen(base + "/video", timeout=3)
        assert "multipart/x-mixed-replace" in r.headers["Content-Type"]
        assert b"falso-jpeg" in r.read(200)
        r.close()
    finally:
        v.cerrar()
