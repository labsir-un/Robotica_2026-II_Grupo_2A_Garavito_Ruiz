from glob import glob

from setuptools import find_packages, setup

nombre = "pincher_p2"

setup(
    name=nombre,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + nombre]),
        ("share/" + nombre, ["package.xml"]),
        ("share/" + nombre + "/launch", glob("launch/*.launch.py")),
        ("share/" + nombre + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="David Felipe Ruiz Reyes, Marbel Alexandra Garavito Cordero",
    maintainer_email="pendiente@unal.edu.co",
    description="Estación 2 con PhantomX Pincher X100",
    license="MIT",
    entry_points={"console_scripts": [
        "estacion = pincher_p2.nodo:main",
        "simulador_linea = pincher_p2.simulador_linea:main",
        "orden = pincher_p2.orden:main",
        "puente_epson = pincher_p2.puente_epson:main",
    ]},
)
