from glob import glob

from setuptools import find_packages, setup

nombre = "pincher_gestos"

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
    description="Órdenes de la estación 2 con gestos de la mano",
    license="MIT",
    entry_points={"console_scripts": [
        "gestos = pincher_gestos.nodo:main",
        "probar_imagen = pincher_gestos.probar_imagen:main",
    ]},
)
