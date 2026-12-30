"""Builds the C++ firmware and physics into the package. Everything else is in pyproject.toml."""

from glob import glob

from pybind11.setup_helpers import Pybind11Extension, build_ext
from setuptools import setup


def core(package: str, sources: list[str], include_dirs: list[str]) -> Pybind11Extension:
    headers = [header for folder in include_dirs for header in glob(f"{folder}/*.hpp")]
    return Pybind11Extension(f"dronesim.{package}._core", [f"src/dronesim/{package}/bindings.cpp", *sorted(sources)],
                             include_dirs=include_dirs, depends=[*headers, "src/dronesim/numpy_vectors.hpp"], cxx_std=17)


setup(cmdclass={"build_ext": build_ext}, ext_modules=[
    core("firmware", glob("firmware/*.cpp"), ["firmware"]),
    core("physics", [*glob("physics/*.cpp"), "firmware/math3d.cpp"], ["physics", "firmware"]),
])
