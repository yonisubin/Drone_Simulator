"""Builds the C++ firmware into the package. Everything else is in pyproject.toml."""

from glob import glob

from pybind11.setup_helpers import Pybind11Extension, build_ext
from setuptools import setup

setup(cmdclass={"build_ext": build_ext}, ext_modules=[Pybind11Extension(
    "dronesim.firmware._core", ["src/dronesim/firmware/bindings.cpp", *sorted(glob("firmware/*.cpp"))],
    include_dirs=["firmware"], depends=glob("firmware/*.hpp"), cxx_std=17)])
