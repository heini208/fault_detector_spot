"""Qt application fixtures with explicit module and function lifetimes."""

import pytest
from PyQt5.QtWidgets import QApplication


@pytest.fixture(scope="module", autouse=True)
def application():
    return QApplication.instance() or QApplication([])


@pytest.fixture(scope="module")
def requested_application():
    return QApplication.instance() or QApplication([])


@pytest.fixture
def app():
    return QApplication.instance() or QApplication([])
