"""Select a working Qt binding, without changing the user's installed packages.

Some local PySide builds incorrectly decrement None on void calls. Probe in a
separate process before loading any Qt library into the GUI process. Prefer
PySide6 when healthy; otherwise use an already-installed PyQt5 fallback.
"""
import importlib.util
import importlib.machinery
import os
import subprocess
import sys

def _pyside_healthy():
    if importlib.util.find_spec('PySide6') is None:return False
    probe="""import sys
from PySide6.QtGui import QPainterPath
p=QPainterPath()
for i in range(5): p.lineTo(1.,1.)
a=sys.getrefcount(None)
for i in range(50): p.lineTo(1.,1.)
b=sys.getrefcount(None)
print(a-b)
"""
    try:
        result=subprocess.run([sys.executable,'-c',probe],capture_output=True,text=True,timeout=10)
        return result.returncode==0 and int(result.stdout.strip())<25
    except (OSError,ValueError,subprocess.TimeoutExpired):return False

if _pyside_healthy():
    from PySide6 import QtCore as C, QtGui as G, QtWidgets as W, QtTest as T
    Signal=C.Signal;QT_BINDING='PySide6'
else:
    if importlib.util.find_spec('PyQt5') is None:
        # Ubuntu system package remains separate from venv site-packages.
        spec=importlib.machinery.PathFinder.find_spec('PyQt5',['/usr/lib/python3/dist-packages'])
        if spec is not None:
            module=importlib.util.module_from_spec(spec);sys.modules['PyQt5']=module;spec.loader.exec_module(module)
    try:
        from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W, QtTest as T
    except ImportError as e:
        raise RuntimeError('정상 동작하는 Qt 바인딩이 필요합니다. 현재 PySide6 런타임 검사 실패; 호환 PySide6 또는 PyQt5를 설치하세요.') from e
    Signal=C.pyqtSignal;QT_BINDING='PyQt5'
    if not hasattr(G,'QAction'):G.QAction=W.QAction
os.environ['QT_API']=QT_BINDING.lower()


def event_pos(event):
    return event.position().toPoint() if hasattr(event, 'position') else event.pos()


def spin(value, suffix=' m', minimum=-1000, maximum=1000, decimals=3, step=.1):
    widget = W.QDoubleSpinBox()
    widget.setRange(minimum, maximum)
    widget.setDecimals(decimals)
    widget.setSingleStep(step)
    widget.setSuffix(suffix)
    widget.setValue(value)
    widget.setKeyboardTracking(False)
    return widget


def button(text, callback, primary=False):
    widget = W.QPushButton(text)
    widget.setCursor(C.Qt.PointingHandCursor)
    if primary:
        widget.setProperty('primary', True)
    widget.clicked.connect(callback)
    return widget


STYLE = '''
QMainWindow, QDialog { background: #f3f6fa; }
QWidget { font-family: "Noto Sans CJK KR", "Noto Sans", sans-serif; font-size: 13px; color: #21334b; }
QLabel#brand { font-size: 22px; font-weight: 700; color: #132a45; }
QLabel#muted { color: #63758a; }
QFrame#card, QScrollArea, QTabWidget::pane { background: white; border: 1px solid #dce4ee; border-radius: 9px; }
QPushButton { background: white; border: 1px solid #d1dce8; border-radius: 6px; padding: 8px 11px; }
QPushButton:hover { background: #eaf2ff; border-color: #8db5f5; }
QPushButton:checked, QPushButton[primary="true"] { color: white; background: #2463da; border-color: #2463da; font-weight: 600; }
QPushButton:disabled { color: #91a0b3; background: #edf1f6; border-color: #e0e6ee; }
QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox { background: white; border: 1px solid #cbd7e5; border-radius: 5px; padding: 6px; min-height: 20px; }
QLineEdit:focus, QDoubleSpinBox:focus, QComboBox:focus { border-color: #2463da; }
QListWidget { background: white; border: none; outline: none; }
QListWidget::item { padding: 9px 5px; border-bottom: 1px solid #edf1f6; }
QListWidget::item:selected { color: #134baa; background: #eaf2ff; border-radius: 4px; }
QTabBar::tab { padding: 10px 14px; background: #edf2f8; }
QTabBar::tab:selected { background: white; color: #2463da; font-weight: 600; }
QHeaderView::section { background: #edf3fa; padding: 6px; border: none; }
QTableWidget { border: 1px solid #dce4ee; background: white; gridline-color: #e5ebf3; }
QGroupBox { font-weight: 600; border: 1px solid #dce4ee; border-radius: 7px; margin-top: 13px; padding: 12px; }
QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 4px; }
QToolTip { background: #162c47; color: white; padding: 6px; }
'''
