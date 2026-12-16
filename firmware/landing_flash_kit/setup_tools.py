#!/usr/bin/env python3
"""Create this PC's local venv. Installs tools only; never connects to the aircraft."""
from pathlib import Path
import os,subprocess,sys,venv
ROOT=Path(__file__).resolve().parent
if __name__=='__main__':
    if sys.version_info<(3,10):raise SystemExit('Python 3.10+ required')
    venv.EnvBuilder(with_pip=True).create(ROOT/'.venv')
    python=ROOT/'.venv'/('Scripts/python.exe' if os.name=='nt' else 'bin/python')
    subprocess.run([str(python),'-m','pip','install','-r',str(ROOT/'requirements.txt')],check=True)
    subprocess.run([str(python),str(ROOT/'flash_landing_a.py'),'--check'],check=True)
    print('Setup complete. Read README_KO.md before flashing.')
