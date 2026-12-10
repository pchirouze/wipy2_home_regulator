#!/bin/bash
# sync_wipy.sh : envoie flash/ du projet vers /flash de la WiPy
# Avant de lancer : déconnecter la carte dans Pymakr (un seul programme sur le port).

PORT=/dev/ttyUSB0
PY=~/.local/share/pipx/venvs/mpremote/bin/python

cd ~/Documents/HardwareSoftware/MicropythonWipy/wipy2_home_regulator || exit 1

# 0. safe boot (Ctrl+C puis Ctrl+F) : boot.py/main.py ne démarrent pas, le watchdog non plus
"$PY" - <<EOF
import serial, time
s = serial.Serial("$PORT", 115200)
s.write(b"\x03\x03")
time.sleep(0.5)
s.write(b"\x06")
time.sleep(0.5)
s.close()
EOF
sleep 2

# 1. crée les dossiers (sans erreur s'ils existent déjà)
find flash -type d ! -path '*__pycache__*' | while read -r d; do
    mpremote exec "
import os
try:
    os.mkdir('/$d')
except OSError:
    pass
" < /dev/null
done

# 2. copie les fichiers (sans le cache Python)
find flash -type f ! -path '*__pycache__*' ! -name '*.pyc' | while read -r f; do
    echo "-> $f"
    mpremote cp "$f" ":/$f" < /dev/null
done

# 3. redémarre normalement (le safe boot n'est pas persistant)
mpremote reset
