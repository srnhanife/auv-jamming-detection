#!/usr/bin/env bash
# Ubuntu için bir kerelik kurulum: Python sanal ortamı ve tez bağımlılıkları.
# Gazebo (Ignition Fortress) zaten kuruluysa yalnızca bunu çalıştırmak yeterlidir.
set -e
KOK="$(cd "$(dirname "$0")/.." && pwd)"
sudo apt-get update
sudo apt-get install -y python3-venv python3-tk
python3 -m venv "$KOK/.venv"
source "$KOK/.venv/bin/activate"
pip install --upgrade pip
pip install -r "$KOK/requirements.txt" joblib
echo "Kurulum tamam. Başlatmak için:  bash gazebo/baslat.sh"
