#!/usr/bin/env bash
# Gazebo dünyasını ve canlı analiz panelini birlikte başlatır.
# Kullanım:  bash gazebo/baslat.sh            (tam akış S0 -> S5)
#            bash gazebo/baslat.sh --senaryo S1 --dongu
# Ek argümanlar canli_analiz.py'ye aktarılır.
set -e
KOK="$(cd "$(dirname "$0")/.." && pwd)"
export IGN_PARTITION=tez_demo GZ_PARTITION=tez_demo
# araç, taban ve doku modelleri (model://...) bu klasörden yüklenir
export IGN_GAZEBO_RESOURCE_PATH="$KOK/gazebo/models${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
export GZ_SIM_RESOURCE_PATH="$IGN_GAZEBO_RESOURCE_PATH"
DUNYA="$KOK/gazebo/worlds/tez_simulasyonu.sdf"

if command -v ign >/dev/null 2>&1; then GZ="ign gazebo"; else GZ="gz sim"; fi
echo ">> Gazebo başlatılıyor: $GZ -r $DUNYA --render-engine ogre"
$GZ -r "$DUNYA" --render-engine ogre &
GZ_PID=$!
trap 'kill $GZ_PID 2>/dev/null || true' EXIT

echo ">> Gazebo penceresinin açılması bekleniyor (15 s)..."
sleep 15
[ -f "$KOK/.venv/bin/activate" ] && source "$KOK/.venv/bin/activate"
python3 "$KOK/gazebo/canli_analiz.py" "$@"
