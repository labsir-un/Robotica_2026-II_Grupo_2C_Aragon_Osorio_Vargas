#!/usr/bin/env bash
# Regenera diagrama.png de la Actividad 3 con Blender (sin ventana).
set -euo pipefail
AQUI="$(cd "$(dirname "$0")" && pwd)"
# Paquetes del workspace; phantomx_pincher_description viene del repo KIT_Phantom_X_Pincher_ROS2.
PAQUETES="${PAQUETES:-$AQUI/../../Lab5_PhantomX_codigo_base/src}"
DESC="$PAQUETES/phantomx_pincher_description"
URDF="$DESC/urdf/phantomx_pincher.urdf"
TMP="$(mktemp -d)"
mkdir -p "$TMP/dae"
for f in "$DESC"/meshes/visual/*.dae; do
  assimp export "$f" "$TMP/dae/$(basename "${f%.dae}").stl" -fstlb >/dev/null
done
blender -b -P "$AQUI/blender_diagrama.py" -- "$URDF" "$PAQUETES" "$TMP" | grep -E 'MARCO|EJES|Error' || true
python3 -I "$AQUI/componer.py" "$TMP" "$AQUI/diagrama.png"
rm -rf "$TMP"
echo "listo: $AQUI/diagrama.png"
