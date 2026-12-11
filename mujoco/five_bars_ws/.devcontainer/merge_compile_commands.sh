#!/usr/bin/env bash
# Fusionne les build/<paquet>/compile_commands.json produits par colcon en un seul
# build/compile_commands.json, celui que lit l'extension C/C++ de VS Code.
# À relancer (raccourci : fb_compile_db) après avoir ajouté un paquet C++ ou un fichier source.
set -euo pipefail
cd "${1:-/ws}"
python3 - <<'EOF'
import glob, json
entries = []
for path in sorted(glob.glob("build/*/compile_commands.json")):
    with open(path) as f:
        entries += json.load(f)
with open("build/compile_commands.json", "w") as f:
    json.dump(entries, f, indent=1)
print(f"build/compile_commands.json : {len(entries)} fichiers source.")
EOF
