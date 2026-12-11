#!/usr/bin/env bash
# Select a scene for the next simulator launch. No motion or simulator restart.
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"
cd "${RBY1_DIR}"
RBY1_SCENE_PROFILE="${1:-}"
case "${RBY1_SCENE_PROFILE}" in
    tabletop) test -f vendor/rby1-sim-isaac/assets/research_environment/workcell.usd ;;
    pantry) "${RBY1_PYTHON}" -m tools.build_pantry_scene; chmod -R a+rX vendor/rby1-sim-isaac/assets/research_environment/pantry ;;
    *) echo 'Usage: bash scripts/select_scene.sh tabletop|pantry' >&2; exit 2 ;;
esac
"${RBY1_PYTHON}" - "${RBY1_SCENE_PROFILE}" <<'PY'
from pathlib import Path
import sys,json
p=Path('vendor/rby1-sim-isaac/assets/research_environment/selected_profile.json');p.write_text(json.dumps({'profile':sys.argv[1]}));p.with_name('enabled.json').write_text(json.dumps({'enabled':True}))
PY
echo "Selected ${RBY1_SCENE_PROFILE} for next simulator launch; controller modes unchanged."
