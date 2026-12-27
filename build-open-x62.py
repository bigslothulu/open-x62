"""Build Unified Open-X62 CAD Package (STEP + Watertight STLs) & All Embedded Bambu Lab P1S .3mf Projects."""

import importlib.util
from pathlib import Path
import sys

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parent


def _load(mod_key: str, filename: str):
    if mod_key in sys.modules:
        return sys.modules[mod_key]
    spec = importlib.util.spec_from_file_location(mod_key, ROOT / filename)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_key] = mod
    spec.loader.exec_module(mod)
    return mod


_params = _load("x62-params", "x62-params.py")
_cad = _load("x62-cad-core", "x62-cad-core.py")
_b3mf = _load("build-bambu-3mfs", "build-bambu-3mfs.py")

result, metrics, centered_parts = _cad.generate_unified_x62_package(
    _params.DONOR_HW, _params.UNIFIED_X62_PROFILE, ROOT
)
manifests_3mf = _b3mf.generate_all_bambu_p1s_3mfs(centered_parts, ROOT)
print("OPEN-X62-UNIFIED-METRICS:", metrics["volumes-cm3"])
print("BAMBU-P1S-3MFS:", [m["file"] for m in manifests_3mf])
