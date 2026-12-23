import sys
try:
    import json5 as hjson  # prefer json5 for Snitch cluster JSON5 configs
except ImportError:
    import hjson            # fall back to hjson for native Spatz configs
from pathlib import Path

if len(sys.argv) < 2:
    print("Usage: python script.py <config.hjson>")
    sys.exit(1)

# hw/ holds the cfg outputs; this script itself lives in util/ alongside the
# other generation/tooling scripts.
hw_dir = Path(__file__).parent.parent / "hw"

cfg_source_path = Path(sys.argv[1])
cfg_name = cfg_source_path.stem   # strip extension; apply_cfg.py appends .hjson

SPATZ_KEYS = ['mempool', 'vlen', 'n_fpu', 'n_ipu', 'spatz_fpu', 'spatz_nports',
              'double_bw', 'dual_vlsu', 'divsqrt_is_shared', 'buf_fpu', 'isa']

DEFAULT_SPATZ_CFG = {
    'mempool': False,
    'vlen': 512,
    'n_fpu': 4,
    'n_ipu': 1,
    'spatz_fpu': True,
    'spatz_nports': 4,
    'double_bw': False,
    'dual_vlsu': False,
    'divsqrt_is_shared': 1,
    'buf_fpu': 1,
    'isa': 'rv32imafd',
}

SHARED_PKG_KEYS = ['mempool', 'vlen', 'n_fpu', 'n_ipu', 'isa']


def validate_spatz_core(c, idx=None):
    prefix = f"core {idx}: " if idx is not None else ""
    if c['double_bw'] and c['dual_vlsu']:
        raise ValueError(f"{prefix}`double_bw` and `dual_vlsu` cannot both be enabled.")
    expected_nports = c['n_fpu'] * (2 if (c['double_bw'] or c['dual_vlsu']) else 1)
    if c['spatz_nports'] != expected_nports:
        raise ValueError(
            f"{prefix}`spatz_nports` ({c['spatz_nports']}) must equal {expected_nports}."
        )


with open(cfg_source_path, "r") as f:
    data = hjson.load(f)

# Three source shapes are supported:
# - per-core RVV list emitted by Snitch's spatz_cfg.json.tpl ('spatz_cores')
# - a Snitch/Spatz cluster cfg (e.g. spatz_cluster.*.hjson): Spatz params
#   sit directly under a top-level 'cluster' key, and the ISA string is
#   per-core under 'cluster.cores[0].isa'.
# - a native spatz_vpu cfg (e.g. spatz.default.dram.hjson): params already
#   sit directly under a top-level 'spatz' key, including a flat 'isa'.
if 'spatz_cores' in data:
    if not data['spatz_cores']:
        raise ValueError(f"'{cfg_source_path}' has empty `spatz_cores`.")
    per_core = []
    for idx, raw in enumerate(data['spatz_cores']):
        entry = DEFAULT_SPATZ_CFG.copy()
        entry.update({k: raw[k] for k in SPATZ_KEYS if k in raw})
        validate_spatz_core(entry, idx)
        per_core.append(entry)
    if any(c['double_bw'] for c in per_core) and any(c['dual_vlsu'] for c in per_core):
        raise ValueError("`double_bw` and `dual_vlsu` cannot be mixed across cores.")
    for idx, c in enumerate(per_core[1:], start=1):
        for k in SHARED_PKG_KEYS:
            if c[k] != per_core[0][k]:
                raise ValueError(
                    f"core {idx}: `{k}` ({c[k]}) disagrees with core 0 ({per_core[0][k]})."
                )
    # Package FP formats and ELEN must come from an FPU-enabled core. The
    # per-core SpatzEnableFpu parameter disables individual instances instead.
    merged = next((c.copy() for c in per_core if c['spatz_fpu']), per_core[0].copy())
    merged['double_bw'] = any(c['double_bw'] for c in per_core)
    merged['dual_vlsu'] = any(c['dual_vlsu'] for c in per_core)
    merged['spatz_nports'] = max(c['spatz_nports'] for c in per_core)
    spatz_cfg = {'spatz': merged}
else:
    cfg = data.get('cluster') or data.get('spatz')
    if not cfg:
        print(f"[import_cfg] Warning: '{cfg_source_path}' carries no (or an "
              f"empty) 'cluster'/'spatz' configuration; falling back to "
              f"defaults.", file=sys.stderr)
        cfg = DEFAULT_SPATZ_CFG

    # Cluster-generated configs can be partial (for example, they can provide
    # rvf/rvd without a native ISA string or divsqrt_is_shared). Preserve supplied
    # values, but fill omitted parameters from the documented native default.
    spatz_cfg = {'spatz': DEFAULT_SPATZ_CFG.copy()}
    spatz_cfg['spatz'].update({k: cfg[k] for k in SPATZ_KEYS if k in cfg})

    if 'isa' not in cfg:
        cores = cfg.get('cores')
        if cores and 'isa' in cores[0]:
            spatz_cfg['spatz']['isa'] = cores[0]['isa']
    validate_spatz_core(spatz_cfg['spatz'])

cfg_dest_path = hw_dir / 'cfg' / (cfg_name + '.hjson')
cfg_dest_path.parent.mkdir(parents=True, exist_ok=True)
with open(cfg_dest_path, "w") as f:
    hjson.dump(spatz_cfg, f)
