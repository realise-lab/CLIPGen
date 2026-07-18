"""
gen_lef.py — LEF macro generator for the link IP.

Emits the physical abstract(s) for the D2D link IP (LEF 5.6 text,
OpenROAD/ODB todo), packaging-mode aware:

  cfg.layout.link_ip_style == "unified"   (default)
      link_ip.lef — ONE bidirectional macro covering the whole bump-map grid.
      Pins: IN_i / OUT_i (core side), TXPAD_i / RXPAD_i (bumps), VDD*/VSS*,
      plus physical-only auxiliary pads (sideband/clock) named by their
      faithful UCIe labels from the bump map.

  cfg.layout.link_ip_style == "separated"
      txip.lef + rxip.lef — two macros, each covering its half of the grid
      (split_col), with IN_i|OUT_i + PAD_i naming.

Bump-map geometry is the STAGGERED (hex) array of the UCIe maps:
column pitch dx = P/2, row pitch dy = P*sqrt(3)/2, so diagonal neighbours sit
exactly one bump pitch P apart.  Block dims and pad centres come from
area.py's hex helpers (single source of truth).
"""

import os
from typing import Dict, List, Optional, Tuple

import area as area_mod

# ---------------------------------------------------------------------------
# Layer / unit defaults keyed by cfg.process.node
# ---------------------------------------------------------------------------
# (signal_layer, pad_layer, power_layer, obs_layers, lef_units)
# Layer names MUST match the tech LEF (Innovus IMPLF-53 otherwise).
# FreePDK45 (gscl45nm.lef) names its routing layers metal1..metal10.
_PROCESS_DEFAULTS = {
    "freepdk45": ("metal1", "metal10", "metal9",
                  ["metal1","metal2","metal3","metal4","metal5",
                   "metal6","metal7","metal8","metal9","metal10"], 2000),
    "default": ("M1", "M9", "M8",
                ["M1","M2","M3","M4","M5","M6","M7","M8","M9"], 2000),
}

# ---------------------------------------------------------------------------
# Bump / pad sizing rules — mirrored from area.py; keep the two in sync.
# ---------------------------------------------------------------------------

_HYBRID_BONDING_THRESHOLD_UM: float = 10.0   # pitch below which hybrid model applies

# Hybrid bonding (P < 10 µm): lithography-limited, δ = 0 (pad = bump)
_HYBRID_BONDING_RULES = {
    "g_bump_frac": 0.20,
    "g_pad_frac":  0.15,
    "delta_um":    0.0,
}

# Cu pillar / C4 regime (P ≥ 10 µm): assembly-process-limited floors
_BUMP_PAD_RULES = {
    "silicon": {
        "g_bump_frac": 0.10, "g_bump_min_um": 1.0,
        "g_pad_frac":  0.05, "g_pad_min_um":  0.5,
        "delta_frac":  0.03, "delta_min_um":  0.3, "delta_max_um": 5.0,
    },
    "organic": {
        "g_bump_frac": 0.25, "g_bump_min_um": 30.0,
        "g_pad_frac":  0.15, "g_pad_min_um":  15.0,
        "delta_frac":  0.10, "delta_min_um":   5.0, "delta_max_um": 25.0,
    },
    "default": {
        "g_bump_frac": 0.10, "g_bump_min_um": 1.0,
        "g_pad_frac":  0.05, "g_pad_min_um":  0.5,
        "delta_frac":  0.03, "delta_min_um":  0.3, "delta_max_um": 5.0,
    },
}

# Remaining physical layout constants
_METAL_SPACING_UM  = 0.20   # minimum metal spacing (65nm-class M1/M2 design rules)
_METAL_TRACK_UM    = 0.20   # minimum metal track width
_NWELL_PWELL_GAP   = 0.60   # nwell-to-pwell isolation band width (um)

# Manufacturing grid (um) for snapping emitted coordinates; 0.0 disables it.
# Set from the tech LEF's MANUFACTURINGGRID at the top of generate().
_ACTIVE_GRID = 0.0


# ---------------------------------------------------------------------------
# Tech-LEF reader — derive layer names / units / grid / metal geometry from a
# real technology LEF (e.g. FreePDK45 gscl45nm.lef) instead of hardcoding them,
# so the generated abstract always matches the PDK the block is placed in.
#
# Deliberately small and line-based (no OpenROAD / ODB dependency); it reads
# only what the macro generator and the area model need:
#   * DATABASE MICRONS   -> LEF units
#   * MANUFACTURINGGRID  -> coordinate snap grid
#   * routing layer stack (file order = bottom..top): name/direction/width/
#     spacing/pitch
# A bare "LAYER <name>" line opens a layer definition; the "LAYER <name> ;"
# references inside VIA/VIARULE blocks and the top-level SPACING SAMENET block
# are ignored because they never match that bare form.
#
# NOTE: this is the single place that reads the tech LEF; area.py reuses it via
# a lazy `import gen_lef` (gen_lef already imports area, so keeping the reader
# here avoids a circular top-level import).
# ---------------------------------------------------------------------------

def _first_float(tokens: List[str]) -> Optional[float]:
    """First parseable float in *tokens* after the leading keyword."""
    for t in tokens[1:]:
        try:
            return float(t)
        except ValueError:
            continue
    return None


def _read_tech_lef(path: str):
    """
    Parse *path*; return (db_units:int, mfg_grid:float, routing_layers:list).

    routing_layers is ordered bottom..top; each entry is a dict with keys
    name / direction / width / spacing / pitch.  Raises FileNotFoundError if the
    file is missing and ValueError if it holds no routing layers, so callers can
    fall back to the hardcoded _PROCESS_DEFAULTS.
    """
    db_units: Optional[int] = None
    mfg_grid: float = 0.0
    layers: List[dict] = []
    cur: Optional[dict] = None
    cur_routing = False
    in_layer = False

    with open(path) as fh:
        for raw in fh:
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            kw = parts[0]

            if kw == "DATABASE" and len(parts) >= 3 and parts[1] == "MICRONS":
                try:
                    db_units = int(float(parts[2]))
                except ValueError:
                    pass
                continue
            if kw == "MANUFACTURINGGRID":
                g = _first_float(parts)
                if g is not None:
                    mfg_grid = g
                continue

            # Bare "LAYER <name>" opens a definition; "LAYER <name> ;" (a VIA
            # reference) has a trailing ';' and is skipped.
            if kw == "LAYER" and len(parts) == 2 and not line.endswith(";"):
                cur = {"name": parts[1], "direction": None,
                       "width": None, "spacing": None, "pitch": None}
                cur_routing = False
                in_layer = True
                continue
            if kw == "END" and in_layer:
                if cur is not None and cur_routing:
                    layers.append(cur)
                cur, cur_routing, in_layer = None, False, False
                continue

            if in_layer and cur is not None:
                if kw == "TYPE" and len(parts) >= 2:
                    cur_routing = (parts[1] == "ROUTING")
                elif kw == "DIRECTION" and len(parts) >= 2:
                    cur["direction"] = parts[1]
                elif kw == "WIDTH":
                    cur["width"] = _first_float(parts)
                elif kw == "SPACING":
                    cur["spacing"] = _first_float(parts)
                elif kw == "PITCH":
                    cur["pitch"] = _first_float(parts)

    if db_units is None:
        db_units = 2000   # LEF-conventional default
    if not layers:
        raise ValueError(f"no routing layers found in {path}")
    return db_units, mfg_grid, layers


def _resolve_tech_layers(path: str):
    """
    Derive the generator's layer roles from the tech LEF at *path*.

    Returns (signal_layer, pad_layer, power_layer, obs_layers, lef_units,
             mfg_grid, metal_track_um, metal_spacing_um):
      signal = lowest routing layer  (core-side pins)
      pad    = topmost routing layer (bump / RDL landing)
      power  = one below the top     (straps); == pad if only one layer exists
      obs    = full contiguous routing stack, bottom..top
      metal_track_um / metal_spacing_um : WIDTH / SPACING of the signal layer
                                          (fall back to module constants if absent)
    Raises on any parse failure.
    """
    units, grid, layers = _read_tech_lef(path)
    names = [ly["name"] for ly in layers]
    signal = names[0]
    pad = names[-1]
    power = names[-2] if len(names) >= 2 else names[-1]
    track = layers[0]["width"] or _METAL_TRACK_UM
    spacing = layers[0]["spacing"] or _METAL_SPACING_UM
    return signal, pad, power, names, units, grid, track, spacing


# ---------------------------------------------------------------------------
# Physical dimension model
# ---------------------------------------------------------------------------

def _normalize_pkg_type(pkg_type: str) -> str:
    """Map cfg.link.pkg_type string to a _BUMP_PAD_RULES key."""
    t = pkg_type.lower()
    if any(s in t for s in ("silicon", "interposer")):
        return "silicon"
    if any(s in t for s in ("organic", "pkg_organic")):
        return "organic"
    return "default"


def _compute_bump_and_pad(
    bump_pitch_um:             float,
    bump_diam_scale:           float,
    pkg_type_key:              str,
    bump_diameter_um_override: Optional[float] = None,
) -> Tuple[float, float]:
    """
    Return (bump_diam_um, pad_diam_um) — both circular diameters.

    Mirrors area.compute_bump_and_pad(); see area.py Section 1 for full derivation.
    LEF PIN rects use the diameter as side length (bounding square of the circle).

    Two regimes:
      P < 10 µm : hybrid bonding — pad_diam = bump_diam (δ = 0)
      P ≥ 10 µm : Cu pillar / C4 — pad_diam = bump_diam − 2δ
    """
    P = float(bump_pitch_um)
    d_bump = (
        float(bump_diameter_um_override)
        if bump_diameter_um_override is not None
        else bump_diam_scale * P
    )

    if P < _HYBRID_BONDING_THRESHOLD_UM:
        g_bump = _HYBRID_BONDING_RULES["g_bump_frac"] * P
        g_pad  = _HYBRID_BONDING_RULES["g_pad_frac"]  * P
        d_bump = min(d_bump, P - g_bump)
        d_bump = max(d_bump, 0.1)
        d_pad  = min(d_bump, P - g_pad)
    else:
        rules  = _BUMP_PAD_RULES.get(pkg_type_key, _BUMP_PAD_RULES["default"])
        g_bump = max(rules["g_bump_min_um"], rules["g_bump_frac"] * P)
        g_pad  = max(rules["g_pad_min_um"],  rules["g_pad_frac"]  * P)
        delta  = min(rules["delta_max_um"],
                     max(rules["delta_min_um"], rules["delta_frac"] * P))
        d_bump = min(d_bump, P - g_bump)
        d_bump = max(d_bump, 1.0)
        d_pad  = d_bump - 2.0 * delta
        d_pad  = min(d_pad, P - g_pad)
        d_pad  = max(d_pad, d_bump * 0.5)

    return round(d_bump, 3), round(d_pad, 3)


def _compute_strap_h(bump_pitch_um: float) -> float:
    """VDD / VSS strap height, scaled to bump pitch (linear layout only)."""
    return round(min(1.50, max(0.10, bump_pitch_um * 0.15)), 3)


def _compute_pin_dims(bump_pitch_um: float) -> Tuple[float, float]:
    """Core-side signal pin (width_um, height_um), scaled to bump pitch."""
    dim = round(min(0.50, max(0.18, bump_pitch_um * 0.05)), 3)
    return dim, dim


def _estimate_dimensions(
    lane_count:      int,
    bump_pitch_um:   float,
    bump_diam:       float,
    pad_diam:        float,
    stage_sizes:     List[Tuple[float, float]],   # [(w_n, w_p), ...] for all stages, 1 lane
    l_um:            float,
    n_signal_tracks: int,
    metal_spacing_um: float = _METAL_SPACING_UM,   # from tech LEF when available
    metal_track_um:   float = _METAL_TRACK_UM,
) -> Tuple[float, float]:
    """
    Estimate physical bounding box (width_um, height_um) for one directional
    block (fallback when no area_result is supplied); same area components as
    area.py.
    """
    lane_width = bump_pitch_um
    strap_h    = _compute_strap_h(bump_pitch_um)
    pin_w, pin_h = _compute_pin_dims(bump_pitch_um)

    # Active transistor area per lane (all stages)
    active_area = sum((wn + wp) * l_um for wn, wp in stage_sizes)

    # ESD / bump pad area per lane — bump body footprint (matches area.py model)
    esd_area = bump_diam * max(bump_diam, 5.0)

    # Routing overhead: signal tracks + 2 power tracks
    n_tracks     = n_signal_tracks + 2
    routing_area = n_tracks * (metal_spacing_um + metal_track_um) * lane_width

    # nwell / pwell isolation bands
    isolation_area = 2.0 * _NWELL_PWELL_GAP * lane_width

    # Active height
    active_h = (active_area + esd_area + routing_area + isolation_area) / lane_width

    # Overhead for pin access bands
    pin_overhead = (pin_h + 0.20
                    + strap_h + 0.50
                    + strap_h + 0.50
                    + pad_diam)

    height = round(max(active_h + pin_overhead, pin_overhead * 2.0), 3)
    width  = round(lane_count * bump_pitch_um, 3)
    return width, height


# ---------------------------------------------------------------------------
# LEF text helpers
# ---------------------------------------------------------------------------

def _f(v: float) -> str:
    """
    Format a coordinate in microns.

    When a manufacturing grid is active (set from the tech LEF), snap the value
    onto it and print 4 decimals (enough to represent a 0.0025 um grid exactly);
    otherwise fall back to the legacy 3-decimal format.
    """
    g = _ACTIVE_GRID
    if g and g > 0.0:
        return f"{round(v / g) * g:.4f}"
    return f"{v:.3f}"


def _pin_lef(name: str, direction: str, use: str,
             layer: str, x1: float, y1: float, x2: float, y2: float) -> List[str]:
    return [
        f"  PIN {name}",
        f"    DIRECTION {direction} ;",
        f"    USE {use} ;",
        f"    PORT",
        f"      LAYER {layer} ;",
        f"        RECT {_f(x1)} {_f(y1)} {_f(x2)} {_f(y2)} ;",
        f"    END",
        f"  END {name}",
        "",
    ]


def _sanitize_pin_name(label: str) -> str:
    """Make a bump-map label safe as a LEF pin name."""
    return "".join(ch if (ch.isalnum() or ch == "_") else "_" for ch in label)


def _dedup_aux_names(raw: List[str]) -> List[str]:
    """
    Resolve auxiliary pad pin names:
      - empty label → AUX_{k} (running index over unlabeled cells)
      - duplicate labels → first keeps the name, later ones get _1, _2, ...
    """
    seen: Dict[str, int] = {}
    out: List[str] = []
    n_unnamed = 0
    for lab in raw:
        if not lab:
            out.append(f"AUX_{n_unnamed}")
            n_unnamed += 1
            continue
        name = _sanitize_pin_name(lab)
        if name in seen:
            seen[name] += 1
            out.append(f"{name}_{seen[name]}")
        else:
            seen[name] = 0
            out.append(name)
    return out


# ---------------------------------------------------------------------------
# Generic MACRO builder
# ---------------------------------------------------------------------------

def _build_macro(
    macro_name:   str,
    width_um:     float,
    height_um:    float,
    signal_layer: str,
    pad_layer:    str,
    obs_layers:   List[str],
    sig_pins:     List[Tuple[str, str, float]],          # (name, DIRECTION, cx) bottom edge
    bump_pads:    List[Tuple[str, str, float, float]],   # (name, USE, cx, cy)
    pad_diam:     float,
    bump_pitch:   float,
) -> str:
    """
    Emit one LEF MACRO.

    sig_pins  : core-side pins, small rects on signal_layer at y=0.
    bump_pads : bump landing pads, pad_diam × pad_diam rects on pad_layer,
                centred at (cx, cy).  USE is SIGNAL / POWER / GROUND.
    A full-area OBS is emitted on every routing layer EXCEPT an access notch
    along the bottom edge on the signal layer and the layer above it: OBS
    does NOT cut pin access windows (a same-layer blockage over a PIN makes
    every router connection DRC against the macro), so the band holding the
    core-side pins must stay clear for the landing wire + via enclosure.
    """
    pad_half = pad_diam / 2.0
    pin_w, pin_h = _compute_pin_dims(bump_pitch)

    L: List[str] = []
    L.append(f"MACRO {macro_name}")
    L.append(f"  CLASS BLOCK ;")
    L.append(f"  ORIGIN 0.000 0.000 ;")
    L.append(f"  SIZE {_f(width_um)} BY {_f(height_um)} ;")
    L.append(f"  SYMMETRY X Y ;")
    L.append("")

    # ---- core-side signal pins (bottom edge) ----
    for name, direction, cx in sig_pins:
        x1 = cx - pin_w / 2.0
        x2 = cx + pin_w / 2.0
        L.extend(_pin_lef(name, direction, "SIGNAL",
                          signal_layer, x1, 0.0, x2, pin_h))

    # ---- bump pads ----
    for name, use, cx, cy in bump_pads:
        direction = "INOUT"
        L.extend(_pin_lef(name, direction, use, pad_layer,
                          cx - pad_half, cy - pad_half,
                          cx + pad_half, cy + pad_half))

    # ---- obstructions: full area, with a pin-access notch at the bottom ----
    notch = (pin_h + 0.5) if sig_pins else 0.0
    try:
        k = obs_layers.index(signal_layer)
        notched = set(obs_layers[k:k + 2])   # pin layer + the via-landing layer
    except ValueError:
        notched = {signal_layer}
    L.append(f"  OBS")
    for layer in obs_layers:
        y0 = notch if layer in notched else 0.0
        L.append(f"    LAYER {layer} ;")
        L.append(f"      RECT 0.000 {_f(y0)} {_f(width_um)} {_f(height_um)} ;")
    L.append(f"  END")
    L.append("")
    L.append(f"END {macro_name}")
    L.append("")
    return "\n".join(L)


# ---------------------------------------------------------------------------
# Bump-map → pin lists
# ---------------------------------------------------------------------------

def _bumpmap_pads(
    bm,                      # area.BumpMap
    col_range:  Tuple[int, int],   # [c0, c1) grid columns owned by this macro
    bump_pitch: float,
    bump_diam:  float,
    keepout:    float,
    row_h:      float,
    block_h:    float,
    tx_name:    str,               # pin prefix for 'tx' tokens (e.g. "TXPAD" / "PAD")
    rx_name:    str,               # pin prefix for 'rx' tokens (e.g. "RXPAD" / "PAD")
) -> Tuple[List[Tuple[str, str, float, float]], List[float], List[float]]:
    """
    Walk the bump-map grid (row-major) over col_range and return
    (bump_pads, tx_cx_list, rx_cx_list):
      bump_pads  : (pin_name, USE, cx, cy) in macro-local coordinates
      tx_cx_list : x-centres of the 'tx' pads (for anchoring core-side pins)
      rx_cx_list : x-centres of the 'rx' pads
    """
    c0, c1 = col_range
    pads: List[Tuple[str, str, float, float]] = []
    tx_cx: List[float] = []
    rx_cx: List[float] = []
    n_tx = n_rx = n_vdd = n_vss = 0
    aux_labels: List[str] = []
    aux_pos:    List[Tuple[float, float]] = []

    for r in range(bm.rows):
        for c in range(c0, c1):
            tok = bm.grid[r][c]
            if tok in ("-", "."):
                continue
            cx, cy = area_mod.hex_bump_center(
                r, c - c0, bump_pitch, bump_diam, keepout, block_h, row_h)
            if tok == "tx":
                pads.append((f"{tx_name}_{n_tx}", "SIGNAL", cx, cy))
                tx_cx.append(cx)
                n_tx += 1
            elif tok == "rx":
                pads.append((f"{rx_name}_{n_rx}", "SIGNAL", cx, cy))
                rx_cx.append(cx)
                n_rx += 1
            elif tok == "vdd":
                pads.append(("VDD" if n_vdd == 0 else f"VDD{n_vdd}",
                             "POWER", cx, cy))
                n_vdd += 1
            elif tok == "vss":
                pads.append(("VSS" if n_vss == 0 else f"VSS{n_vss}",
                             "GROUND", cx, cy))
                n_vss += 1
            else:  # auxiliary (sideband / clock) — physical-only pad
                lab = bm.labels[r][c] if bm.labels else ""
                aux_labels.append(lab)
                aux_pos.append((cx, cy))

    for name, (cx, cy) in zip(_dedup_aux_names(aux_labels), aux_pos):
        pads.append((name, "SIGNAL", cx, cy))

    return pads, tx_cx, rx_cx


def _spread_sig_pins(names_dirs: List[Tuple[str, str]],
                     x_lo: float, x_hi: float) -> List[Tuple[str, str, float]]:
    """Evenly spread core-side pins along [x_lo, x_hi] on the bottom edge."""
    n = len(names_dirs)
    if n == 0:
        return []
    step = (x_hi - x_lo) / n
    return [(nm, d, x_lo + (i + 0.5) * step)
            for i, (nm, d) in enumerate(names_dirs)]


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

def generate(cfg, metrics, tx_result, rx_result, run_dir: str,
             area_result=None) -> None:
    """
    Write the link IP LEF abstract(s) into <run_dir>/link_library/.

      unified   → link_ip.lef            (one bidirectional macro)
      separated → txip.lef + rxip.lef    (one macro per direction)

    area_result (area.AreaResult) supplies block dims + staggered-grid
    geometry when the bump map is enabled; otherwise a linear layout is used.
    """
    lk  = cfg.link
    tx  = cfg.transistor
    ch  = cfg.channel

    lay   = getattr(cfg, "layout", None)
    style = getattr(lay, "link_ip_style", "unified") if lay is not None else "unified"

    # ---- Resolve layer names / units / grid from the tech LEF ----
    # Preferred: derive everything from cfg.process.tech_lef_path so the abstract
    # matches the PDK exactly.  Fall back to the hardcoded per-node defaults (with
    # a warning) when no path is set or the file cannot be parsed.
    global _ACTIVE_GRID
    node_key = cfg.process.node.lower()
    tech_lef_path = getattr(cfg.process, "tech_lef_path", None)
    metal_track_um   = _METAL_TRACK_UM
    metal_spacing_um = _METAL_SPACING_UM
    _ACTIVE_GRID = 0.0
    if tech_lef_path:
        try:
            (signal_layer, pad_layer, power_layer, obs_layers, lef_units,
             _ACTIVE_GRID, metal_track_um, metal_spacing_um) = \
                _resolve_tech_layers(tech_lef_path)
            print(f"  [gen_lef] tech LEF  : {tech_lef_path}")
            print(f"  [gen_lef] layers    : signal={signal_layer} "
                  f"power={power_layer} pad={pad_layer}  "
                  f"({len(obs_layers)} routing layers, units={lef_units}, "
                  f"grid={_ACTIVE_GRID})")
        except Exception as e:
            signal_layer, pad_layer, power_layer, obs_layers, lef_units = (
                _PROCESS_DEFAULTS.get(node_key, _PROCESS_DEFAULTS["default"])
            )
            _ACTIVE_GRID = 0.0
            print(f"  [gen_lef] WARNING   : could not read tech LEF "
                  f"'{tech_lef_path}' ({e}); using hardcoded {node_key!r} "
                  f"layer defaults")
    else:
        signal_layer, pad_layer, power_layer, obs_layers, lef_units = (
            _PROCESS_DEFAULTS.get(node_key, _PROCESS_DEFAULTS["default"])
        )

    # ---- Resolve bump diameter and metal landing-pad size ----
    pkg_key = _normalize_pkg_type(lk.pkg_type)
    bump_diam, pad_diam = _compute_bump_and_pad(
        bump_pitch_um             = lk.bump_pitch_um,
        bump_diam_scale           = ch.bump_diameter_scale,
        pkg_type_key              = pkg_key,
        bump_diameter_um_override = ch.bump_diameter_um,
    )
    bump_pitch = float(lk.bump_pitch_um)
    N = int(lk.lane_count)

    # ---- Build macro descriptions per mode ----
    macros: List[str] = []
    sizes:  Dict[str, Tuple[float, float]] = {}

    bm_on = (area_result is not None and area_result.bump_map_enabled)

    if bm_on:
        bm      = area_result.bump_map
        keepout = area_result.edge_keepout_um
        row_h   = area_result.row_h_um
        sc      = bm.split_col

        if style == "unified":
            W = area_result.link_block_width_um
            H = area_result.link_block_height_um
            pads, tx_cx, rx_cx = _bumpmap_pads(
                bm, (0, bm.cols), bump_pitch, bump_diam, keepout, row_h, H,
                tx_name="TXPAD", rx_name="RXPAD")
            # Core-side pins: IN_i under the TX half, OUT_i under the RX half.
            x_split = W * sc / bm.cols
            sig  = _spread_sig_pins([(f"IN_{i}",  "INPUT")  for i in range(N)], 0.0, x_split)
            sig += _spread_sig_pins([(f"OUT_{i}", "OUTPUT") for i in range(N)], x_split, W)
            macros.append(_build_macro("link_ip", W, H, signal_layer, pad_layer,
                                       obs_layers, sig, pads, pad_diam, bump_pitch))
            sizes["link_ip"] = (W, H)
        else:  # separated
            for name, cr, blk, sig_names in (
                ("txip", (0, sc),       area_result.tx,
                 [(f"IN_{i}",  "INPUT")  for i in range(N)]),
                ("rxip", (sc, bm.cols), area_result.rx,
                 [(f"OUT_{i}", "OUTPUT") for i in range(N)]),
            ):
                W = blk.block_width_um
                H = blk.block_height_um
                pads, _, _ = _bumpmap_pads(
                    bm, cr, bump_pitch, bump_diam, keepout, row_h, H,
                    tx_name="PAD", rx_name="PAD")
                sig = _spread_sig_pins(sig_names, 0.0, W)
                macros.append(_build_macro(name, W, H, signal_layer, pad_layer,
                                           obs_layers, sig, pads, pad_diam, bump_pitch))
                sizes[name] = (W, H)
    else:
        # ---- Linear fallback (no bump map): single row of lanes per direction ----
        def _dims(result_blk, stage_sizes, n_sig):
            if result_blk is not None:
                return result_blk.linear_width_um, result_blk.linear_height_um
            return _estimate_dimensions(N, bump_pitch, bump_diam, pad_diam,
                                        stage_sizes, tx.l_um, n_sig,
                                        metal_spacing_um=metal_spacing_um,
                                        metal_track_um=metal_track_um)

        inv_sizes = list(getattr(tx_result, "inverter_sizes", []) or
                         [(tx.w_n_um, tx.w_p_um), (tx.w_n_um, tx.w_p_um)])
        rx_sizes  = [(rx_result.w_preamp_n_um, rx_result.w_preamp_p_um),
                     (rx_result.w_buf_n_um,    rx_result.w_buf_p_um)]
        n_sig_tx = len(inv_sizes) + 2 + (1 if getattr(tx_result, "use_equalization", False) else 0)
        n_sig_rx = len(rx_sizes)  + 2 + (1 if getattr(rx_result, "use_termination",  False) else 0)

        tx_w, tx_h = _dims(area_result.tx if area_result else None, inv_sizes, n_sig_tx)
        rx_w, rx_h = _dims(area_result.rx if area_result else None, rx_sizes,  n_sig_rx)

        def _linear_pads(prefix, n, x0, w, h):
            step = w / n
            return [(f"{prefix}_{i}", "SIGNAL",
                     x0 + (i + 0.5) * step, h - pad_diam / 2.0) for i in range(n)]

        if style == "unified":
            W = tx_w + rx_w
            H = max(tx_h, rx_h)
            pads  = _linear_pads("TXPAD", N, 0.0,  tx_w, H)
            pads += _linear_pads("RXPAD", N, tx_w, rx_w, H)
            pads.append(("VDD", "POWER",  W * 0.25, H * 0.5))
            pads.append(("VSS", "GROUND", W * 0.75, H * 0.5))
            sig  = _spread_sig_pins([(f"IN_{i}",  "INPUT")  for i in range(N)], 0.0, tx_w)
            sig += _spread_sig_pins([(f"OUT_{i}", "OUTPUT") for i in range(N)], tx_w, W)
            macros.append(_build_macro("link_ip", W, H, signal_layer, pad_layer,
                                       obs_layers, sig, pads, pad_diam, bump_pitch))
            sizes["link_ip"] = (W, H)
        else:
            for name, w, h, sig_names, pfx in (
                ("txip", tx_w, tx_h, [(f"IN_{i}",  "INPUT")  for i in range(N)], "PAD"),
                ("rxip", rx_w, rx_h, [(f"OUT_{i}", "OUTPUT") for i in range(N)], "PAD"),
            ):
                pads = _linear_pads(pfx, N, 0.0, w, h)
                pads.append(("VDD", "POWER",  w * 0.25, h * 0.5))
                pads.append(("VSS", "GROUND", w * 0.75, h * 0.5))
                sig = _spread_sig_pins(sig_names, 0.0, w)
                macros.append(_build_macro(name, w, h, signal_layer, pad_layer,
                                           obs_layers, sig, pads, pad_diam, bump_pitch))
                sizes[name] = (w, h)

    # ---- Assemble LEF file(s) ----
    total_delay_ns = (getattr(metrics, "tx_delay_rr_avg_ns", 0.0) or 0.0) + \
                     (getattr(metrics, "rx_delay_rr_avg_ns", 0.0) or 0.0)
    total_epb      = getattr(metrics, "E_total_pJ_per_bit", 0.0) or 0.0

    def _header(what: str) -> str:
        return (
            f"# LEF abstract for chiplet link IP  —  {what}\n"
            f"# Style      : {style}\n"
            f"# Process    : {cfg.process.node}  VDD={cfg.process.vdd}V\n"
            f"# Link       : {lk.pkg_type}  {lk.reach_mm} mm  "
                            f"{lk.bump_pitch_um} um pitch  "
                            f"{lk.data_rate_Gbps} Gb/s  "
                            f"{lk.lane_count} lanes\n"
            f"# Pad model  : bump_diam={bump_diam:.3f} um  pad_diam={pad_diam:.3f} um"
                            f"  ({pkg_key} pkg)\n"
            f"# Metrics    : total delay={total_delay_ns*1e3:.2f} ps  "
                            f"E/bit={total_epb:.4f} pJ\n"
            "# Generator  : chiplet_link_gen / gen_lef.py  (LEF 5.6)\n"
            "#\n"
            "\n"
            "VERSION 5.6 ;\n"
            "BUSBITCHARS \"[]\" ;\n"
            "DIVIDERCHAR \"/\" ;\n"
            "\n"
            "UNITS\n"
            f"  DATABASE MICRONS {lef_units} ;\n"
            "END UNITS\n"
            "\n"
        )

    lib_dir = os.path.join(run_dir, "link_library")
    os.makedirs(lib_dir, exist_ok=True)

    if style == "unified":
        lef_path = os.path.join(lib_dir, "link_ip.lef")
        with open(lef_path, "w") as fh:
            fh.write(_header("link_ip (bidirectional)") + macros[0] + "END LIBRARY\n")
        out_paths = [lef_path]
    else:
        out_paths = []
        for name, macro_txt in zip(("txip", "rxip"), macros):
            lef_path = os.path.join(lib_dir, f"{name}.lef")
            with open(lef_path, "w") as fh:
                fh.write(_header(name) + macro_txt + "END LIBRARY\n")
            out_paths.append(lef_path)

    # ---- Console summary ----
    print(f"  [gen_lef] style     : {style}")
    print(f"  [gen_lef] pad model : bump_diam={bump_diam:.3f} um  "
          f"pad_diam={pad_diam:.3f} um  ({lk.bump_pitch_um} um pitch, {pkg_key})")
    if bm_on:
        bm = area_result.bump_map
        print(f"  [gen_lef] bump map  : {bm.rows}x{bm.cols} staggered grid  "
              f"dx={bump_pitch/2:.1f} dy={area_result.row_h_um:.2f} "
              f"keepout={area_result.edge_keepout_um:.2f} um")
    for name, (w, h) in sizes.items():
        print(f"  [gen_lef] {name:8s}: {w:.3f} um wide x {h:.3f} um tall")
    for p in out_paths:
        print(f"  [gen_lef] LEF -> {p}")
