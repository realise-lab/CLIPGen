"""
link.py — unified link_ip collateral builder (SPICE netlist).

Combines the two generated Liberate inputs (txip.scs + rxip.scs) into one
bidirectional cell:

    .subckt link_ip IN_0..N-1 TXPAD_0..N-1 RXPAD_0..N-1 OUT_0..N-1 VDD VSS

TXPAD_i is the far (neighbor-side) node of the channel embedded in the TX
lane; RXPAD_i is the bare RX pre-amp input.  No internal TX->RX connection —
wiring A.TXPAD->B.RXPAD across two instances forms the physical link with the
channel counted exactly once.

Usage (main.py Stage 5, unified style):
    link.write_link_ip_scs(txip_scs, rxip_scs, out_path, lane_count)
"""

import os
import re
from typing import List, Tuple


# ---------------------------------------------------------------------------
# Parsing helpers (line-anchored, comment-safe — mirror tx.py/rx.py)
# ---------------------------------------------------------------------------

def _find_subckt_span(content: str, name: str) -> Tuple[int, int]:
    """Return (start, end) character span of '.subckt <name> ... .ends <name>'."""
    m = re.search(rf'(^|\n)\.subckt\s+{re.escape(name)}(\s|\\|$)', content)
    if m is None:
        raise ValueError(f"[link] .subckt {name} not found")
    start = m.start() if content[m.start()] != "\n" else m.start() + 1
    e = re.search(rf'(^|\n)\.ends\s+{re.escape(name)}\s*(\n|$)', content[start:])
    if e is None:
        raise ValueError(f"[link] .ends {name} not found")
    return start, start + e.end()


def _extract_subckt(content: str, name: str) -> str:
    s, e = _find_subckt_span(content, name)
    return content[s:e].rstrip("\n") + "\n"


def _extract_header(content: str, first_subckt: str) -> str:
    s, _ = _find_subckt_span(content, first_subckt)
    return content[:s]


def _extract_wrapper_body(content: str, wrapper_name: str) -> str:
    """
    Return the BODY of a generated N-lane wrapper subckt: everything between
    the (continued) port-list lines and its '.ends'.
    """
    block = _extract_subckt(content, wrapper_name)
    lines = block.split("\n")
    # Skip the .subckt line plus all continuation lines (trailing backslash),
    # plus the final (non-continued) port line.
    i = 0
    while i < len(lines) and lines[i].rstrip().endswith("\\"):
        i += 1
    i += 1                       # the last port line (no trailing backslash)
    body = [ln for ln in lines[i:] if not ln.strip().startswith(".ends")]
    return "\n".join(body).strip("\n")


def _port_rows(prefix: str, n: int, per_row: int = 4) -> List[str]:
    rows = []
    for start in range(0, n, per_row):
        end = min(start + per_row, n)
        rows.append("  ".join(f"{prefix}_{i}" for i in range(start, end)))
    return rows


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

def build_link_ip_scs(txip_scs_text: str, rxip_scs_text: str,
                      lane_count: int) -> str:
    """Return the full link_ip.scs text from the two generated netlists."""
    # ---- pieces from the TX netlist (header carries all channel params) ----
    tx_header   = _extract_header(txip_scs_text, "tx")
    tx_unit     = _extract_subckt(txip_scs_text, "tx")
    channel     = _extract_subckt(txip_scs_text, "channel")
    tx_body     = _extract_wrapper_body(txip_scs_text, "txip")

    # ---- pieces from the RX netlist ----
    rx_unit     = _extract_subckt(rxip_scs_text, "rx")
    rx_body     = _extract_wrapper_body(rxip_scs_text, "rxip")
    rx_header   = _extract_header(rxip_scs_text, "rx")

    # RX-only params missing from the TX header (e.g. terminated, Cc_rx_pad_fF)
    tx_param_names = set(re.findall(r'^\.param\s+(\w+)=', tx_header, re.M))
    rx_only_params = [
        ln for ln in rx_header.split("\n")
        if (m := re.match(r'\.param\s+(\w+)=', ln.strip()))
        and m.group(1) not in tx_param_names
    ]

    # ---- rename bump ports to the unified pin names ----
    tx_body = re.sub(r'\bPAD_(\d+)\b', r'TXPAD_\1', tx_body)
    rx_body = re.sub(r'\bPAD_(\d+)\b', r'RXPAD_\1', rx_body)

    # ---- assemble the unified wrapper ----
    port_lines = ["*", ".subckt link_ip \\"]
    for row in _port_rows("IN", lane_count):
        port_lines.append(f"    {row} \\")
    for row in _port_rows("TXPAD", lane_count):
        port_lines.append(f"    {row} \\")
    for row in _port_rows("RXPAD", lane_count):
        port_lines.append(f"    {row} \\")
    for row in _port_rows("OUT", lane_count):
        port_lines.append(f"    {row} \\")
    port_lines.append("    VDD VSS")

    wrapper = "\n".join(port_lines) + "\n\n" \
        + "* ==== TX half (driver + embedded D2D channel) ====\n" \
        + tx_body + "\n\n" \
        + "* ==== RX half (pre-amp; bare input — channel lives on the TX side) ====\n" \
        + rx_body + "\n\n" \
        + ".ends link_ip\n"

    header = tx_header.rstrip("\n") + "\n"
    if rx_only_params:
        header += ("\n* ---- RX-side parameters (merged from rxip.scs) ----\n"
                   + "\n".join(rx_only_params) + "\n")

    banner = (
        "* ==========================================================================\n"
        "* link_ip.scs — unified bidirectional D2D link IP "
        f"({lane_count} TX + {lane_count} RX lanes)\n"
        "* Generated by gen_link_scs.py from txip.scs + rxip.scs.\n"
        "* TXPAD_i = far (neighbor-side) node of the embedded channel;\n"
        "* RXPAD_i = bare RX pre-amp input.  No internal TX->RX connection.\n"
        "* ==========================================================================\n"
    )

    return (banner + header + "\n"
            + tx_unit + "\n"
            + channel + "\n"
            + rx_unit + "\n"
            + wrapper)


def write_link_ip_scs(txip_scs_path: str, rxip_scs_path: str,
                      out_path: str, lane_count: int) -> str:
    """Read the two generated netlists, write link_ip.scs, return its path."""
    with open(txip_scs_path) as fh:
        tx_text = fh.read()
    with open(rxip_scs_path) as fh:
        rx_text = fh.read()
    text = build_link_ip_scs(tx_text, rx_text, lane_count)
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    with open(out_path, "w") as fh:
        fh.write(text)
    return out_path


# ---------------------------------------------------------------------------
# Liberate characterization of the unified link_ip cell
# ---------------------------------------------------------------------------

def _pin_block(pins: List[str], indent: int = 8, cols: int = 4) -> str:
    """Format a list of pin names as a Tcl continuation block."""
    pad  = " " * indent
    rows = []
    for start in range(0, len(pins), cols):
        rows.append(pad + "  ".join(pins[start:start + cols]))
    return " \\\n".join(rows)


def _gen_link_template_tcl(
    num_lanes:       int,
    tx_slews_ns:     List[float],
    rx_slews_ns:     List[float],
    tx_loads_pF:     List[float],
    rx_loads_pF:     List[float],
    slew_lower_rise: float, slew_upper_rise: float,
    slew_lower_fall: float, slew_upper_fall: float,
    vdd:             float,
) -> str:
    """
    Generate template.tcl for the link_ip cell.

    One delay/power template covers both arc families, so index_1 / index_2
    are the UNION of the TX and RX sweep points:
      index_1 (slew): tx input slews  ∪  rx input slews (TX output transition)
      index_2 (load): tx loads (RX device cap)  ∪  rx output load sweep
    The union grid contains every point the separated txip/rxip runs use, so
    NLDM values at those points match the separated characterization.
    """
    slews = sorted(set(float(s) for s in list(tx_slews_ns) + list(rx_slews_ns)))
    loads = sorted(set(float(v) for v in list(tx_loads_pF) + list(rx_loads_pF)))
    slew_str = " ".join(f"{s:g}" for s in slews)
    load_str = " ".join(f"{v:g}" for v in loads)
    sfx = f"{len(slews)}x{len(loads)}"

    in_pins    = [f"IN_{i}"    for i in range(num_lanes)]
    txpad_pins = [f"TXPAD_{i}" for i in range(num_lanes)]
    rxpad_pins = [f"RXPAD_{i}" for i in range(num_lanes)]
    out_pins   = [f"OUT_{i}"   for i in range(num_lanes)]

    # ---- define_arc lines: diagonal IN_i->TXPAD_i and RXPAD_i->OUT_i ----
    full_pinlist = " ".join(in_pins + txpad_pins + rxpad_pins + out_pins)
    arc_lines = []
    zeros = ["0"] * num_lanes
    xs    = ["X"] * num_lanes
    for i in range(num_lanes):
        for edge in ("R", "F"):
            e_at = lambda j: [edge if k == j else "0" for k in range(num_lanes)]
            x_at = lambda j: [edge if k == j else "X" for k in range(num_lanes)]
            # TX arc: IN_i toggles -> TXPAD_i; RX inputs held low
            vec = " ".join(e_at(i) + x_at(i) + zeros + xs)
            arc_lines.append(
                f"define_arc -type combinational "
                f"-related_pin IN_{i} -pin TXPAD_{i} "
                f"-pinlist {{{full_pinlist}}} -vector {{{vec}}} link_ip")
            # RX arc: RXPAD_i toggles -> OUT_i; TX inputs held low
            vec = " ".join(zeros + xs + e_at(i) + x_at(i))
            arc_lines.append(
                f"define_arc -type combinational "
                f"-related_pin RXPAD_{i} -pin OUT_{i} "
                f"-pinlist {{{full_pinlist}}} -vector {{{vec}}} link_ip")
    arcs = "\n".join(arc_lines)

    input_pins = in_pins + rxpad_pins
    leakage_low_cond  = " * ".join(f"!{p}" for p in input_pins)
    leakage_high_cond = " * ".join(input_pins)

    return f"""\
set_var slew_lower_rise {slew_lower_rise}
set_var slew_upper_rise {slew_upper_rise}
set_var slew_lower_fall {slew_lower_fall}
set_var slew_upper_fall {slew_upper_fall}
set_var measure_slew_lower_rise {slew_lower_rise}
set_var measure_slew_upper_rise {slew_upper_rise}
set_var measure_slew_lower_fall {slew_lower_fall}
set_var measure_slew_upper_fall {slew_upper_fall}

set_units -capacitance 1pF
set_units -leakage_power 1nW
set_units -timing 1ns

set cells {{ link_ip }}

define_template -type delay \\
        -index_1        {{{slew_str}}} \\
        -index_2        {{{load_str}}} \\
        delay_template_{sfx}

define_template -type power \\
        -index_1        {{{slew_str}}} \\
        -index_2        {{{load_str}}} \\
        power_template_{sfx}

define_template -type constraint \\
        -index_1  {{0.250  0.750 1.500}} \\
        -index_2  {{0.250  0.750 1.500}} \\
        constraint_template_3x3

define_cell \\
        -input  {{{_pin_block(in_pins + rxpad_pins)}}} \\
        -output {{{_pin_block(txpad_pins + out_pins)}}} \\
        -pad    {{{_pin_block(txpad_pins + rxpad_pins)}}} \\
        -bidi {{}} -clock {{}} -async {{}} \\
        -pinlist {{{_pin_block(in_pins + txpad_pins + rxpad_pins + out_pins)} \\
                  VDD VSS}} \\
        -constraint  constraint_template_3x3 \\
        -delay       delay_template_{sfx} \\
        -power       power_template_{sfx} \\
        link_ip

{arcs}

set_vdd VDD {vdd}
set_gnd VSS 0.0

set_var extsim_save_failed deck
set_var extsim_save_passed all

# Leakage states: quiescent all-low and all-high (required for -io mode)
define_leakage -when "{leakage_low_cond}" link_ip
define_leakage -when "{leakage_high_cond}" link_ip
"""


def _gen_link_char_tcl(vdd: float, temp: float) -> str:
    """Generate char.tcl for link_ip with the given VDD and temperature."""
    return f"""\
# Liberate characterization script for link_ip
set rundir $env(PWD)

exec mkdir -p ${{rundir}}/LDB
exec mkdir -p ${{rundir}}/LIBRARY
exec mkdir -p ${{rundir}}/DATASHEET

### VDD and temperature from config ###
set VDD_VALUE {vdd}
set_operating_condition -voltage $VDD_VALUE -temp {temp}

source ${{rundir}}/template.tcl

set_var extsim_model_include ${{rundir}}/model.sp

source ${{rundir}}/define_leafcell.tcl

read_spice -format spectre ${{rundir}}/link_ip.scs

char_library -ccs -ecsm -cells ${{cells}}

write_library -overwrite ${{rundir}}/LIBRARY/link_ip_nldm.lib
write_verilog ${{rundir}}/LIBRARY/link_ip.v

write_datasheet -format text ${{rundir}}/DATASHEET/link_ip
"""


def characterize(cfg, tx_result, rx_result, run_dir: str) -> str:
    """
    Run the unified link_ip Liberate characterization (deliverable run).

    Combines the already-generated txip.scs (tx_result.tx_dir) and rxip.scs
    (rx_result.rx_dir) into link_ip.scs, reuses their model.sp /
    define_leafcell.tcl / run.sh, and characterizes both arc families over
    the union sweep grid:
        IN_i    -> TXPAD_i  (driver + embedded channel)
        RXPAD_i -> OUT_i    (pre-amp, TX-output-slew index preserved)

    Returns link_dir containing LIBRARY/link_ip_nldm.lib + link_ip.v.
    """
    import shutil
    import subprocess

    lib  = cfg.liberate
    proc = cfg.process
    N    = int(cfg.link.lane_count)

    link_dir = os.path.join(run_dir, "link_ip")
    os.makedirs(link_dir, exist_ok=True)

    # 1. link_ip.scs from the two generated netlists
    write_link_ip_scs(os.path.join(tx_result.tx_dir, "txip.scs"),
                      os.path.join(rx_result.rx_dir, "rxip.scs"),
                      os.path.join(link_dir, "link_ip.scs"), N)

    # 2. model.sp / define_leafcell.tcl / run.sh — identical to the TX run
    for f in ("model.sp", "define_leafcell.tcl", "run.sh"):
        shutil.copy(os.path.join(tx_result.tx_dir, f),
                    os.path.join(link_dir, f))
    os.chmod(os.path.join(link_dir, "run.sh"), 0o755)

    # 3. template.tcl — union sweep grid (preserves both runs' index points)
    tx_loads = tx_result.load_pF
    tx_loads = list(tx_loads) if isinstance(tx_loads, (list, tuple)) else [tx_loads]
    rx_slews = (rx_result.input_slews_ns_used or lib.input_slews_ns)
    template_text = _gen_link_template_tcl(
        num_lanes       = N,
        tx_slews_ns     = lib.input_slews_ns,
        rx_slews_ns     = rx_slews,
        tx_loads_pF     = tx_loads,
        rx_loads_pF     = list(lib.output_loads_pF),
        slew_lower_rise = lib.slew_lower_rise,
        slew_upper_rise = lib.slew_upper_rise,
        slew_lower_fall = lib.slew_lower_fall,
        slew_upper_fall = lib.slew_upper_fall,
        vdd             = proc.vdd,
    )
    with open(os.path.join(link_dir, "template.tcl"), "w") as fh:
        fh.write(template_text)

    # 4. char.tcl
    with open(os.path.join(link_dir, "char.tcl"), "w") as fh:
        fh.write(_gen_link_char_tcl(proc.vdd, proc.temp))

    # 5. Run Liberate
    print(f"  [link_ip] Running Liberate in {link_dir} ...")
    proc_lib = subprocess.Popen(
        ["bash", "run.sh"],
        cwd=link_dir,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        universal_newlines=True,
    )
    for line in proc_lib.stdout:
        print(line, end="")
    proc_lib.wait()
    if proc_lib.returncode != 0:
        raise RuntimeError(
            f"[link_ip] Liberate failed with exit code {proc_lib.returncode} "
            f"in {link_dir}"
        )
    print(f"  [link_ip] Liberate complete.")
    return link_dir
