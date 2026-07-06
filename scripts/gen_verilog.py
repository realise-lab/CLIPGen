"""
gen_verilog.py — SDF back-annotation generator for the link IP.

Writes the delay SDF for the deliverable cell(s) so the collateral can run in a
timing-aware (post-synthesis / system-level) simulation without first standing
up STA.  The authoritative Verilog sim model (link_ip.v, or txip.v/rxip.v in
separated style) comes from Liberate's write_verilog, so no behavioral mirror
is emitted here.

Usage (main.py Stage 5):
    gen_verilog.generate(cfg, metrics, tx_result, rx_result, run_dir)
"""

import os


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

def generate(cfg, metrics, tx_result, rx_result, run_dir: str) -> None:
    """
    Write the SDF back-annotation into <run_dir>/link_library/.

      unified   → link_ip.sdf   (IN_i->TXPAD_i = tx_delay, RXPAD_i->OUT_i = rx_delay)
      separated → txip.sdf + rxip.sdf

    tx_result / rx_result are accepted for signature compatibility (unused).
    """
    lib_dir   = os.path.join(run_dir, "link_library")
    os.makedirs(lib_dir, exist_ok=True)
    num_lanes = cfg.link.lane_count

    lay   = getattr(cfg, "layout", None)
    style = getattr(lay, "link_ip_style", "unified") if lay is not None else "unified"

    # SDF pin names match the Liberate sim models.
    if style == "unified":
        sdf_path = os.path.join(lib_dir, "link_ip.sdf")
        _write_sdf(cfg, metrics, sdf_path, num_lanes,
                   cells=[("link_ip", [("IN_", "TXPAD_", "tx"),
                                       ("RXPAD_", "OUT_", "rx")])])
        print(f"  [gen_verilog] link_ip.sdf -> {sdf_path}")
    else:
        tx_sdf = os.path.join(lib_dir, "txip.sdf")
        rx_sdf = os.path.join(lib_dir, "rxip.sdf")
        _write_sdf(cfg, metrics, tx_sdf, num_lanes,
                   cells=[("txip", [("IN_", "PAD_", "tx")])])
        _write_sdf(cfg, metrics, rx_sdf, num_lanes,
                   cells=[("rxip", [("PAD_", "OUT_", "rx")])])
        print(f"  [gen_verilog] txip.sdf -> {tx_sdf}")
        print(f"  [gen_verilog] rxip.sdf -> {rx_sdf}")


# ---------------------------------------------------------------------------
# SDF  (delay back-annotation for the txip / rxip library cells)
# ---------------------------------------------------------------------------

def _write_sdf(cfg, metrics, path: str, num_lanes: int, cells) -> None:
    """
    Write an SDF back-annotation file for the given library cell(s).

    The Liberate sim models carry zero-delay `specify` arcs as placeholders;
    this SDF supplies the real per-arc delays for $sdf_annotate():

        tx arcs : rise = tx_delay_rr   fall = tx_delay_ff  (driver + channel)
        rx arcs : rise = rx_delay_rr   fall = rx_delay_ff  (pre-amp)

    *cells* is a list of (celltype, arcs) where arcs is a list of
    (in_prefix, out_prefix, kind) with kind "tx" | "rx"; one diagonal IOPATH
    per lane is emitted for each arc family.  (INSTANCE *) applies the arcs to
    every instance under the $sdf_annotate scope.  The die-to-die channel RC
    is lumped into the tx arc, matching the framework's Elmore delay model.
    """
    delays = {
        "tx": (_delay_ns(metrics, "tx_delay_rr_avg_ns", "tx_delay_rr_mid_ns"),
               _delay_ns(metrics, "tx_delay_ff_avg_ns", "tx_delay_ff_mid_ns")),
        "rx": (_delay_ns(metrics, "rx_delay_rr_avg_ns", "rx_delay_rr_mid_ns"),
               _delay_ns(metrics, "rx_delay_ff_avg_ns", "rx_delay_ff_mid_ns")),
    }

    design = os.path.splitext(os.path.basename(path))[0]
    L = [
        f"// {os.path.basename(path)} -- delay back-annotation for the link IP.",
        f"// Link    : {_link_tag(cfg)}",
        f"// tx arc  : rise={delays['tx'][0]:.6f} ns  fall={delays['tx'][1]:.6f} ns"
        "  (driver + channel)",
        f"// rx arc  : rise={delays['rx'][0]:.6f} ns  fall={delays['rx'][1]:.6f} ns",
        "// Generator : chiplet_link_gen / gen_verilog.py",
        "(DELAYFILE",
        '  (SDFVERSION "OVI 2.1")',
        f'  (DESIGN "{design}")',
        "  (DIVIDER .)",
        "  (TIMESCALE 1ns)",
    ]
    for celltype, arcs in cells:
        L += [
            "",
            f'  (CELL (CELLTYPE "{celltype}") (INSTANCE *)',
            "    (DELAY (ABSOLUTE",
        ]
        for in_pfx, out_pfx, kind in arcs:
            rise, fall = delays[kind]
            for i in range(num_lanes):
                L.append(f"      (IOPATH {in_pfx}{i} {out_pfx}{i} "
                         f"({rise:.6f}) ({fall:.6f}))")
        L += [
            "    ))",
            "  )",
        ]
    L += [")", ""]

    _write_lines(path, L)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _delay_ns(metrics, *names) -> float:
    """First non-None metrics attribute among *names, as float ns (else 0.0)."""
    for n in names:
        v = getattr(metrics, n, None)
        if v is not None:
            return float(v)
    return 0.0


def _link_tag(cfg) -> str:
    return (f"{cfg.link.pkg_type}  {cfg.link.reach_mm} mm  "
            f"{cfg.link.bump_pitch_um} um pitch  "
            f"{cfg.link.data_rate_Gbps} Gb/s  "
            f"{cfg.process.node.upper()}")


def _write_lines(path: str, lines: list) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w") as f:
        f.write("\n".join(lines))