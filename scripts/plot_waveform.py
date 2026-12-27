#!/usr/bin/env python3
"""Render key protocol waveforms from results/comm_subsystem.vcd to PNG."""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def parse_vcd(vcd_path, target_signals):
    id_to_name = {}
    scope_stack = []
    traces = {name: [] for name in target_signals}
    cur_time = 0

    with open(vcd_path, "r", encoding="utf-8", errors="ignore") as f:
        in_defs = True
        for line in f:
            line = line.strip()
            if not line:
                continue
            if in_defs:
                if line.startswith("$scope"):
                    parts = line.split()
                    if len(parts) >= 3:
                        scope_stack.append(parts[2])
                elif line.startswith("$upscope"):
                    if scope_stack:
                        scope_stack.pop()
                elif line.startswith("$var"):
                    parts = line.split()
                    if len(parts) >= 5:
                        vid = parts[3]
                        vname = parts[4]
                        full = ".".join(scope_stack + [vname])
                        for key, pat in target_signals.items():
                            if full == pat:
                                id_to_name[vid] = key
                elif line.startswith("$enddefinitions"):
                    in_defs = False
            else:
                if line.startswith("#"):
                    cur_time = int(line[1:]) / 1000.0  # ps -> ns -> us? timescale 1ns/1ps so /1e6 = us
                elif line[0] in ("0", "1", "x", "z"):
                    val = 1 if line[0] == "1" else 0
                    vid = line[1:]
                    if vid in id_to_name:
                        traces[id_to_name[vid]].append((cur_time / 1000.0, val))  # us
                elif line.startswith("b"):
                    parts = line.split()
                    if len(parts) == 2 and parts[1] in id_to_name:
                        bits = parts[0][1:].replace("x", "0").replace("z", "0")
                        traces[id_to_name[parts[1]]].append((cur_time / 1000.0, int(bits, 2)))
    return traces


def main():
    vcd_path = "results/comm_subsystem.vcd"
    if not os.path.exists(vcd_path):
        print(f"VCD not found: {vcd_path}")
        return

    targets = {
        "UART RX (Host->FPGA)": "tb_comm_subsystem.host_tx_line",
        "UART TX (FPGA->Host)": "tb_comm_subsystem.fpga_tx_line",
        "SPI CS_N[0]":          "tb_comm_subsystem.spi_cs_n",
        "SPI SCLK":             "tb_comm_subsystem.spi_sclk",
        "SPI MOSI":             "tb_comm_subsystem.spi_mosi",
        "SPI MISO":             "tb_comm_subsystem.spi_miso",
        "I2C SCL":              "tb_comm_subsystem.i2c_scl",
        "I2C SDA":              "tb_comm_subsystem.i2c_sda",
    }
    traces = parse_vcd(vcd_path, targets)
    names = list(targets.keys())

    fig, axes = plt.subplots(len(names), 1, figsize=(12, 7.5), sharex=True)
    colors = ["#1f77b4", "#2ca02c", "#d62728", "#9467bd", "#ff7f0e", "#8c564b", "#17becf", "#e377c2"]

    for ax, name, color in zip(axes, names, colors):
        pts = traces[name]
        if not pts:
            continue
        t = [p[0] for p in pts]
        v = [p[1] & 1 for p in pts]
        t.append(max(t[-1], 325.0))
        v.append(v[-1])
        ax.step(t, v, where="post", color=color, linewidth=1.2)
        ax.set_ylabel(name, rotation=0, ha="right", va="center", fontsize=8.5, fontweight="bold")
        ax.set_ylim(-0.2, 1.3)
        ax.set_yticks([0, 1])
        ax.grid(True, axis="x", linestyle="--", alpha=0.4)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    axes[0].set_title("FPGA Communication Subsystem — Simulated UART-to-SPI & UART-to-I2C Bridge Waveforms", fontsize=11, fontweight="bold")
    axes[-1].set_xlabel("Simulation Time (us)", fontsize=9.5)
    plt.tight_layout()
    os.makedirs("docs", exist_ok=True)
    out_path = "docs/waveform_bridge_demo.png"
    plt.savefig(out_path, dpi=150)
    print(f"Saved {out_path}")


if __name__ == "__main__":
    main()
