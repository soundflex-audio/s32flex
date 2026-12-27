import hashlib
import json
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent
BUILD = ROOT / "build"
BUILD.mkdir(exist_ok=True)
AES50_RTL = ROOT.parent / "third_party" / "AES50v2" / "rtl"

AES50_VHDL_FILES = [
    "aes50_pkg.vhd",
    "aes50_dpram.vhd",
    "aes50_fifo.vhd",
    "aes50_uart.vhd",
    "aes50_link_ctrl.vhd",
    "aes50_clk_audio.vhd",
    "aes50_tx_framer.vhd",
    "aes50_rx_deframer.vhd",
    "aes50_par_core.vhd",
    "aes50_aux_uart_enc.vhd",
    "aes50_aux_uart_dec.vhd",
]

AES50_TARGETS = [
    ("aes50_par_core", ["-gG_FEC_ENABLE=true", "-gG_AUX_WORDS_PER_PAGE=48"]),
    ("aes50_aux_uart_enc", ["-gG_FIFO_AW=10"]),
    ("aes50_aux_uart_dec", ["-gG_FIFO_AW=4"]),
    ("aes50_uart_tx", []),
    ("aes50_uart_rx", []),
]


def run(cmd, log_path=None, stream=False):
    print("+", " ".join(cmd), flush=True)
    if stream and log_path is not None:
        lines = []
        with log_path.open("w", encoding="utf-8") as lf:
            p = subprocess.Popen(
                cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1
            )
            for line in p.stdout:
                lf.write(line)
                lf.flush()
                lines.append(line)
            p.wait()
        out = "".join(lines)
        if p.returncode != 0:
            print(out[-4000:])
            raise SystemExit(p.returncode)
        return out
    p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    out = (p.stdout or "") + (p.stderr or "")
    if log_path is not None:
        log_path.write_text(out, encoding="utf-8")
    if p.returncode != 0:
        print(out)
        raise SystemExit(p.returncode)
    return out


def gen_aes50():
    gen_path = BUILD / "aes50_gen.v"
    vhdl_paths = [AES50_RTL / name for name in AES50_VHDL_FILES]
    missing = [str(p) for p in vhdl_paths if not p.exists()]
    if missing:
        raise SystemExit(f"Missing AES50v2 VHDL sources: {missing}")

    if gen_path.exists():
        gen_mtime = gen_path.stat().st_mtime
        if all(p.stat().st_mtime <= gen_mtime for p in vhdl_paths) and pathlib.Path(__file__).stat().st_mtime <= gen_mtime:
            return gen_path

    verilog_parts = []
    log_parts = []
    vhdl_args = [p.as_posix() for p in vhdl_paths]
    for entity, generics in AES50_TARGETS:
        cmd = [
            "ghdl",
            "--synth",
            "--std=08",
            "--no-formal",
            "--out=verilog",
            *generics,
            *vhdl_args,
            "-e",
            entity,
        ]
        print("+", " ".join(cmd), flush=True)
        p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
        log_parts.append(f"=== {entity} ===\n{p.stderr or ''}")
        if p.returncode != 0:
            print((p.stdout or "") + (p.stderr or ""))
            raise SystemExit(p.returncode)
        verilog_parts.append(p.stdout)

    (BUILD / "ghdl.log").write_text("\n".join(log_parts), encoding="utf-8")
    gen_path.write_text("\n".join(verilog_parts), encoding="utf-8")
    return gen_path


def sim():
    aes50_v = gen_aes50()
    rtl_files = [
        str(aes50_v),
        "rtl/pll.v",
        "rtl/clock.sv",
        "rtl/audio.sv",
        "rtl/digital.sv",
        "rtl/tx.sv",
        "rtl/rx.sv",
        "rtl/aes67_tx.sv",
        "rtl/switch.sv",
        "rtl/aes50_wrap.sv",
        "rtl/top.sv",
    ]
    suites = [
        ("tb_integrated", "tb/tb_integrated.sv", "sim_compile.log", "simulation.log",
         ["ALL 9 INTEGRATED FPGA TESTS PASSED",
          "ALL 28 TRI-PROTOCOL + LEGACY + REGRESSION + STRESS FPGA TESTS PASSED"]),
        ("tb_aes50_loop", "tb/tb_aes50_loop.sv", "sim_aes50_compile.log", "simulation_aes50.log",
         ["ALL 5 AES50 HARDWARE LOOPBACK TESTS PASSED"]),
    ]
    vvp_procs = []
    for name, tb_src, comp_log, sim_log, markers in suites:
        vvp_out = BUILD / f"{name}.vvp"
        run(
            ["iverilog", "-g2012", "-Irtl", "-o", str(vvp_out), *rtl_files, tb_src],
            BUILD / comp_log,
        )
        cmd = ["vvp", str(vvp_out)]
        print("+", " ".join(cmd), flush=True)
        p = subprocess.Popen(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        vvp_procs.append((name, p, BUILD / sim_log, markers))

    failed = False
    for name, p, sim_log, markers in vvp_procs:
        out, _ = p.communicate()
        sim_log.write_text(out or "", encoding="utf-8")
        print(f"=== {name} ===")
        print(out or "")
        if p.returncode != 0:
            failed = True
            continue
        for m in markers:
            if m not in (out or ""):
                print(f"ERROR: {name} missing expected marker: {m}", file=sys.stderr)
                failed = True
    if failed:
        raise SystemExit(1)


def find_clk50_net(top_json):
    top_mod = top_json["modules"]["top"]
    clkos_bits = top_mod["cells"]["clocks.pll_i"]["connections"]["CLKOS"]
    target_bit = clkos_bits[0]
    for net_name, info in top_mod["netnames"].items():
        if info.get("bits") == [target_bit] and not info.get("hide_name", 0):
            return net_name
    for net_name, info in top_mod["netnames"].items():
        if info.get("bits") == [target_bit]:
            return net_name
    return "clocks.clkout1"


def synth():
    gen_aes50()
    run(["yosys", "-s", "synth.ys"], BUILD / "yosys.log")
    top_json = json.loads((BUILD / "top.json").read_text(encoding="utf-8"))
    lpf_raw = (ROOT / "board.lpf").read_text(encoding="utf-8")
    clk50_net = find_clk50_net(top_json)
    resolved = re.sub(r'CLKNET\s+"clk_50MHz"', f'CLKNET "{clk50_net}"', lpf_raw)
    resolved += f'\nFREQUENCY NET "{clk50_net}" 50.000000 MHz ;\n'
    (BUILD / "resolved.lpf").write_text(resolved, encoding="utf-8")

    run(
        [
            "nextpnr-ecp5",
            "--25k",
            "--package",
            "CABGA381",
            "--speed",
            "8",
            "--freq",
            "50",
            "--seed",
            "1",
            "--router",
            "router2",
            "--json",
            "build/top.json",
            "--lpf",
            "build/resolved.lpf",
            "--textcfg",
            "build/top.config",
            "--report",
            "build/timing.json",
        ],
        BUILD / "route.log",
        stream=True,
    )

    run(["ecppack", "--compress", "build/top.config", "build/top.bit"], BUILD / "pack.log")

    route_log = (BUILD / "route.log").read_text(encoding="utf-8")
    timing = json.loads((BUILD / "timing.json").read_text(encoding="utf-8"))
    bit_bytes = (BUILD / "top.bit").read_bytes()
    bit_sha = hashlib.sha256(bit_bytes).hexdigest()

    lines = []
    for key in [
        "TRELLIS_COMB",
        "TRELLIS_FF",
        "DP16KD",
        "MULT18X18D",
        "TRELLIS_IO",
        "SIOLOGIC",
        "EHXPLLL",
        "DCCA",
    ]:
        m = re.search(rf"Info:\s+{key}:\s+(\d+)/\s*(\d+)\s+(\d+)%", route_log)
        if m:
            lines.append(f"{key}: {m.group(1)}/{m.group(2)} ({m.group(3)}%)")
    for clk_name, info in timing.get("fmax", {}).items():
        tgt = info["constraint"]
        ach = info["achieved"]
        slack = (1000.0 / tgt) - (1000.0 / ach) if tgt > 0 and ach > 0 else 0.0
        lines.append(f"CLK {clk_name}: target={tgt:.3f} MHz achieved={ach:.3f} MHz slack={slack:+.3f} ns")
    max_bitstream_bytes = 582000
    lines.append(
        f"compressed_bitstream={len(bit_bytes)} bytes "
        f"(limit {max_bitstream_bytes} B, remaining={max_bitstream_bytes - len(bit_bytes)} B)"
    )
    lines.append(f"top.bit sha256={bit_sha}")
    summary = "\n".join(lines) + "\n"
    (BUILD / "summary.txt").write_text(summary, encoding="utf-8")
    print("\n=== FPGA INTEGRATED SUMMARY ===")
    print(summary)
    if len(bit_bytes) > max_bitstream_bytes:
        print(
            f"ERROR: compressed bitstream {len(bit_bytes)} bytes exceeds limit {max_bitstream_bytes} bytes "
            f"(overflow={len(bit_bytes) - max_bitstream_bytes} B)",
            file=sys.stderr,
        )
        raise SystemExit(1)


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "all"
    if mode in ("all", "sim"):
        sim()
    if mode in ("all", "synth"):
        synth()
