#!/usr/bin/env python3
"""Draws the block diagrams of the MRC engine from mrc_transport_protocol.cpp.

    python3 imgs/gen_diagrams.py           # writes imgs/<name>.dot and renders imgs/<name>.png
    python3 imgs/gen_diagrams.py --no-png  # only the .dot files

The arrows come from the code: every `static stream<T> name` of the top file is one arrow, its direction
comes from the name (<producer>_2_<consumer>[_<content>]) and is checked against the process calls
that use the stream. The s_axis_* / m_axis_* ports of the engine are drawn as colored arrow boxes.
Debug streams (m_axis_dbg_*) and registers are not drawn.

imgs/shells.dot (the engine and its porting layers) is not read from the code, it is written in shells() below.

What is not in the code is in the tables below: the group of each process, the text under its name,
and the text of the overview arrows. A process that is added to the engine must be added to GROUP and DESC,
otherwise the script stops and says which one is missing.
"""
import re
import subprocess
import sys
from collections import defaultdict
from html import escape
from pathlib import Path

HERE = Path(__file__).resolve().parent
TOP = HERE.parent / "mrc_transport_protocol.cpp"

# groups: (title, fill color)
GROUPS = {
    "qp_ctrl": ("QP control", "#ede7f6"),
    "tables": ("Per QP tables", "#fffde7"),
    "rx_common": ("RX common", "#e0f2f1"),
    "rx_rsp": ("RX responder: WRITEs and PROBEs received", "#e3f2fd"),
    "rx_req": ("RX requestor: ACK / SACK / NACK / EP received", "#e8f5e9"),
    "tx": ("TX", "#fff3e0"),
    "reliability": ("Reliability (RETRANS_EN)", "#fce4ec"),
}

# process (or instance) -> group, in the order they are listed in the overview
GROUP = {
    "qp_ctrl": "qp_ctrl",
    "state_table": "tables", "msn_table": "tables", "mr_table": "tables", "lmr_table": "tables",
    "conn_table": "tables", "imm_table": "tables",
    "rx_parse_bth": "rx_common", "rx_shift_bth": "rx_common", "rx_route_data": "rx_common", "rx_route_meta": "rx_common",
    "rx_rsp_parse_meth": "rx_rsp", "rx_rsp_parse_reth": "rx_rsp", "rx_rsp_parse_probe": "rx_rsp", "rx_rsp_check": "rx_rsp",
    "rx_rsp_drop": "rx_rsp", "rx_rsp_length": "rx_rsp", "rx_rsp_fsm": "rx_rsp", "rx_rsp_payload_split": "rx_rsp", "rx_shift_reth": "rx_rsp",
    "rx_shift_reth_imm": "rx_rsp", "rx_rsp_payload_merge": "rx_rsp", "rx_ack_merge": "rx_rsp",
    "rx_req_parse": "rx_req", "rx_req_dispatch": "rx_req", "rx_req_fsm": "rx_req", "rx_req_out": "rx_req",
    "tx_req_gate": "tx", "tx_req_wqe": "tx", "tx_req_mem_read": "tx", "tx_payload_split": "tx", "tx_shift_aeth": "tx", "tx_shift_reth": "tx", "tx_shift_reth_imm": "tx",
    "tx_sched": "tx", "tx_hdr_ext": "tx", "tx_payload_append": "tx", "tx_shift_bth": "tx", "tx_hdr_bth": "tx",
    "tx_out_data": "tx", "tx_out_meta": "tx",
    "retrans_insert_merge": "reliability", "transport_timer": "reliability", "retransmitter": "reliability",
}

# instances of templates that have no process name of their own: called function -> possible instance names
GENERIC = {
    "rshiftWordByOffset": {"rx_shift_bth", "rx_shift_reth", "rx_shift_reth_imm"},
    "lshiftWordByOctet": {"tx_shift_aeth", "tx_shift_reth", "tx_shift_reth_imm", "tx_shift_bth"},
    "stream_merger": {"rx_ack_merge"},
    "mr_table": {"mr_table", "lmr_table"},
}

# text under the name of each process: (first line(s), ...)
DESC = {
    "qp_ctrl": "Applies the host QP commands\nto the tables",
    "state_table": "Per QP state: PSNs, window,\nQP state (RTS, ERROR, ...)",
    "msn_table": "Per QP MSN, R_Key and address\nof the message being received",
    "mr_table": "mr_table<INSTID, 0>\nRegions remote WRITEs go to\n(R_Key + bounds)",
    "lmr_table": "mr_table<INSTID, 1>\nLocal source buffers of the\nQP WRITEs (bounds)",
    "conn_table": "Per QP remote IP,\nUDP port and remote QPN",
    "imm_table": "Orders WriteIMM completions\nfor the host",
    "rx_parse_bth": "Parses the BTH, tells the routers\nwhich path the packet takes",
    "rx_shift_bth": "rshiftWordByOffset\nRemoves the BTH (12 B)",
    "rx_route_data": "Packet words to the WRITE path,\nthe PROBE path or the requestor",
    "rx_route_meta": "IP/UDP meta to the WRITE path,\nthe PROBE path or the requestor",
    "rx_rsp_parse_meth": "Parses and removes\nthe METH (and TSETH)",
    "rx_rsp_parse_reth": "Parses the RETH (+ ImmDt),\nchecks R_Key and bounds",
    "rx_rsp_parse_probe": "Parses the PROBE,\njoins it with QP and IP/UDP meta",
    "rx_rsp_check": "Checks PSN, window, lengths.\nAccept or drop, SACK / NACK,\nanswers PROBEs",
    "rx_rsp_drop": "Forwards or drops\nthe payload words",
    "rx_rsp_length": "Joins UDP length, header\nand the check decision",
    "rx_rsp_fsm": "Memory write command, MSN,\nWriteIMM completion, ACK",
    "rx_rsp_payload_split": "Payload to the shifter\nthat removes its header",
    "rx_shift_reth": "rshiftWordByOffset\nRemoves the RETH (16 B)",
    "rx_shift_reth_imm": "rshiftWordByOffset\nRemoves RETH + ImmDt (20 B)",
    "rx_rsp_payload_merge": "Payload to memory,\nin order",
    "rx_ack_merge": "stream_merger<ackEvent>\nJoins the two ACK sources",
    "rx_req_parse": "Collects the control header,\njoins it with BTH and IP/UDP meta",
    "rx_req_dispatch": "ACK / SACK / NACK to rx_req_fsm,\nEP packets are only printed",
    "rx_req_fsm": "Requestor reliability:\nACK, SACK, NACK, timeouts",
    "rx_req_out": "Completions\nfor the host",
    "tx_req_gate": "Holds new work requests\npast unack_psn + MPR",
    "tx_req_wqe": "Host work requests and\nretransmissions, starts payload reads",
    "tx_req_mem_read": "Memory read command\nfor each payload",
    "tx_payload_split": "Read payload to the shifter\nthat makes room for its header",
    "tx_shift_aeth": "lshiftWordByOctet\nRoom for the AETH (4 B)",
    "tx_shift_reth": "lshiftWordByOctet\nRoom for METH, TSETH, RETH (24 B)",
    "tx_shift_reth_imm": "lshiftWordByOctet\nRoom for METH, TSETH, RETH, ImmDt (28 B)",
    "tx_sched": "Picks the next packet:\nACK, NACK, SACK or WRITE",
    "tx_hdr_ext": "Builds RETH / AETH / SACK / NACK,\ngives the UDP length",
    "tx_payload_append": "Joins header\nand payload",
    "tx_shift_bth": "lshiftWordByOctet\nRoom for the BTH (12 B)",
    "tx_hdr_bth": "Builds the BTH\n(PSN from state_table)",
    "tx_out_data": "Puts the BTH in front,\nsends the packet",
    "tx_out_meta": "Builds the IP/UDP meta\nof each packet",
    "retrans_insert_merge": "Joins packet meta and\naddress/length into one entry",
    "transport_timer": "Local ACK timer per QP",
    "retransmitter": "Keeps sent WRITEs until ACK,\nresends on NACK or timeout",
}

PORT_KIND = {
    "s_axis_rx_meta": "network", "s_axis_rx_data": "network", "m_axis_tx_meta": "network", "m_axis_tx_data": "network",
    "s_axis_sq_meta": "host", "m_axis_rx_ack_meta": "host", "m_axis_rx_imm_meta": "host", "m_axis_qp_state": "host",
    "s_axis_qp_interface": "host", "s_axis_qp_conn_interface": "host",
    "m_axis_mem_write_cmd": "memory", "m_axis_mem_read_cmd": "memory",
    "m_axis_mem_write_data": "memory", "s_axis_mem_read_data": "memory",
}
KIND_STYLE = {"network": ("#1565c0", "network (crc / udp)"), "host": ("#2e7d32", "host (porting layer)"),
              "memory": ("#6d4c41", "memory (porting layer)")}

# overview: text of the arrow between two groups, or between a port and a group
OVERVIEW_TEXT = {
    ("rx_common", "rx_rsp"): "WRITE and PROBE packets: words after\nthe BTH, BTH meta, IP/UDP meta",
    ("rx_common", "rx_req"): "ACK, SACK, NACK, EP packets: header\nafter the BTH, BTH meta, IP/UDP meta",
    ("rx_rsp", "tx"): "ACK / SACK / NACK to send",
    ("rx_req", "reliability"): "release on ACK, resend on NACK,\nstop the timer",
    ("reliability", "rx_req"): "timeouts, released entries",
    ("tx", "rx_req"): "work requests completed in error",
    ("tx", "reliability"): "sent WRITEs, start the timer,\nQP error flush",
    ("reliability", "tx"): "retransmissions",
    ("qp_ctrl", "tables"): "QP setup and updates",
    ("tables", "rx_rsp"): "responder state, MSN,\nremote MR, WriteIMM",
    ("tables", "rx_req"): "requestor state",
    ("tables", "tx"): "PSN, MSN, connection,\nlocal MR, QP state",
    "s_axis_qp_interface": "QP commands",
    "s_axis_qp_conn_interface": "connection setup",
    "s_axis_sq_meta": "work requests",
    "s_axis_mem_read_data": "payload",
    "s_axis_rx_meta": "IP/UDP meta",
    "s_axis_rx_data": "packets",
    "m_axis_tx_data": "packets",
    "m_axis_tx_meta": "IP/UDP meta",
    "m_axis_mem_read_cmd": "read command",
    "m_axis_mem_write_cmd": "write command",
    "m_axis_mem_write_data": "payload",
    "m_axis_rx_ack_meta": "completions",
    "m_axis_rx_imm_meta": "WriteIMM completions",
    "m_axis_qp_state": "QP state changes",
}

EDGE = "#78909c"
DATA_EDGE = "#37474f"
TYPE_COLOR = "#b71c1c"
FONT = "DejaVu Sans"
MONO = "DejaVu Sans Mono"


def parse(path):
    text = path.read_text()
    text = re.sub(r"//[^\n]*", "", text)
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    m = re.search(r"void mrc_transport_protocol\((.*?)\)\s*\{", text, re.S)
    sig, body_start = m.group(1), m.end()
    ports = {}
    for t, n in re.findall(r"stream<(.*?)>\s*&\s*(\w+)", sig):
        if not n.startswith("m_axis_dbg"):
            ports[n] = t.strip()
    body = text[body_start:text.index("\n}\n", body_start)]
    body = "\n".join(l for l in body.splitlines() if not l.strip().startswith("#"))
    streams = {}
    for t, n in re.findall(r"static\s+stream<(.*)>\s+(\w+)\(\"", body):
        streams[n] = t.strip()
    calls = []
    for stmt in body.split(";"):
        stmt = stmt.strip()
        if not stmt or stmt.startswith("static"):
            continue
        fm = re.match(r"(\w+)", stmt)
        args = [a for a in re.findall(r"\b\w+\b", stmt) if a in streams or a in ports]
        if fm and args:
            calls.append((fm.group(1), args))
    return ports, streams, calls


def endpoints(name, instances):
    src, _, rest = name.partition("_2_")
    if src not in instances:
        sys.exit(f"stream {name}: producer {src} is not a known process")
    sinks = [i for i in instances if rest == i or rest.startswith(i + "_")]
    if not sinks:
        sys.exit(f"stream {name}: consumer is not a known process")
    return src, max(sinks, key=len)


def build():
    ports, streams, calls = parse(TOP)
    instances = set(GROUP)
    edges = []  # (src, dst, stream name, type)
    for n, t in streams.items():
        s, d = endpoints(n, instances)
        edges.append((s, d, n, t))

    # check: every stream appears in the call of its producer and of its consumer, and in no other
    used = defaultdict(set)
    for fname, args in calls:
        if fname in GENERIC:
            cands = set(GENERIC[fname])
            for a in args:
                if a in streams:
                    cands &= set(endpoints(a, instances))
            if len(cands) != 1:
                sys.exit(f"cannot tell which instance a call of {fname} is: {cands}")
            inst = cands.pop()
        elif fname in instances:
            inst = fname
        else:
            sys.exit(f"process {fname} is called in the top file but has no group in GROUP")
        for a in args:
            used[a].add(inst)
        for a in args:
            if a in ports:
                if a.startswith("s_axis"):
                    edges.append((a, inst, a, ports[a]))
                else:
                    edges.append((inst, a, a, ports[a]))
    for s, d, n, t in edges:
        if n in streams and used[n] != {s, d}:
            sys.exit(f"stream {n}: the name says {s} -> {d}, the calls use it in {sorted(used[n])}")
    missing = [i for i in instances if i not in DESC]
    if missing:
        sys.exit(f"no DESC for {missing}")
    called = set().union(*used.values())
    unused = instances - called
    if unused:
        print(f"warning: in GROUP but never called: {sorted(unused)}")
    return ports, edges


def is_data(t):
    return t.startswith("net_axis")


def stream_label(name, t, show_name=True):
    rows = []
    if show_name:
        rows.append(f'<font point-size="10">{escape(name)}</font>')
    rows.append(f'<font point-size="10" color="{TYPE_COLOR}">{escape(t)}</font>')
    return "<" + "<br/>".join(rows) + ">"


def port_node(p):
    color, sub = KIND_STYLE[PORT_KIND[p]]
    label = (f'<<b><font point-size="15">{p}</font></b><br/>'
             f'<font point-size="10">{sub}</font>>')
    return (f'  "{p}" [shape=cds, style=filled, fillcolor="{color}", color="{color}", fontcolor=white, '
            f'margin="0.15,0.02", label={label}];')


def proc_node(p, key=None):
    desc = "<br/>".join(escape(l) for l in DESC[p].split("\n"))
    label = (f'<<b><font point-size="15">{p}</font></b><br/>'
             f'<font point-size="11" color="#424242">{desc}</font>>')
    return f'  "{key or p}" [shape=box, style="rounded,filled", fillcolor=white, label={label}];'


def ext_node(p, key):
    fill = GROUPS[GROUP[p]][1]
    return (f'  "{key}" [shape=box, style="rounded,filled,dashed", fillcolor="{fill}", color="#78909c", '
            f'fontcolor="#37474f", label=<<b><font point-size="15">{p}</font></b>>];')


def header(name):
    return [f"// generated by gen_diagrams.py from mrc_transport_protocol.cpp, do not edit",
            f"digraph {name} {{",
            f'  graph [rankdir=LR, fontname="{FONT}", nodesep=0.35, ranksep=0.9, dpi=120, newrank=true];',
            f'  node [fontname="{FONT}", penwidth=1.2];',
            f'  edge [fontname="{FONT}", color="{EDGE}", arrowsize=0.7];']


def detail(name, local_groups, ext_per="cluster"):
    """One cluster per local group, a box per process. Processes of other groups are dashed boxes,
    one per (process, local cluster) or per (process, local process), so that arrows stay short."""
    ports, edges = build()
    lines = header(name)
    local = {p for p, g in GROUP.items() if g in local_groups}
    ext_nodes = {}
    out_edges = []
    used_ports = set()
    def node_of(x, other):
        if x in local:
            return x
        if x in ports:
            used_ports.add(x)
            return x
        anchor = GROUP[other] if ext_per == "cluster" else other
        key = f"ext_{x}__{anchor}"
        ext_nodes[key] = x
        return key

    for s, d, n, t in edges:
        if s not in local and d not in local:
            continue
        a, b = node_of(s, d), node_of(d, s)
        style = f'penwidth=2.4, color="{DATA_EDGE}"' if is_data(t) else "penwidth=1.0"
        out_edges.append(f'  "{a}" -> "{b}" [label={stream_label(n, t, n not in ports)}, {style}];')
    for g in local_groups:
        title, fill = GROUPS[g]
        lines += [f"  subgraph cluster_{g} {{",
                  f'    label=<<b><font point-size="20">{title}</font></b>>; labeljust=l; style="rounded,filled"; '
                  f'fillcolor="{fill}"; color="#90a4ae"; margin=14;']
        lines += ["  " + proc_node(p) for p in GROUP if GROUP[p] == g]
        lines.append("  }")
    lines += [port_node(p) for p in sorted(used_ports)]
    lines += [ext_node(p, k) for k, p in sorted(ext_nodes.items())]
    lines += out_edges
    lines.append("}")
    return "\n".join(lines) + "\n"


def overview():
    ports, edges = build()
    lines = header("overview")
    lines[2] = lines[2].replace("ranksep=0.9", "ranksep=1.6")
    for g, (title, fill) in GROUPS.items():
        procs = "".join(f'<font face="{MONO}" point-size="11">{p}</font><br align="left"/>' for p in GROUP if GROUP[p] == g)
        lines.append(f'  "{g}" [shape=box, style="rounded,filled", fillcolor="{fill}", color="#78909c", '
                     f'label=<<b><font point-size="16">{title}</font></b><br align="left"/>{procs}>, '
                     f'margin="0.2,0.1"];')
    bundles = defaultdict(list)  # (a, b) -> [(name, type)]
    for s, d, n, t in edges:
        a = s if s in ports else GROUP[s]
        b = d if d in ports else GROUP[d]
        if a != b:
            bundles[(a, b)].append((n, t))
    done = set()
    used_ports = set()
    for (a, b), items in bundles.items():
        if (a, b) in done:
            continue
        port = a if a in ports else b if b in ports else None
        if port:
            used_ports.add(port)
            n, t = items[0]
            text = OVERVIEW_TEXT.get(port, "")
            label = f'<{escape(text)}<br/><font point-size="10" color="{TYPE_COLOR}">{escape(t)}</font>>'
            style = f'penwidth=2.4, color="{DATA_EDGE}"' if is_data(t) else "penwidth=1.2"
            lines.append(f'  "{a}" -> "{b}" [label={label}, fontsize=12, {style}];')
            continue
        if "tables" in (a, b):
            # one dashed arrow for both directions of a table lookup
            g, tbl = (b, a) if a == "tables" else (a, b)
            both = bundles.get((g, tbl), []) + bundles.get((tbl, g), [])
            done.update({(g, tbl), (tbl, g)})
            text = OVERVIEW_TEXT.get((g, tbl)) or OVERVIEW_TEXT.get((tbl, g), "")
            names = [n for n, _ in both]
            dirs = ("both" if bundles.get((g, tbl)) and bundles.get((tbl, g))
                    else "forward" if bundles.get((g, tbl)) else "back")
            lines.append(f'  "{g}" -> "{tbl}" [label={bundle_label(text, names)}, style=dashed, dir={dirs}, '
                         f'penwidth=1.4];')
            continue
        done.add((a, b))
        text = OVERVIEW_TEXT.get((a, b), "")
        data = any(is_data(t) for _, t in items)
        style = f'penwidth=2.4, color="{DATA_EDGE}"' if data else "penwidth=1.4"
        lines.append(f'  "{a}" -> "{b}" [label={bundle_label(text, [n for n, _ in items])}, {style}];')
    lines += [port_node(p) for p in sorted(used_ports)]
    lines.append("}")
    return "\n".join(lines) + "\n"


def bundle_label(text, names):
    rows = [escape(l) for l in text.split("\n") if l]
    rows += [f'<font point-size="9" color="#546e7a">{escape(n)}</font>' for n in sorted(names)]
    return "<" + "<br/>".join(rows) + ">"


def shells():
    """The engine, its porting layer and the shell. Each arrow is labelled with the types it carries."""
    lines = header("shells")
    lines[0] = "// generated by gen_diagrams.py, do not edit"
    lines[2] = lines[2].replace("ranksep=0.9", "ranksep=1.7")

    def box(key, title, text, fill, style="rounded,filled"):
        text = "<br/>".join(escape(l) for l in text.split("\n"))
        return (f'  "{key}" [shape=box, style="{style}", fillcolor="{fill}", color="#78909c", margin="0.2,0.12", '
                f'label=<<b><font point-size="16">{title}</font></b><br/><font point-size="11">{text}</font>>];')

    def arrow(a, b, text, types, extra=""):
        types = "<br/>".join(f'<font point-size="10" color="{TYPE_COLOR}">{escape(t)}</font>' for t in types)
        return f'  "{a}" -> "{b}" [label=<{escape(text)}<br/>{types}>, fontsize=12, penwidth=1.6{extra}];'

    lines += [
        '  subgraph cluster_layers {',
        '    label=<<b><font point-size="18">shells/ (porting layers)</font></b>>; labeljust=l; style="rounded,filled"; '
        'fillcolor="#e8f5e9"; color="#90a4ae"; margin=14;',
        box("coyote", "shells/coyote", "mrc_coyote: translates the formats\nof Coyote, works today", "#a5d6a7"),
        box("reconic", "shells/reconic", "placeholder", "white", "rounded,filled,dashed"),
        box("corundum", "shells/corundum", "placeholder, Corundum and Taxi", "white", "rounded,filled,dashed"),
        box("opennic", "shells/opennic", "placeholder", "white", "rounded,filled,dashed"),
        '  }',
        box("shell_coyote", "Coyote", "roce_stack.sv\nhost, memory, driver", "#eceff1"),
        box("shell_reconic", "RecoNIC", "not connected yet", "#eceff1"),
        box("shell_corundum", "Corundum / Taxi", "not connected yet", "#eceff1"),
        box("shell_opennic", "OpenNIC", "not connected yet", "#eceff1"),
        box("engine", "MRC engine", "mrc_transport_protocol\nknows no shell", "#fff3e0"),
        box("network", "Network", "crc, ipv4 / ipv6, udp", "#e3f2fd"),
        arrow("shell_coyote", "coyote", "work requests, QP commands", ["txMeta, qpContext"]),
        arrow("shell_coyote", "coyote", "completions, memory commands", ["ackMeta, memCmd"], ", dir=back"),
        arrow("coyote", "engine", "work requests, QP commands", ["workReq, qpCmd"]),
        arrow("coyote", "engine", "completions, memory commands", ["workCpl, memReadCmd, memWriteCmd"], ", dir=back"),
        arrow("engine", "network", "packets, from the BTH on", ["net_axis<W>, ipUdpMeta"], ", dir=both"),
    ]
    for s in ("reconic", "corundum", "opennic"):
        lines.append(f'  "shell_{s}" -> "{s}" [style=dashed, dir=both];')
        lines.append(f'  "{s}" -> "engine" [style=dashed, dir=both];')
    lines.append("}")
    return "\n".join(lines) + "\n"


def main():
    diagrams = {
        "shells": shells(),
        "overview": overview(),
        "rx": detail("rx", ["rx_common", "rx_rsp", "rx_req"]),
        "tx": detail("tx", ["tx", "reliability"]),
        "ctrl_tables": detail("ctrl_tables", ["qp_ctrl", "tables"], ext_per="node"),
    }
    for name, dot in diagrams.items():
        (HERE / f"{name}.dot").write_text(dot)
        if "--no-png" not in sys.argv:
            subprocess.run(["dot", "-Tpng", str(HERE / f"{name}.dot"), "-o", str(HERE / f"{name}.png")], check=True)
        print(f"imgs/{name}.dot" + ("" if "--no-png" in sys.argv else f", imgs/{name}.png"))


if __name__ == "__main__":
    main()
