"""Static consistency check of the ament_python package metadata.

Needs no ROS installation. It reads package.xml, setup.py, setup.cfg, the
launch file, the parameter YAML and the node source, and checks that the
names, entry point, installed files and parameters agree with each other.
It does not build the package and says nothing about ROS 2 runtime
behaviour.

Run from ros2_ws/src/uav_ugv_tracker/:  python3 check_package.py
"""

import ast
import configparser
import glob
import pathlib
import sys
import xml.etree.ElementTree as ET

import yaml

HERE = pathlib.Path(__file__).resolve().parent
problems = []


def check(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        problems.append(msg)


def setup_kwargs():
    tree = ast.parse((HERE / "setup.py").read_text())
    consts = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and isinstance(node.value, ast.Constant):
            consts[node.targets[0].id] = node.value.value
    call = next(n for n in ast.walk(tree)
                if isinstance(n, ast.Call) and getattr(n.func, "id", "") == "setup")
    kw = {k.arg: k.value for k in call.keywords}
    return consts, kw


def launch_info():
    tree = ast.parse((HERE / "launch" / "tracker.launch.py").read_text())
    args = None
    nodes = {}
    for n in ast.walk(tree):
        if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "ARGS":
            args = [k.value for k in n.value.keys]
        if isinstance(n, ast.Call) and getattr(n.func, "id", "") == "Node":
            kw = {k.arg: k.value.value for k in n.keywords if isinstance(k.value, ast.Constant)}
            nodes[kw.get("executable")] = kw
    return args, nodes


def declared_params(rel_path):
    tree = ast.parse((HERE / rel_path).read_text())
    names = set()
    node_name = None
    for n in ast.walk(tree):
        if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") in ("PARAMS", "DEFAULTS") \
                and isinstance(n.value, ast.Dict):
            names |= {k.value for k in n.value.keys}
        if (isinstance(n, ast.Call) and getattr(n.func, "attr", "") == "declare_parameter"
                and isinstance(n.args[0], ast.Constant)):
            names.add(n.args[0].value)
        if isinstance(n, ast.Tuple) and len(n.elts) == 2 and all(
                isinstance(e, (ast.Constant, ast.Attribute)) for e in n.elts) \
                and isinstance(n.elts[0], ast.Constant) and str(n.elts[0].value).endswith("_topic"):
            names.add(n.elts[0].value)
        if (isinstance(n, ast.Call) and getattr(n.func, "attr", "") == "__init__"
                and n.args and isinstance(n.args[0], ast.Constant)):
            node_name = n.args[0].value
    has_main = any(isinstance(n, ast.FunctionDef) and n.name == "main" for n in tree.body)
    return names, node_name, has_main


def main():
    print("package.xml")
    root = ET.parse(HERE / "package.xml").getroot()
    xml_name = root.findtext("name")
    check(root.get("format") == "3", "format 3")
    check(root.findtext("export/build_type") == "ament_python", "build_type ament_python")
    deps = {e.text for e in root.findall("exec_depend")}
    for d in ("rclpy", "launch", "launch_ros", "px4_msgs", "geometry_msgs"):
        check(d in deps, f"exec_depend {d}")

    print("setup.py / setup.cfg / resource")
    consts, kw = setup_kwargs()
    name = consts.get("package_name")
    check(name == xml_name, f"setup.py package_name '{name}' == package.xml name '{xml_name}'")
    check((HERE / "resource" / name).is_file(), f"resource/{name} marker exists")
    check((HERE / name / "__init__.py").is_file(), f"python package {name}/__init__.py exists")
    for sub in ("integration", "ros2_adapter", "sim"):
        check((HERE / name / sub / "__init__.py").is_file(), f"subpackage {name}.{sub} has __init__.py")
    cfg = configparser.ConfigParser()
    cfg.read(HERE / "setup.cfg")
    check(cfg.get("develop", "script_dir") == f"$base/lib/{name}", "setup.cfg script_dir")
    check(cfg.get("install", "install_scripts") == f"$base/lib/{name}", "setup.cfg install_scripts")

    eps = dict(tuple(x.strip() for x in e.value.split("=")) for e in
               kw["entry_points"].values[0].elts)
    check(set(eps) == {"tracker_node", "ugv_sim", "evaluate_log"}, f"console scripts {sorted(eps)}")
    info = {}
    for exe, target in eps.items():
        module, func = target.split(":")
        rel = module.replace(".", "/") + ".py"
        check((HERE / rel).is_file(), f"entry point {exe}: module {module} exists")
        params, node_name, has_main = declared_params(rel)
        check(func == "main" and has_main, f"entry point {exe}: {func}() defined")
        info[exe] = (params, node_name)

    for pattern in ("launch/*.launch.py", "config/*.yaml"):
        check(len(glob.glob(str(HERE / pattern))) > 0, f"data_files glob {pattern} matches files")
    for f in ("package.xml", "README.md"):
        check((HERE / f).is_file(), f"data_files {f} exists")

    print("launch / config / nodes")
    args, nodes = launch_info()
    for exe in ("tracker_node", "ugv_sim"):
        n = nodes.get(exe, {})
        check(n.get("package") == name, f"launch {exe}: package '{n.get('package')}'")
        check(n.get("name") == info[exe][1], f"launch {exe}: node name '{n.get('name')}' == source")

    tracker_params, tracker_name = info["tracker_node"]
    y = yaml.safe_load((HERE / "config" / "tracker_params.yaml").read_text())
    check(list(y) == [tracker_name], f"tracker YAML top-level key {list(y)} == node name")
    ykeys = set(y[tracker_name]["ros__parameters"])
    check(ykeys == set(args), f"tracker YAML parameters == launch arguments ({len(ykeys)})")
    declared = tracker_params | {"use_sim_time"}   # rclpy declares use_sim_time itself
    check(set(args) <= declared,
          f"every launch argument is declared by the tracker: missing {sorted(set(args) - declared)}")

    ugv_params, ugv_name = info["ugv_sim"]
    u = yaml.safe_load((HERE / "config" / "ugv_sim_params.yaml").read_text())
    check(list(u) == [ugv_name], f"UGV YAML top-level key {list(u)} == node name")
    ukeys = set(u[ugv_name]["ros__parameters"])
    sys.path.insert(0, str(HERE))
    from uav_ugv_tracker.sim.ugv_route import DEFAULTS
    check(ukeys == set(DEFAULTS), "UGV YAML parameters == ugv_route.DEFAULTS")
    check(all(u[ugv_name]["ros__parameters"][k] == v for k, v in DEFAULTS.items()),
          "UGV YAML values == ugv_route.DEFAULTS values")
    check(ukeys <= ugv_params | set(DEFAULTS), "every UGV YAML parameter is declared")

    print(f"\n{'PASS' if not problems else 'FAIL'}: {len(problems)} problem(s)")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
