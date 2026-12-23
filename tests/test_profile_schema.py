#!/usr/bin/env python3
"""JSON Schema/runtime parity checks for Phase 1 vehicle profiles."""
import copy
import json
import pathlib
import subprocess
import sys
import tempfile

from jsonschema import Draft202012Validator

root = pathlib.Path(sys.argv[1]).resolve()
simulator = pathlib.Path(sys.argv[2]).resolve()
schema = json.loads((root / "profiles/profile.schema.json").read_text(encoding="utf-8"))
base = json.loads((root / "profiles/generic-induction.json").read_text(encoding="utf-8"))
validator = Draft202012Validator(schema)
cases = []

def add(name, mutate=None, valid=False):
    item = copy.deepcopy(base)
    if mutate:
        mutate(item)
    cases.append((name, item, valid))

add("baseline", valid=True)
add("missing_motor_required", lambda x: x["motor"].pop("pole_pairs"))
add("wrong_name_type", lambda x: x.__setitem__("name", 17))
add("unknown_pwm_enum", lambda x: x["inverter"].__setitem__("pwm_mode", "unsupported"))
add("unknown_motor_enum", lambda x: x["motor"].__setitem__("type", "universal"))
add("zero_wheel_diameter", lambda x: x["vehicle"].__setitem__("wheel_diameter_m", 0))
add("zero_dc_link", lambda x: x["inverter"].__setitem__("dc_link_voltage_v", 0))
add("zero_stator_resistance", lambda x: x["motor"].__setitem__("stator_resistance_ohm", 0))
add("non_integer_pole_pairs", lambda x: x["motor"].__setitem__("pole_pairs", 2.5))
add("non_integer_inverter_levels", lambda x: x["inverter"].__setitem__("levels", 2.5))
add("optional_unknown_field", lambda x: x["motor"].__setitem__("vendor_note", "allowed by runtime loader"), valid=True)

failures = []
with tempfile.TemporaryDirectory(prefix="ptm-schema-") as temp:
    for name, document, expected_valid in cases:
        schema_valid = validator.is_valid(document)
        path = pathlib.Path(temp) / (name + ".json")
        path.write_text(json.dumps(document, allow_nan=False), encoding="utf-8")
        proc = subprocess.run([str(simulator), str(path)], capture_output=True, text=True)
        runtime_valid = proc.returncode == 0
        if schema_valid != expected_valid:
            failures.append(f"{name}: schema expected valid={expected_valid}, got {schema_valid}")
        if runtime_valid != expected_valid:
            failures.append(f"{name}: runtime expected valid={expected_valid}, got {runtime_valid}; stderr={proc.stderr.strip()}")
        if schema_valid != runtime_valid:
            failures.append(f"{name}: schema/runtime disagreement ({schema_valid} vs {runtime_valid})")
if failures:
    print("\n".join(failures), file=sys.stderr)
    raise SystemExit(1)
print(f"JSON Schema/runtime parity passed: {len(cases)} cases")
