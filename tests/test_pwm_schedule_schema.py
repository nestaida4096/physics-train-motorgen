import json
import pathlib
import sys
from jsonschema import Draft202012Validator

root = pathlib.Path(sys.argv[1])
schema = json.loads((root / "profiles/pwm-schedule.schema.json").read_text(encoding="utf-8"))
validator = Draft202012Validator(schema)
for name in ("generic-pwm-schedule.json", "ui-pwm-schedule.json"):
    data = json.loads((root / "profiles" / name).read_text(encoding="utf-8"))
    errors = sorted(validator.iter_errors(data), key=lambda e: list(e.path))
    if errors:
        raise SystemExit(f"{name}: " + "; ".join(e.message for e in errors))
print("PWM schedule JSON schema parity: PASS")
