#!/usr/bin/env bash
# Validates the tracker sync contract protocol artifacts (contractVersion 1):
# every JSON artifact parses, the canonical label enum is consistent between
# label-enum.json and sync-contract.schema.json, and the golden contentHash
# values recompute byte-exactly from the golden preimages.
# Offline minimum: python3 + shasum only. Must exit 0.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

command -v python3 >/dev/null 2>&1 || { echo "FAIL: python3 not found" >&2; exit 1; }
command -v shasum  >/dev/null 2>&1 || { echo "FAIL: shasum not found" >&2; exit 1; }

# 1. Schema, label enum, and all golden JSON artifacts parse.
python3 - <<'PY'
import glob
import json
import sys

files = ["protocol/label-enum.json", "protocol/sync-contract.schema.json"]
files += sorted(glob.glob("protocol/golden/*.json"))
if len([f for f in files if f.startswith("protocol/golden/")]) < 4:
    sys.exit("FAIL: expected at least 4 golden JSON artifacts")
for path in files:
    with open(path, encoding="utf-8") as fh:
        json.load(fh)
    print(f"parsed: {path}")
PY

# 2. Schema is draft 2020-12; its label enum matches label-enum.json
#    (one spelling per label across the two artifacts).
python3 - <<'PY'
import json

with open("protocol/sync-contract.schema.json", encoding="utf-8") as fh:
    schema = json.load(fh)
with open("protocol/label-enum.json", encoding="utf-8") as fh:
    labels = json.load(fh)

expected_schema = "https://json-schema.org/draft/2020-12/schema"
assert schema.get("$schema") == expected_schema, schema.get("$schema")

schema_labels = schema["$defs"]["SegmentRecord"]["properties"]["label"]["enum"]
file_labels = [entry["canonicalName"] for entry in labels["labels"]]
assert schema_labels == file_labels, (schema_labels, file_labels)

kinds = {entry["canonicalName"]: entry["kind"] for entry in labels["labels"]}
assert kinds == {
    "recoil": "recoil",
    "tremor": "non-recoil",
    "trigger-press": "non-recoil",
    "rack": "non-recoil",
    "mag-change": "non-recoil",
    "holster": "non-recoil",
    "bump": "non-recoil",
    "unknown": "unknown",
}, kinds
assert labels.get("labelEnumVersion") == 1, labels.get("labelEnumVersion")
print("label enum consistent between label-enum.json and sync-contract.schema.json")
PY

# 3. Recompute the golden content hashes byte-exactly (preimages have no
#    trailing newline; expected values are the ones pinned in the apps repo's
#    SyncContractTest.kt).
(cd protocol/golden && shasum -a 256 -c expected-hashes.sha256)

# 4. Every golden chunk's contentHash/recordCount match its golden preimage.
python3 - <<'PY'
import hashlib
import json

def load(path):
    with open(path, encoding="utf-8") as fh:
        return json.load(fh)

def sha256_file(path):
    with open(path, "rb") as fh:
        return hashlib.sha256(fh.read()).hexdigest()

pairs = {
    "protocol/golden/empty.chunk.json": "protocol/golden/empty-list.json",
    "protocol/golden/segment-s0.chunk.json": "protocol/golden/segment-s0.list.json",
}
for chunk_path, preimage_path in pairs.items():
    chunk = load(chunk_path)
    preimage = load(preimage_path)
    digest = sha256_file(preimage_path)
    assert chunk["contentHash"] == digest, (chunk_path, chunk["contentHash"], digest)
    assert chunk["recordCount"] == len(chunk["segments"]), chunk_path
    assert chunk["segments"] == preimage, chunk_path
    print(f"chunk OK: {chunk_path} -> {digest}")
PY

echo "protocol validation OK"
