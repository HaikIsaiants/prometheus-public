import hashlib
import json
import pathlib


def file_hash(path):
    digest = hashlib.sha256()
    with pathlib.Path(path).open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def json_hash(value):
    # Canonical key order and separators keep evidence hashes stable.
    encoded = json.dumps(value, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def evidence_hash(value):
    return json_hash({key: item for key, item in value.items() if key != "evidence_sha256"})
