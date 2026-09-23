"""Immutable per-pair information cache. No ROS, robot commands or truth input."""
import hashlib
import json
import os
from pathlib import Path
import tempfile
import numpy as np

SCHEMA = "target_source_pair_pcf_information_v1"

def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)

def digest(value):
    return hashlib.sha256(canonical(value).encode()).hexdigest()

class PairInformation:
    def __init__(self, path, mode, pair_id, active_configuration, model_manifest):
        self.path = Path(path)
        if not self.path.is_absolute() or mode not in {"create", "reuse"} or not pair_id:
            raise ValueError("explicit absolute pair cache, mode and pair identity required")
        if mode == "create" and self.path.exists():
            raise ValueError("pair cache already exists; use a new attempt path")
        if mode == "reuse" and not self.path.is_file():
            raise ValueError("second trial requires the first trial's existing pair cache")
        self.mode, self.pair_id = mode, pair_id
        self.configuration = digest(active_configuration)
        self.model = digest(model_manifest)

    def bind(self, prior, live_information, live_target, request_id, observation_token):
        identity = dict(schema=SCHEMA, pair_id=self.pair_id,
            configuration_digest=self.configuration, model_digest=self.model,
            prior_row_major=np.asarray(prior).reshape(16).tolist(),
            coordinates="target_local_right_x_y_z_rx_ry_rz", K=60)
        if self.mode == "create":
            content = dict(identity=identity,
                information_target6_row_major=np.asarray(live_information).reshape(36).tolist(),
                information_target_row_major=np.asarray(live_target).reshape(16).tolist(),
                source_request_id=request_id, source_observation_token=observation_token)
            record = dict(content=content, content_digest=digest(content))
            self.path.parent.mkdir(parents=True, exist_ok=True)
            fd, temporary = tempfile.mkstemp(prefix=".pair-", dir=str(self.path.parent))
            try:
                with os.fdopen(fd, "w") as stream:
                    stream.write(canonical(record)+"\n"); stream.flush(); os.fsync(stream.fileno())
                # A hard link provides atomic no-overwrite publication.
                os.link(temporary, str(self.path))
            finally:
                os.unlink(temporary)
        else:
            record = json.loads(self.path.read_text())
            content = record["content"]
            if record["content_digest"] != digest(content) or content["identity"] != identity:
                raise ValueError("pair cache identity/configuration/model/prior mismatch")
        matrix = np.array(content["information_target6_row_major"], float).reshape(6,6)
        target = np.array(content["information_target_row_major"], float).reshape(4,4)
        if not np.isfinite(matrix).all() or not np.isfinite(target).all():
            raise ValueError("nonfinite pair cache")
        return matrix, target, dict(pair_id=self.pair_id, mode=self.mode,
            cache_path=str(self.path), cache_digest=record["content_digest"],
            source_request_id=content["source_request_id"],
            source_observation_token=content["source_observation_token"],
            live_shadow_information_target6_row_major=np.asarray(live_information).reshape(36).tolist(),
            live_shadow_information_target_row_major=np.asarray(live_target).reshape(16).tolist(),
            shared_numeric_information=True)
