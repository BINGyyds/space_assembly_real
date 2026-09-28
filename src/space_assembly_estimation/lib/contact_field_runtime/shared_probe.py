"""One immutable observation/estimation bundle per target-matrix block."""
import hashlib
import json
import os
from pathlib import Path
import tempfile
import numpy as np


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


def digest(value):
    return hashlib.sha256(canonical(value).encode()).hexdigest()

SCHEMA = 'shared_target_matrix_probe_v1'
ROLES = {'pcf_compliance': 'pcf', 'pcf_rac': 'pcf', 'cmr_rac': 'cmr', 'rac_only': 'prior'}


def json_value(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, dict):
        return {k: json_value(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [json_value(v) for v in value]
    return value


class SharedProbe:
    def __init__(self, path, mode, block_id, bias_id, base_frame, configuration, model):
        self.path = Path(path)
        if (not self.path.is_absolute() or mode not in {'collect', 'reuse'}
                or not block_id or bias_id not in {f'B{i:02d}' for i in range(13)}):
            raise ValueError('invalid shared probe path/mode/block/bias')
        self.mode = mode
        self.identity = dict(schema=SCHEMA, block_id=block_id, bias_id=bias_id,
            base_frame=base_frame, configuration_digest=digest(configuration),
            model_digest=digest(model), K=60, initial_guesses=1,
            information_policy='same_observations_at_each_adopted_target')
        if mode == 'collect' and self.path.exists():
            raise ValueError('shared probe exists; cannot overwrite frozen observations')
        if mode == 'reuse':
            self.read()

    def read(self):
        record = json.loads(self.path.read_text())
        content = record['content']
        if record['content_digest'] != digest(content) or content['identity'] != self.identity:
            raise ValueError('shared probe identity/configuration/model/content mismatch')
        return content

    def publish(self, observations, prior, responses, information, request_id):
        if self.mode != 'collect':
            raise ValueError('only collection can publish a shared probe')
        content = json_value(dict(identity=self.identity,
            observations_row_major=np.asarray(observations).reshape(-1, 16),
            prior_row_major=np.asarray(prior).reshape(16),
            responses=responses, information=information, source_request_id=request_id))
        record = dict(content=content, content_digest=digest(content))
        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd, temporary = tempfile.mkstemp(prefix='.probe-', dir=str(self.path.parent))
        try:
            with os.fdopen(fd, 'w') as stream:
                stream.write(canonical(record) + '\n'); stream.flush(); os.fsync(stream.fileno())
            os.link(temporary, str(self.path))  # atomic, never replaces an existing bundle
        finally:
            os.unlink(temporary)
        return content

    def matched(self, observations, prior):
        content = self.read()
        saved = np.asarray(content['observations_row_major'], float).reshape(-1, 4, 4)
        if (not np.array_equal(saved, observations)
                or not np.allclose(np.asarray(content['prior_row_major']).reshape(4, 4), prior, atol=1e-12, rtol=0)):
            raise ValueError('shared observations or visual prior changed')
        return content

    def diagnostics(self, content):
        return dict(shared_block_id=self.identity['block_id'], shared_probe_path=str(self.path),
            shared_probe_digest=digest(content), source_request_id=content['source_request_id'],
            shared_observations=True, registration_recomputed=False,
            information_policy=self.identity['information_policy'])
