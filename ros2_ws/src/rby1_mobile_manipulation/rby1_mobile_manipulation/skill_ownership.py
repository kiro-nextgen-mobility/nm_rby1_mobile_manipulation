"""Monotonic control leases and durable request deduplication."""

from dataclasses import dataclass
import json
import math
import sqlite3
from threading import Lock
import time
from uuid import uuid4


@dataclass
class Lease:
    owner: str
    execution: str
    token: str
    expires: float


class SkillOwnership:
    def __init__(self, path, clock=time.monotonic):
        self.clock = clock
        self.lock = Lock()
        self.db = sqlite3.connect(path, check_same_thread=False)
        with self.db:
            self.db.execute('''CREATE TABLE IF NOT EXISTS skill_requests (
                id TEXT PRIMARY KEY, digest TEXT NOT NULL, outcome TEXT)''')
        self.active = None
        self.lease = None

    def _blocked(self):
        return any(outcome is None or json.loads(outcome)['error_code'] == 'OUTCOME_UNKNOWN'
                   for outcome, in self.db.execute('SELECT outcome FROM skill_requests'))

    def lease_request(self, op, owner, execution, token, ttl, enabled):
        with self.lock:
            now = self.clock()
            lease = self.lease
            if not enabled:
                return None, 'Motion is disabled'
            if not owner or not execution or op not in (1, 2, 3):
                return None, 'Invalid lease request'
            if op != 3 and (not math.isfinite(ttl) or not 0. < ttl <= 30.):
                return None, 'Lease TTL must be in (0, 30] seconds'
            if op == 1:
                if token or self.active or (lease is not None and now < lease.expires) or self._blocked():
                    return None, 'Control busy or previous outcome requires reconciliation'
                self.lease = Lease(owner, execution, uuid4().hex, now+ttl)
                return self.lease.token, ''
            if lease is None or (owner, execution, token) != (lease.owner, lease.execution, lease.token):
                return None, 'Lease identity mismatch'
            if op == 3:
                if self.active:
                    return None, 'Cancel and wait for cleanup before releasing an active lease'
                self.lease = None
                return '', ''
            if now >= lease.expires:
                return None, 'Lease expired'
            lease.expires = now+ttl
            return token, ''

    def reserve(self, request_id, task_id, token, digest, enabled):
        with self.lock, self.db:
            old = self.db.execute('SELECT digest,outcome FROM skill_requests WHERE id=?', (request_id,)).fetchone()
            if old is not None:
                if old[0] != digest:
                    return 'Request ID already used with different content'
                return '' if old[1] is not None else 'Request is already executing'
            lease = self.lease
            if not enabled:
                return 'Motion is disabled'
            if self.active or self._blocked():
                return 'Control busy or previous outcome requires reconciliation'
            if (lease is None or (lease.owner, lease.execution, lease.token) != (task_id, request_id, token)
                    or self.clock() >= lease.expires):
                return 'A current lease for this task and request is required'
            self.db.execute('INSERT INTO skill_requests VALUES (?, ?, NULL)', (request_id,digest))
            self.active = request_id
            return ''

    def replay(self, request_id):
        with self.lock:
            row = self.db.execute('SELECT outcome FROM skill_requests WHERE id=?', (request_id,)).fetchone()
            return json.loads(row[0]) if row and row[0] is not None else None

    def lease_current(self, token):
        with self.lock:
            return (self.lease is not None and self.lease.token == token
                    and self.clock() < self.lease.expires)

    def lease_valid(self):
        with self.lock:
            return self.lease is not None and self.active == self.lease.execution and self.clock() < self.lease.expires

    def finish(self, request_id, outcome):
        with self.lock:
            with self.db:
                self.db.execute('UPDATE skill_requests SET outcome=? WHERE id=?',
                                (json.dumps(outcome), request_id))
            self.active = None
